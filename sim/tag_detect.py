"""AprilTag (36h11) detection on a camera picture, like the FTC VisionPortal does on the robot.

The app renders what the robot's camera sees (its position, angle and field of view on the robot), the picture
is made worse like a real camera's (motion blur from the exposure, rolling-shutter skew), and this module finds
the tags in it with OpenCV and solves their pose from the tag corners. No ursina here: it only works on images.
"""
import math

try:
    import cv2
    import numpy as np
except ImportError:          # OpenCV missing: the simulator falls back to the geometric tag check
    cv2 = None
    np = None

TAG_FAMILY = "36h11"
_detector = None
_dictionary = None


def available():
    return cv2 is not None and hasattr(cv2, "aruco")


def _dict():
    global _dictionary
    if _dictionary is None:
        _dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    return _dictionary


def _get_detector():
    global _detector
    if _detector is None:
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        p.adaptiveThreshWinSizeMin, p.adaptiveThreshWinSizeMax, p.adaptiveThreshWinSizeStep = 7, 17, 10   # 2 passes
        _detector = cv2.aruco.ArucoDetector(_dict(), p)
    return _detector


def tag_image(tag_id, cell_px=16, border_cells=1):
    """RGBA picture of a 36h11 tag: the 8x8 black-bordered code plus a white margin (border_cells wide).
    The tag SIZE (3.25 in for FTC) is the black square, i.e. the 8x8 part."""
    code = cv2.aruco.generateImageMarker(_dict(), int(tag_id), 8 * cell_px)
    m = border_cells * cell_px
    img = np.full((8 * cell_px + 2 * m, 8 * cell_px + 2 * m), 255, np.uint8)
    img[m:m + 8 * cell_px, m:m + 8 * cell_px] = code
    rgba = np.dstack([img, img, img, np.full_like(img, 255)])
    return rgba


def intrinsics(w, h, hfov_deg):
    """Pinhole camera matrix for a picture w x h with horizontal field of view hfov (square pixels)."""
    fx = (w / 2) / math.tan(math.radians(hfov_deg) / 2)
    return np.array([[fx, 0, w / 2], [0, fx, h / 2], [0, 0, 1]], np.float64)


def vfov_deg(w, h, hfov_deg):
    return math.degrees(2 * math.atan(math.tan(math.radians(hfov_deg) / 2) * h / w))


def degrade(img, blur_px=0.0, shear_px=0.0):
    """Make the picture look like a moving camera's.
    blur_px: horizontal smear during the exposure (pixels). shear_px: rolling shutter, how far the bottom row is
    shifted against the top row (pixels), because the rows are read one after another while the robot turns."""
    out = img
    if abs(shear_px) >= 0.5:
        h = img.shape[0]
        m = np.float32([[1, shear_px / h, -shear_px / 2], [0, 1, 0]])
        out = cv2.warpAffine(out, m, (img.shape[1], h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    n = int(round(abs(blur_px)))
    if n >= 2:
        k = np.full((1, n), 1.0 / n, np.float32)
        out = cv2.filter2D(out, -1, k, borderType=cv2.BORDER_REPLICATE)
    return out


DEFOCUS_LEVELS = [0.0, 1.0, 2.0, 3.0, 5.0, 8.0, 12.0, 18.0]   # blur circle sizes (pixels) the picture is made at


def defocus(img, depth_in, focus_in, aperture_px):
    """Lens focused by hand at focus_in: each pixel is blurred by how far its distance is from that.
    Blur circle (pixels across) = aperture_px * |1/distance - 1/focus_in|  (thin lens)."""
    if focus_in <= 0 or depth_in is None:
        return img
    coc = aperture_px * np.abs(1.0 / np.maximum(depth_in, 0.5) - 1.0 / focus_in)
    idx = np.searchsorted(DEFOCUS_LEVELS, coc).clip(0, len(DEFOCUS_LEVELS) - 1)   # round up to the next level
    top = int(idx.max())
    if top == 0:
        return img
    # the picture at every blur level up to the worst one, then each pixel takes its own level
    stack = [img] + [cv2.GaussianBlur(img, (0, 0), DEFOCUS_LEVELS[k] / 2.4) for k in range(1, top + 1)]
    return np.choose(idx[..., None] if img.ndim == 3 else idx, stack).astype(img.dtype)


# Sensor noise (picture values 0-255): read noise and photon (shot) noise, both grow with the gain.
READ_NOISE = 0.8                  # at 1x gain
SHOT_E_PER_DN = 4.0               # light collected per picture value at 1x gain: fewer = noisier


def expose(img, brightness, gain_x, rng=None):
    """The sensor: brightness = exposure x gain (1 = a normal picture). Too bright clips to white, too dark
    sinks the tag into the noise; noise grows with gain (more gain = fewer photons amplified more)."""
    if abs(brightness - 1.0) < 1e-3 and gain_x <= 1.0 + 1e-3 and READ_NOISE <= 0:
        return img
    rng = rng or np.random.default_rng()
    # brightness and noise depend only on the pixel's value: two 256-entry tables instead of math on every pixel
    v = np.clip(np.arange(256, dtype=np.float32) * brightness, 0, 255)
    sig = np.sqrt((READ_NOISE * gain_x) ** 2 + gain_x * v / SHOT_E_PER_DN).astype(np.float32)
    src = img if img.dtype == np.uint8 else np.clip(img, 0, 255).astype(np.uint8)
    out = cv2.LUT(src, sig)                         # sigma of each pixel
    out *= _noise_window(out.shape, rng)
    out += cv2.LUT(src, v)                          # + the pixel itself
    np.clip(out, 0, 255, out=out)
    return out.astype(np.uint8)


_NOISE = {}


def _noise_window(shape, rng):
    """Gaussian noise for one picture: a random window of a bigger noise field made once (a fresh random number
    per pixel each picture costs more than the rest of the camera model; the windows look just as random)."""
    key = shape
    field = _NOISE.get(key)
    if field is None:
        h, w = shape[:2]
        big = (h + 97, w + 89) + tuple(shape[2:])
        field = _NOISE[key] = np.random.default_rng(7).standard_normal(big, dtype=np.float32)
    h, w = shape[:2]
    y = int(rng.integers(0, field.shape[0] - h))
    x = int(rng.integers(0, field.shape[1] - w))
    win = field[y:y + h, x:x + w]
    return win if rng.integers(0, 2) else -win


def defocus_spots(img, spots):
    """Lens out of focus: blur each spot (x0, y0, x1, y1 pixels) by its blur circle (pixels across).
    Used on the tags in view, each blurred by its own distance from the lens focus (thin-lens model)."""
    if not spots:
        return img
    out = img.copy()
    h, w = img.shape[:2]
    for (x0, y0, x1, y1), coc in spots:
        if coc < 0.7:
            continue
        sigma = coc / 2.4                                   # blur circle -> gaussian
        pad = int(3 * sigma) + 3
        a, b = max(0, int(x0) - pad), max(0, int(y0) - pad)
        c, d = min(w, int(x1) + pad + 1), min(h, int(y1) + pad + 1)
        if c - a < 2 or d - b < 2:
            continue
        # blur a bigger window so the edge of the spot blends; paste back only the spot itself (+ a little)
        A, B = max(0, a - pad), max(0, b - pad)
        C, D = min(w, c + pad), min(h, d + pad)
        blurred = cv2.GaussianBlur(img[B:D, A:C], (0, 0), sigma)
        out[b:d, a:c] = blurred[b - B:d - B, a - A:c - A]
    return out


def tag_angles(right, down, into):
    """ftcPose yaw, pitch, roll (deg) like the FTC SDK works them out (Y-X-Z). The tag's right, down and into-the-tag
    directions, each as (right, down, forward) seen by the camera."""
    yaw = -math.atan2(into[0], into[2])
    pitch = math.asin(max(-1.0, min(1.0, -into[1])))
    roll = math.atan2(right[1], down[1])
    return math.degrees(yaw), math.degrees(pitch), math.degrees(roll)


def detect(img, lens, tag_size=3.25, decimation=1.0):
    """Find 36h11 tags in an RGB (or gray) picture. lens: (fx, cx, cy) in pixels (what the code's calibration
    says), or a horizontal FOV in degrees (centered lens). Returns a list of dicts with the FTC ftcPose values:
    x (right), y (forward), z (up) in inches, range, bearing (left +, deg), elevation (up +, deg),
    plus id, corners (pixels) and center (pixels)."""
    gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
    h, w = gray.shape
    dec = max(1.0, float(decimation or 1.0))
    if dec > 1.01:
        # like the SDK's decimation: look for tags in a smaller picture (faster, shorter range), then put the
        # corners back on the full picture
        small = cv2.resize(gray, (max(8, int(w / dec)), max(8, int(h / dec))), interpolation=cv2.INTER_AREA)
        corners, ids, _ = _get_detector().detectMarkers(small)
        if ids is None:
            return []
        sx, sy = w / small.shape[1], h / small.shape[0]
        crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 20, 0.05)
        fixed = []
        for c in corners:
            c = (c.reshape(-1, 2) * (sx, sy)).astype(np.float32)
            cv2.cornerSubPix(gray, c, (3, 3), (-1, -1), crit)
            fixed.append(c.reshape(1, 4, 2))
        corners = fixed
    else:
        corners, ids, _ = _get_detector().detectMarkers(gray)
    if ids is None:
        return []
    if isinstance(lens, (tuple, list)):
        fx, cx, cy = lens
        K = np.array([[fx, 0, cx], [0, fx, cy], [0, 0, 1]], np.float64)
    else:
        K = intrinsics(w, h, lens)
    s = tag_size / 2
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float64)   # IPPE_SQUARE order
    out = []
    for c, tid in zip(corners, ids.flatten()):
        pts = c.reshape(4, 2).astype(np.float64)
        ok, rvec, tvec = cv2.solvePnP(obj, pts, K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            continue
        tx, ty, tz = (float(v) for v in tvec.flatten())      # OpenCV camera: x right, y down, z forward
        x, y, z = tx, tz, -ty                                  # FTC: x right, y forward, z up
        R, _ = cv2.Rodrigues(rvec)
        n = R[:, 2]                                            # tag's face direction, in the camera frame
        yaw, pitch, roll = tag_angles(R[:, 0], -R[:, 1], -n)   # 0 = tag faces the camera squarely
        out.append({"id": int(tid), "x": x, "y": y, "z": z, "range": math.sqrt(x * x + y * y + z * z),
                    "bearing": math.degrees(math.atan2(-x, y)), "elevation": math.degrees(math.atan2(z, y)),
                    "yaw": yaw, "pitch": pitch, "roll": roll, "corners": pts.tolist(), "center": pts.mean(axis=0).tolist()})
    return out


def draw(img, dets):
    """Copy of the picture with the found tags outlined and labelled (for the Test bench preview)."""
    out = img.copy()
    for d in dets:
        pts = np.array(d["corners"], np.int32).reshape(-1, 1, 2)
        cv2.polylines(out, [pts], True, (40, 230, 60), 2)
        cx, cy = (int(v) for v in d["center"])
        cv2.putText(out, f"{d['id']}  {d['range'] / 12:.1f}ft", (cx - 30, cy - 12), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (40, 230, 60), 2, cv2.LINE_AA)
    return out
