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


def detect(img, lens, tag_size=3.25):
    """Find 36h11 tags in an RGB (or gray) picture. lens: (fx, cx, cy) in pixels (what the code's calibration
    says), or a horizontal FOV in degrees (centered lens). Returns a list of dicts with the FTC ftcPose values:
    x (right), y (forward), z (up) in inches, range, bearing (left +, deg), elevation (up +, deg),
    plus id, corners (pixels) and center (pixels)."""
    gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
    h, w = gray.shape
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
        yaw = math.degrees(math.atan2(n[0], -n[2]))            # 0 = tag faces the camera squarely
        out.append({"id": int(tid), "x": x, "y": y, "z": z, "range": math.sqrt(x * x + y * y + z * z),
                    "bearing": math.degrees(math.atan2(-x, y)), "elevation": math.degrees(math.atan2(z, y)),
                    "yaw": yaw, "corners": pts.tolist(), "center": pts.mean(axis=0).tolist()})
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
