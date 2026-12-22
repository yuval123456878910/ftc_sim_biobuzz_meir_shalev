"""The robot camera's picture: renders the field from where the camera is mounted on the robot (its position,
yaw, pitch and field of view from the robot config) into a hidden 640x480 picture, makes it look like a real camera
(lens focus, motion blur, rolling-shutter skew) and finds the AprilTags IN THAT PICTURE with OpenCV (sim/tag_detect.py).

The robot code's AprilTagProcessor gets exactly these detections; the Test bench shows the same picture.
"""
import math
import threading
import time
import traceback
from concurrent.futures import ThreadPoolExecutor

import builtins

from panda3d.core import BitMask32, GraphicsOutput, PerspectiveLens, Texture
from ursina import scene, window

from sim import hardware as H
from sim import tag_detect as T

W, H_PX = H.CAM_W, H.CAM_H
NEAR, FAR = 0.5, 600.0
MAIN_MASK = BitMask32.bit(0)       # what the screen camera draws
ROBOT_CAM_MASK = BitMask32.bit(1)  # what robot cameras draw (overlays and labels are hidden from them)


def _base():
    return builtins.base


def hide_from_robot_cameras(entity):
    """Overlay lines, labels, the ghost... are only drawn on screen, never in the robot's camera picture."""
    entity.hide(ROBOT_CAM_MASK)


class _Rig:
    """One offscreen picture for one camera of one robot."""

    def __init__(self, with_depth=False):
        b = _base()
        self.tex = Texture("robot camera")
        self.buf = b.win.makeTextureBuffer("robot camera", W, H_PX, self.tex, to_ram=True)
        # the Test bench picture also reads how far every pixel is, so the whole picture blurs out of focus;
        # the code's pictures while shooting only blur the tags (same detections, much faster)
        self.with_depth = with_depth
        self.depth = None
        if with_depth:
            self.depth = Texture("robot camera depth")
            self.depth.setFormat(Texture.F_depth_component32)
            self.buf.addRenderTexture(self.depth, GraphicsOutput.RTMCopyRam, GraphicsOutput.RTPDepth)
        self.buf.setSort(-50)
        self.buf.setClearColor(window.color)
        self.lens = PerspectiveLens()
        self.lens.setNearFar(NEAR, FAR)
        self.lens.setFilmSize(W, H_PX)                   # film in pixels: focal length and offset in pixels too
        self.np = b.makeCamera(self.buf, lens=self.lens, camName="robot camera")
        self.np.reparentTo(scene)
        self.np.node().setCameraMask(ROBOT_CAM_MASK)
        self.buf.setActive(False)
        self.state = "idle"              # idle -> rendering (drawn at the end of this frame) -> read next frame
        self.meta = None

    def aim(self, robot, c):
        """Put the rig where the camera is mounted, looking the way it looks."""
        p, f = robot.comp_world(c)
        yaw = robot.th + math.radians(c.get("yaw", 0))
        rgt = (math.sin(yaw), -math.cos(yaw), 0.0)
        u = (f[1] * rgt[2] - f[2] * rgt[1], f[2] * rgt[0] - f[0] * rgt[2], f[0] * rgt[1] - f[1] * rgt[0])
        if u[2] < 0:
            u = tuple(-v for v in u)
        fx, cx, cy = H.lens(c)                            # the real lens: focal length and where its center falls
        self.lens.setFocalLength(fx)
        self.lens.setFilmOffset(W / 2 - cx, cy - H_PX / 2)
        V = _v
        self.np.setPos(V(*p))
        self.np.lookAt(V(p[0] + f[0], p[1] + f[1], p[2] + f[2]), V(*u) - V(0, 0, 0))

    def render(self):
        self.buf.setActive(True)
        self.buf.setOneShot(True)        # draw once, at the end of this frame
        self.state = "rendering"

    def image(self):
        """The last picture as an RGB numpy array (top row first), or None."""
        if not self.tex.hasRamImage():
            return None
        data = self.tex.getRamImageAs("RGB")
        img = T.np.frombuffer(bytes(data), T.np.uint8)
        if img.size != W * H_PX * 3:
            return None
        return img.reshape(H_PX, W, 3)[::-1].copy()

    def depth_in(self):
        """Distance along the camera's axis of every pixel (inches, top row first), or None."""
        if self.depth is None or not self.depth.hasRamImage():
            return None
        raw = bytes(self.depth.getRamImage())
        if len(raw) != W * H_PX * 4:
            return None
        d = T.np.frombuffer(raw, T.np.float32).reshape(H_PX, W)[::-1]
        return NEAR * FAR / (FAR - d * (FAR - NEAR))       # depth buffer (0..1) -> inches

    def destroy(self):
        b = _base()
        self.np.removeNode()
        b.graphicsEngine.removeWindow(self.buf)


def _tag_box(view, t, lens):
    """Where a tag (with its white margin) lands in the picture: (x0, y0, x1, y1) pixels, or None."""
    fx, cx, cy = lens
    p, f, rgt, u = view["pos"], view["f"], view["r"], view["u"]
    tp, tn = t["pos"], t["normal"]
    side = (1.0, 0.0, 0.0) if abs(tn[0]) < 0.9 else (0.0, 1.0, 0.0)          # two directions in the tag's plane
    d = sum(a * b for a, b in zip(side, tn))
    side = [a - d * b for a, b in zip(side, tn)]
    n = math.sqrt(sum(a * a for a in side)) or 1.0
    side = [a / n for a in side]
    up = [tn[1] * side[2] - tn[2] * side[1], tn[2] * side[0] - tn[0] * side[2], tn[0] * side[1] - tn[1] * side[0]]
    h = H.TAG_SIZE_IN * 10 / 8 / 2
    us, vs = [], []
    for a, b in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
        q = [tp[i] + h * (a * side[i] + b * up[i]) - p[i] for i in range(3)]
        Y = sum(x * y for x, y in zip(q, f))
        if Y <= 0.1:
            return None
        us.append(cx + fx * sum(x * y for x, y in zip(q, rgt)) / Y)
        vs.append(cy - fx * sum(x * y for x, y in zip(q, u)) / Y)
    return min(us), min(vs), max(us), max(vs)


def _v(x, y, z):
    from ursina import Vec3
    return Vec3(x, z, y)


class RobotCamera:
    """Pictures for the robot's cameras. Plugged into sim.hardware as IMAGE_CAMERA."""

    def __init__(self, app):
        self.app = app
        self.rigs = {}                   # camera name -> _Rig
        self.pending = {}                # camera name -> (robot, c, st) frames the sim asked for
        self.preview = {}                # camera name -> last picture info for the Test bench
        self.want_preview = None         # camera name the Test bench shows (rendered ~10x/s even when paused)
        self._preview_t = 0.0
        self.lock = threading.Lock()
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="apriltag")   # detection off the UI thread
        self.busy = set()                # cameras whose last picture is still being searched for tags
        # when the code's tags come from the rendered picture (Test bench -> Camera):
        #   "always" (default): every frame of the camera, like the real camera. If that drops the app under
        #       MIN_FPS (or into slow motion) for FALLBACK_AFTER s, it falls back to "while shooting" for a while
        #       and then tries again (see _guard)
        #   "while shooting": only while a launcher's flywheel runs, else the fast geometric check
        #   "never": always the geometric check (fastest)
        self.mode = "always"
        self.fallback_until = 0.0        # wall time until which "always" acts like "while shooting"
        self._fallback_len = 30.0
        self._slow_for = 0.0
        self._fps = 60.0
        self.enabled = T.available()
        if self.enabled:
            _base().camNode.setCameraMask(MAIN_MASK)
            H.IMAGE_CAMERA = self

    # ---- called by the simulator (any thread)
    MIN_FPS = 30.0
    FALLBACK_AFTER = 3.0

    def always_now(self):
        """True while "always" really draws the picture all the time (not fallen back to "while shooting")."""
        return self.mode == "always" and time.perf_counter() >= self.fallback_until

    def wants(self, robot, c):
        if not self.enabled or robot is not self.app.robot or self.app.rp or self.mode == "never":
            return False
        return self.always_now() or self.shooting(robot)

    def _guard(self, dt):
        """Keep the app at MIN_FPS+: if drawing the picture all the time makes it too slow (fps under MIN_FPS
        or the simulation in slow motion) for FALLBACK_AFTER s, draw it only while shooting for a while."""
        if dt <= 0:
            return
        self._fps += (1.0 / dt - self._fps) * min(1.0, dt * 2)          # ~0.5 s average
        if not self.always_now() or self.shooting(self.app.robot) or not getattr(self.app.robot, "cam_frames", None):
            self._slow_for = 0.0             # only judge "always" by the frames it adds when not shooting
            return
        slow = self._fps < self.MIN_FPS or getattr(self.app, "sim_rate", 1.0) < 0.9
        self._slow_for = self._slow_for + dt if slow else 0.0
        if self._slow_for >= self.FALLBACK_AFTER:
            self.fallback_until = time.perf_counter() + self._fallback_len
            self._fallback_len = min(self._fallback_len * 2, 600.0)
            self._slow_for = 0.0
            try:
                self.app.status(f"Camera picture only while shooting for {self._fallback_len / 2:.0f} s: "
                                f"drawing it all the time was under {self.MIN_FPS:.0f} fps")
            except Exception:
                pass

    def frame_period(self):
        """Sim seconds between two pictures of a camera that is being drawn right now (None: none is).
        The app never lets the simulation run further than this in one screen frame, so the camera gets
        all its pictures even on a slow PC (the simulation slows down instead of the camera)."""
        r = self.app.robot
        best = None
        for name in list(getattr(r, "cam_frames", {})):
            c = r.comp(name)
            fps = float(c.get("fps", 0) or 0) if c else 0.0
            if fps > 0 and self.wants(r, c):
                best = min(best or 1e9, max(1.0 / fps, 1.0 / H.PICTURES_PER_S))
        return best

    @staticmethod
    def shooting(robot):
        """True while a launcher's flywheel motor is driven (spinning up, aiming or firing)."""
        for c in robot.components:
            if c["type"] == "launcher":
                m = robot.motors.get(c.get("motor", ""))
                if m is not None and abs(m.applied) > 0.05:
                    return True
        return False

    def request(self, world, robot, c, st):
        with self.lock:
            self.pending[c["name"]] = (robot, c, st)

    # ---- called by the app once per frame, after the physics steps
    def update(self, dt):
        if not self.enabled:
            return
        self._guard(dt)
        robot = self.app.robot
        # 1) pictures drawn at the end of the last frame: find the tags, hand the frame to the code
        for name, rig in self.rigs.items():
            if rig.state == "rendering":
                rig.state = "idle"
                self._process(rig, name)
        # 2) new pictures the code's cameras need (30 / 100 per second...) or the Test bench preview
        with self.lock:
            todo = dict(self.pending)
            self.pending.clear()
        self._preview_t -= dt
        if self.want_preview and self.want_preview not in todo and self._preview_t <= 0:
            c = robot.comp(self.want_preview)
            if c is not None:
                todo[self.want_preview] = (robot, c, None)
                self._preview_t = 0.1
        for name, (r, c, st) in todo.items():
            rig = self.rigs.get(name)
            need_depth = self.want_preview == name
            if rig is not None and rig.with_depth != need_depth and rig.state == "idle":
                rig.destroy()
                rig = None
            if rig is None:
                rig = self.rigs[name] = _Rig(need_depth)
            rig.aim(r, c)
            exp, readout, px_deg = H.camera_motion(r, c)
            rate = math.degrees(r.w)                       # camera turning left -> picture slides right
            rig.meta = {"robot": r, "c": c, "st": st, "t": self.app.world.time, "pose": (r.x, r.y, r.th),
                        "blur": abs(rate) * exp * px_deg, "shear": rate * px_deg * readout,
                        "lag": exp / 2 + readout / 2 + H.CAM_PROCESS_S,
                        "focus": float(c.get("focus_in", 0) or 0),
                        "aperture_px": float(c.get("aperture_mm", 1.4)) / 25.4 * H.lens(c)[0],
                        "sensor": H.camera_sensor(r, c),
                        "code_lens": H.code_lens(r, c),
                        "decimation": getattr(r, "cam_decimation", {}).get(c["name"], 2.0)}
            rig.render()

    def _process(self, rig, name):
        """Main thread: read the picture back, then search it for tags on the worker thread."""
        m = rig.meta
        img = rig.image()
        if img is None or m is None:
            return
        if name in self.busy:            # still busy with the last picture: this one is dropped, like on a slow hub
            return
        r, c, st = m["robot"], m["c"], m["st"]
        known = {}
        for tid, tp, tn in self.app.world.all_tags():
            known.setdefault(tid, []).append((tp, tn))
        view = H.camera_view(self.app.world, r, c)
        seen_geo = {t["id"] for t in view["tags"]} if st is not None else set()
        # lens focus: each tag in view is blurred by how far it is from the distance the lens is focused at
        depth = rig.depth_in() if m["focus"] > 0 else None
        spots = [(box, H.defocus_px(c, t["dist"])) for t in view["tags"]
                 for box in [_tag_box(view, t, H.lens(c))] if box] if m["focus"] > 0 and depth is None else []
        self.busy.add(name)
        self.pool.submit(self._detect, name, img, depth, spots, m, known, seen_geo)

    def _detect(self, name, img, depth, spots, m, known, seen_geo):
        """Worker thread: focus blur, motion blur and skew like the real camera, then find the tags with the lens
        values the robot CODE uses (its calibration), hand the frame over."""
        try:
            st = m["st"]
            bright, gain_x = m["sensor"][:2]
            rng = T.np.random.default_rng()

            def camera_like(p):        # lens focus, motion blur / rolling-shutter skew, then the sensor
                p = T.defocus(p, depth, m["focus"], m["aperture_px"]) if depth is not None else T.defocus_spots(p, spots)
                p = T.degrade(p, m["blur"], m["shear"])
                return T.expose(p, bright, gain_x, rng)
            # the tags are searched in the gray picture (like the SDK); color only for the Test bench to show
            pic_gray = camera_like(T.cv2.cvtColor(img, T.cv2.COLOR_RGB2GRAY))
            # what a team's own vision processor measures on this picture (sent with the frame): the average
            # brightness, and the spread of the sharpness filter on the middle half (gray -> 3x3 blur -> Laplacian)
            gh, gw = pic_gray.shape[:2]
            mid = pic_gray[gh // 4:gh // 4 + gh // 2, gw // 4:gw // 4 + gw // 2]
            lap = T.cv2.Laplacian(T.cv2.GaussianBlur(mid, (3, 3), 0), T.cv2.CV_32F)
            stats = (float(pic_gray.mean()), float(lap.std()))
            dets = T.detect(pic_gray, m["code_lens"], H.TAG_SIZE_IN, m.get("decimation", 2.0))
            pic = camera_like(img) if self.want_preview == name else None
            tags = []
            for d in dets:
                cands = known.get(d["id"])
                tp, tn = (cands[0] if cands else ((0.0, 0.0, 0.0), (0.0, 0.0, 1.0)))
                tags.append({"id": d["id"], "pos": tp, "normal": tn, "dist": d["range"], "cx": d["x"], "cy": d["y"],
                             "cz": d["z"], "bearing": d["bearing"], "elev": d["elevation"], "tag_yaw": d["yaw"],
                             "tag_pitch": d["pitch"], "tag_roll": d["roll"],
                             "blur_px": m["blur"]})
            found = {t["id"] for t in tags}
            frame = {"t": m["t"], "ready": m["t"] + m["lag"], "tags": tags, "lost": len(seen_geo - found),
                     "stats": stats,
                     "blur": m["blur"], "pose": m["pose"], "image": True}
            if st is not None:
                st.setdefault("queue", []).append(frame)
            self.preview[name] = {"img": pic, "dets": dets, "frame": frame, "time": m["t"]}
        except Exception:
            traceback.print_exc()
        finally:
            self.busy.discard(name)

    def clear(self):
        for rig in self.rigs.values():
            rig.destroy()
        self.rigs.clear()
        self.preview.clear()
