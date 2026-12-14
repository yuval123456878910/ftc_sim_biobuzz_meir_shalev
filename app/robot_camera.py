"""The robot camera's picture: renders the field from where the camera is mounted on the robot (its position,
yaw, pitch and field of view from the robot config) into a hidden 640x480 picture, makes it look like a real camera
(motion blur, rolling-shutter skew) and finds the AprilTags IN THAT PICTURE with OpenCV (sim/tag_detect.py).

The robot code's AprilTagProcessor gets exactly these detections; the Test bench shows the same picture.
"""
import math
import threading
import traceback
from concurrent.futures import ThreadPoolExecutor

import builtins

from panda3d.core import BitMask32, PerspectiveLens, Texture
from ursina import scene, window

from sim import hardware as H
from sim import tag_detect as T

W, H_PX = H.CAM_W, H.CAM_H
MAIN_MASK = BitMask32.bit(0)       # what the screen camera draws
ROBOT_CAM_MASK = BitMask32.bit(1)  # what robot cameras draw (overlays and labels are hidden from them)


def _base():
    return builtins.base


def hide_from_robot_cameras(entity):
    """Overlay lines, labels, the ghost... are only drawn on screen, never in the robot's camera picture."""
    entity.hide(ROBOT_CAM_MASK)


class _Rig:
    """One offscreen picture for one camera of one robot."""

    def __init__(self):
        b = _base()
        self.tex = Texture("robot camera")
        self.buf = b.win.makeTextureBuffer("robot camera", W, H_PX, self.tex, to_ram=True)
        self.buf.setSort(-50)
        self.buf.setClearColor(window.color)
        self.lens = PerspectiveLens()
        self.lens.setNearFar(0.5, 600)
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
        hfov = float(c.get("fov", 70))
        self.lens.setFov(hfov, T.vfov_deg(W, H_PX, hfov))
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

    def destroy(self):
        b = _base()
        self.np.removeNode()
        b.graphicsEngine.removeWindow(self.buf)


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
        #   "while shooting" (default): only while a launcher's flywheel runs, else the fast geometric check
        #   "always": every frame of the camera;  "never": always the geometric check (fastest)
        self.mode = "while shooting"
        self.enabled = T.available()
        if self.enabled:
            _base().camNode.setCameraMask(MAIN_MASK)
            H.IMAGE_CAMERA = self

    # ---- called by the simulator (any thread)
    def wants(self, robot, c):
        if not self.enabled or robot is not self.app.robot or self.app.rp or self.mode == "never":
            return False
        return self.mode == "always" or self.shooting(robot)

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
                best = min(best or 1e9, max(1.0 / fps, 1.0 / 30))   # >30 pictures/s is too slow to draw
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
            if rig is None:
                rig = self.rigs[name] = _Rig()
            rig.aim(r, c)
            exp, readout, px_deg = H.camera_motion(r, c)
            rate = math.degrees(r.w)                       # camera turning left -> picture slides right
            rig.meta = {"robot": r, "c": c, "st": st, "t": self.app.world.time, "pose": (r.x, r.y, r.th),
                        "blur": abs(rate) * exp * px_deg, "shear": rate * px_deg * readout,
                        "lag": exp / 2 + readout / 2 + H.CAM_PROCESS_S}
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
        seen_geo = {t["id"] for t in H.camera_view(self.app.world, r, c)["tags"]} if st is not None else set()
        self.busy.add(name)
        self.pool.submit(self._detect, name, img, m, float(c.get("fov", 70)), known, seen_geo)

    def _detect(self, name, img, m, fov, known, seen_geo):
        """Worker thread: blur / skew the picture like the real camera, find the tags, hand the frame over."""
        try:
            st = m["st"]
            pic = T.degrade(img, m["blur"], m["shear"])
            dets = T.detect(pic, fov, H.TAG_SIZE_IN)
            tags = []
            for d in dets:
                cands = known.get(d["id"])
                tp, tn = (cands[0] if cands else ((0.0, 0.0, 0.0), (0.0, 0.0, 1.0)))
                tags.append({"id": d["id"], "pos": tp, "normal": tn, "dist": d["range"], "cx": d["x"], "cy": d["y"],
                             "cz": d["z"], "bearing": d["bearing"], "elev": d["elevation"], "tag_yaw": d["yaw"],
                             "blur_px": m["blur"]})
            found = {t["id"] for t in tags}
            frame = {"t": m["t"], "ready": m["t"] + m["lag"], "tags": tags, "lost": len(seen_geo - found),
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
