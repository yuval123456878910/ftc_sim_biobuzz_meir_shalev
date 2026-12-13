"""Replay: records what the field looked like (robots, balls, HIVEs, score, timer, telemetry) about
30 times per simulated second, so a match or test run can be played back slowly, scrubbed and stepped.
It only records pictures of the run: playing back never changes the live simulation."""
import bisect
import json

import numpy as np

EXT = ".ftcreplay"
FORMAT = 1

RATE = 30.0                  # frames per simulated second
MAX_SECONDS = 20 * 60        # keep the last 20 minutes


class Frame:
    __slots__ = ("t", "robots", "pos", "state", "kind", "hives", "hud", "extra")

    def __init__(self, t, robots, pos, state, kind, hives, hud, extra=None):
        self.t, self.robots, self.pos, self.state, self.kind, self.hives, self.hud = (
            t, robots, pos, state, kind, hives, hud)
        self.extra = extra           # overlay data (sensor lines/labels, the code's pose), JSON-able


class ReplayRecorder:
    def __init__(self):
        self.frames = []
        self.times = []
        self._kind = None            # the kind array is shared between frames while it doesn't change
        self.hud = {}

    def clear(self):
        self.frames, self.times, self._kind = [], [], None

    @property
    def duration(self):
        return (self.times[-1] - self.times[0]) if len(self.times) > 1 else 0.0

    def record(self, world, extra_fn=None):
        t = world.time
        if self.times and t < self.times[-1] - 1e-9:
            self.clear()                                   # the clock went back: a new run
        if self.times and t - self.times[-1] < 1.0 / RATE - 1e-9:
            return
        kind = world.kind
        if self._kind is None or len(self._kind) != len(kind) or not np.array_equal(self._kind, kind):
            self._kind = kind.astype(np.int8)
        self.frames.append(Frame(
            t, [(r.id, float(r.x), float(r.y), float(r.th)) for r in world.robots],
            world.pos.astype(np.float32), world.state.astype(np.int8), self._kind,
            {al: float(h.angle) for al, h in world.hives.items()}, dict(self.hud),
            extra_fn() if extra_fn else None))
        self.times.append(t)
        if t - self.times[0] > MAX_SECONDS:
            drop = len(self.frames) // 10
            del self.frames[:drop]
            del self.times[:drop]

    def index_at(self, t):
        if not self.times:
            return -1
        return max(0, min(len(self.times) - 1, bisect.bisect_right(self.times, t) - 1))

    # ------------------------------------------------------------------ files
    def save(self, path, robots_meta, info=None):
        """Write the recording to one compressed file (numpy .npz with plain arrays + JSON; no
        pickled Python objects, so opening a replay someone sent you is safe)."""
        fr = self.frames
        if not fr:
            raise ValueError("nothing recorded")
        nf = len(fr)
        nb = max(len(f.pos) for f in fr)
        nr = max(len(f.robots) for f in fr)
        count = np.array([len(f.pos) for f in fr], dtype=np.int32)
        pos = np.zeros((nf, nb, 3), dtype=np.float32)
        state = np.full((nf, nb), 5, dtype=np.int8)        # padding = GONE (hidden)
        kind = np.zeros((nf, nb), dtype=np.int8)
        robots = np.full((nf, nr, 4), np.nan, dtype=np.float32)
        hives = np.zeros((nf, 2), dtype=np.float32)
        hud_list, hud_index, hud_ids = [], np.zeros(nf, dtype=np.int32), {}
        for i, f in enumerate(fr):
            n = len(f.pos)
            pos[i, :n], state[i, :n], kind[i, :n] = f.pos, f.state, f.kind
            for k, rr in enumerate(f.robots):
                robots[i, k] = rr
            hives[i] = (f.hives.get("red", 0.0), f.hives.get("blue", 0.0))
            key = json.dumps(f.hud, sort_keys=True)
            if key not in hud_ids:
                hud_ids[key] = len(hud_list)
                hud_list.append(f.hud)
            hud_index[i] = hud_ids[key]
        meta = {"format": FORMAT, "robots": robots_meta, "info": info or {}, "huds": hud_list,
                "extras": [f.extra for f in fr]}
        with open(path, "wb") as fh:
            np.savez_compressed(fh, times=np.array(self.times, dtype=np.float64), count=count, pos=pos,
                                state=state, kind=kind, robots=robots, hives=hives, hud_index=hud_index,
                                meta=np.frombuffer(json.dumps(meta).encode("utf-8"), dtype=np.uint8))

    @classmethod
    def load(cls, path):
        """Returns (recorder, meta)."""
        with np.load(path, allow_pickle=False) as z:
            meta = json.loads(bytes(z["meta"]).decode("utf-8"))
            if int(meta.get("format", 0)) > FORMAT:
                raise ValueError("this replay was made by a newer version of the simulator")
            times, count, pos, state, kind = z["times"], z["count"], z["pos"], z["state"], z["kind"]
            robots, hives, hud_index = z["robots"], z["hives"], z["hud_index"]
        huds = meta.get("huds", [])
        extras = meta.pop("extras", None) or []
        rec = cls()
        for i in range(len(times)):
            n = int(count[i])
            rr = [(int(a[0]), float(a[1]), float(a[2]), float(a[3])) for a in robots[i] if not np.isnan(a[0])]
            hud = huds[int(hud_index[i])] if 0 <= int(hud_index[i]) < len(huds) else {}
            rec.frames.append(Frame(float(times[i]), rr, pos[i, :n], state[i, :n], kind[i, :n],
                                    {"red": float(hives[i, 0]), "blue": float(hives[i, 1])}, hud,
                                    extras[i] if i < len(extras) else None))
            rec.times.append(float(times[i]))
        return rec, meta
