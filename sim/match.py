"""Match timing (AUTO 0:30, transition 0:08, TELEOP 2:00) and BIOBUZZ scoring (Table 10-2)."""
from . import geometry as G
from .referee import Referee
from .world import IN_CELL


class Match:
    def __init__(self, world):
        self.world = world
        self.phase = "idle"          # idle | auto | transition | teleop | settle | done
        self.t = 0.0                 # time inside the current phase
        self.auto_snapshot = None
        self.final = None
        self.unlocked = {"red": 0, "blue": 0}
        self.entered = {"red": 0, "blue": 0}
        self.enter_delay = {"red": 0.0, "blue": 0.0}
        self.sandbox_pending = {"red": 0, "blue": 0}   # Sandbox: tips whose NECTAR the human player still owes
        self.auto_human_player = True
        self.random_start = True     # START MATCH puts robots at a random legal start (G304)
        self.listeners = []          # callables(phase) when the phase changes
        world.on_tip = self._on_tip
        self.referee = Referee(world, self)        # calls fouls; points go to the other alliance
        world.referee = self.referee

    # ------------------------------------------------------------------ control
    def start(self):
        self.world.reset_field()
        if self.random_start:
            self.world.random_start()
        self.world.time = 0.0
        self.auto_snapshot = None
        self.final = None
        self.unlocked = {"red": 0, "blue": 0}
        self.entered = {"red": 0, "blue": 0}
        self.sandbox_pending = {"red": 0, "blue": 0}
        self.referee.reset()
        self._set_phase("auto")

    def abort(self):
        self._set_phase("idle")

    @property
    def running(self):
        return self.phase in ("auto", "transition", "teleop", "settle")

    def _set_phase(self, p):
        self.phase = p
        self.t = 0.0
        for cb in self.listeners:
            cb(p)

    def time_left(self):
        if self.phase == "auto":
            return G.AUTO_TIME - self.t
        if self.phase == "transition":
            return G.TRANSITION_TIME - self.t
        if self.phase == "teleop":
            return G.TELEOP_TIME - self.t
        return 0.0

    def endgame(self):
        return self.phase == "teleop" and self.time_left() <= G.ENDGAME_TIME

    def _on_tip(self, hive):
        al = hive.alliance
        if self.running:
            self.unlocked[al] += 1
            self.enter_delay[al] = 1.5
            if self.phase in ("auto", "transition"):
                self.world.log(f"{al} NECTAR unlocked: the human player enters it when TELEOP starts")
        else:
            # Sandbox: no match clock, so the human player enters one NECTAR per tip right away
            self.sandbox_pending[al] += 1
            self.enter_delay[al] = 1.5

    # ------------------------------------------------------------------ step
    def step(self, dt):
        if not self.running:
            if self.auto_human_player and self.phase == "idle":
                for al in ("red", "blue"):
                    if self.sandbox_pending[al] <= 0:
                        continue
                    self.enter_delay[al] = max(0.0, self.enter_delay[al] - dt)
                    if self.enter_delay[al] <= 0:
                        if self.world.enter_nectar(al):
                            self.sandbox_pending[al] -= 1
                        else:
                            self.sandbox_pending[al] = 0         # all 5 already entered
                            self.world.log(f"{al} has no NECTAR left to enter")
                        self.enter_delay[al] = 1.0
            return
        self.t += dt
        if self.phase == "auto" and self.t >= G.AUTO_TIME:
            self.auto_snapshot = self._robot_points(auto=True)
            self.world.log("AUTO over - transition (8 s)")
            self._set_phase("transition")
        elif self.phase == "transition" and self.t >= G.TRANSITION_TIME:
            self.world.log("TELEOP started")
            self._set_phase("teleop")
        elif self.phase == "teleop":
            if self.t >= G.TELEOP_TIME:
                self.world.log("MATCH over - waiting for things to stop moving")
                self._set_phase("settle")
            elif self.endgame() and self.t - dt < G.TELEOP_TIME - G.ENDGAME_TIME:
                self.world.log("60 seconds left: FLOWERS open, all NECTAR available")
        elif self.phase == "settle" and self.t >= 2.0:
            self.final = self.score()
            self._set_phase("done")
        # human player enters nectar into the loading zone
        if self.auto_human_player and self.phase == "teleop":
            for al in ("red", "blue"):
                allowed = 5 if self.endgame() else self.unlocked[al]
                self.enter_delay[al] = max(0.0, self.enter_delay[al] - dt)
                if self.entered[al] < allowed and self.enter_delay[al] <= 0:
                    if self.world.enter_nectar(al):
                        self.entered[al] += 1
                    self.enter_delay[al] = 1.0

    # ------------------------------------------------------------------ scoring
    def _robot_points(self, auto):
        out = {"red": {"leave": 0, "park": 0}, "blue": {"leave": 0, "park": 0}}
        for r in self.world.robots:
            if auto and not r.touching_wall():
                out[r.alliance]["leave"] += G.PTS_LEAVE
            if self.world.robot_in_zone(r):
                out[r.alliance]["park"] += G.PTS_PARK
        return out

    def score(self):
        """Score breakdown for both alliances (live estimate while running, final when done)."""
        w = self.world
        if self.final is not None and self.phase == "done":
            return self.final
        auto_end = G.AUTO_TIME + G.TRANSITION_TIME
        in_match = self.phase != "idle"
        if self.auto_snapshot is not None:
            auto_rp = self.auto_snapshot
        else:
            auto_rp = self._robot_points(auto=True)
        now_rp = self._robot_points(auto=False)
        res = {}
        gardens = w.garden_counts()
        flowers = [w.flower_status(f) for f in w.flowers]
        for al in ("red", "blue"):
            h = w.hives[al]
            if in_match:
                tips_auto = sum(1 for t in h.tips if t <= auto_end)
                tips_tele = len(h.tips) - tips_auto
            else:
                tips_auto, tips_tele = 0, len(h.tips)
            cell = len([b for b in h.cells[h.up_side] if w.state[b] == IN_CELL])
            owned = sum(len(sc) for sc, owner, _ in flowers if owner == al)
            bottom = sum(1 for _, _, bt in flowers if bt == al)
            d = {
                "LEAVE": auto_rp[al]["leave"] if in_match else 0,
                "AUTO PARK": auto_rp[al]["park"] if in_match else 0,
                "HIVE TIPS (auto)": tips_auto * G.PTS_TIP,
                "HIVE TIPS (teleop)": tips_tele * G.PTS_TIP,
                "In CELL": cell * G.PTS_CELL,
                "FLOWER owned": owned * G.PTS_FLOWER_OWNED,
                "Bottom NECTAR": bottom * G.PTS_BOTTOM_NECTAR,
                "GARDEN": gardens[al] * G.PTS_GARDEN,
                "PARK": now_rp[al]["park"],
                "PENALTIES": self.referee.points_for(al) if in_match else 0,
            }
            total = sum(d.values())
            rp = []
            if d["LEAVE"] + d["AUTO PARK"] + d["PARK"] >= 16:
                rp.append("SWARM")
            if len(h.tips) >= 4:
                rp.append("POLLINATOR 1")
            if len(h.tips) >= 7:
                rp.append("POLLINATOR 2")
            res[al] = {"items": d, "total": total, "tips": len(h.tips), "rp": rp}
        return res
