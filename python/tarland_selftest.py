"""
tarland_selftest.py - a software stand-in for the copter, rover and clock.

It lets you check the TEST SCRIPTS themselves (scenario logic, logging, plots, reports) in seconds
without ArduPilot:   python3 tarland_sitl_branches.py --fake

The fake copter contains a small Python port of the TARLAND supervisor (mode_tarland_fsm.h) and crude
physics. It is NOT the firmware: a PASS here proves the script works, not that the firmware does.
"""

import math

import tarland_tools as tt
try:
    from drone_mavlink import TARLAND_STATES
except ImportError:      # pymavlink not installed: fine for the --fake self-test
    TARLAND_STATES = ["INITIALIZE", "TARGET_ACQ", "FOLLOW", "APPROACH", "DESCENT", "TERMINAL",
                      "TOUCHDOWN", "HOLD", "ABORT", "RECOVERY", "LAND"]

HOME = (-35.3632, 149.1652)
GROUND = 584.0          # AMSL of the take-off point and of the target
SIM_GROUND = 583.8      # where the fake copter actually touches down (0.2 m under the target)

DEFAULTS = {"FOLL_ENABLE": 1, "FOLL_SYSID": 0, "FOLL_POS_P": 0.3,
            "TLND_DESC_OFS": 1.5, "TLND_FOLL_DIST": 1.0, "TLND_HOVER_ALT": 15.0, "TLND_INT_ALT": 10.0,
            "TLND_INT_DIST": 5.0, "TLND_DESC_SPD": 30.0, "TLND_TRK_TMO": 1.0, "TLND_TRK_OK": 1.0,
            "TLND_HOLD_TMO": 5.0, "TLND_HOLD_CLMB": 2.0, "TLND_DESC_XYMX": 2.0, "TLND_ABRT_XY": 2.0,
            "TLND_TERM_LOST": 1.0, "TLND_ABRT_CLMB": 5.0, "TLND_ABRT_SPD": 100.0, "TLND_RCV_TMO": 15.0,
            "TLND_MAX_RETRY": 2, "TLND_INIT_TMO": 3.0, "TLND_APP_HYST": 1.5, "TLND_TERM_BAND": 0.5,
            "TLND_LOSS_TOL": 0.5, "TLND_XY_TOL": 0.5, "TLND_TD_HGT": 1.0, "TLND_TD_CONF": 1.0}

EVENT = {("INITIALIZE", "TARGET_ACQ"): "Valid target", ("INITIALIZE", "ABORT"): "Initialization failure"}
EVENT.update(tt.EDGE_LABEL)


class FakeClock:
    def __init__(self):
        self.t = 1000.0

    def now(self):
        return self.t

    def sleep(self, s):
        self.t += max(0.0, s)

    def install(self):
        tt._clock["now"], tt._clock["sleep"] = self.now, self.sleep


class FakeRover:
    """Drives at the commanded velocity; same methods as RoverMavlink."""

    def __init__(self, clock):
        self.clock, self.n, self.e, self.vn, self.ve, self.t = clock, 40.0, -30.0, 0.0, 0.0, clock.now()

    def _adv(self):
        t = self.clock.now()
        self.n += self.vn * (t - self.t)
        self.e += self.ve * (t - self.t)
        self.t = t

    def start(self): pass
    def poll(self): self._adv()

    def drive(self, vn, ve):
        self._adv()
        self.vn, self.ve = vn, ve

    def stop(self): self.drive(0.0, 0.0)

    def latest_gps(self, max_age=1.0):
        self._adv()
        lat, lon = tt.to_ll(HOME, self.n, self.e)
        return {"lat": lat, "lon": lon, "alt": GROUND, "relative_alt": 0.0,
                "vx": self.vn, "vy": self.ve, "vz": 0.0}

    get_gps_position = latest_gps


class FakeDrone:
    class _Conn:
        flightmode = "GUIDED"

    def __init__(self, clock):
        self.clock, self.mav_conn = clock, FakeDrone._Conn()
        self.params, self.armed = dict(DEFAULTS), False
        self.n = self.e = 0.0
        self.alt = GROUND
        self.target_src_system = 42
        self.tstate = "INITIALIZE"
        self.last = None            # last FOLLOW_TARGET: (t, n, e, alt, vn, ve)
        self.diag, self.trans, self.t_step = {}, [], clock.now()
        self.ground_t = self.contact_t = None

    # ---- generic wrapper API ------------------------------------------------
    def get_param(self, name, timeout=2.0): return self.params.get(name)
    def set_param(self, name, value, timeout=2.0):
        if name not in self.params:
            return False
        self.params[name] = value
        return True
    def snapshot_params(self, names): return {n: self.params.get(n) for n in names}
    def is_armed(self): return self.armed
    def clear_tarland(self): self.diag, self.trans = {}, []

    def arm_and_takeoff(self, altitude, timeout=90.0):
        self.armed, self.alt, self.mav_conn.flightmode = True, GROUND + altitude, "GUIDED"
        return self.latest_gps()

    def land_and_disarm(self, timeout=150.0):
        if self.armed:
            self.set_mode("LAND")
            for _ in range(2000):
                self.poll()
                if not self.armed:
                    break
                self.clock.sleep(0.1)
        return not self.armed

    def set_mode(self, mode):
        self.mav_conn.flightmode = mode
        if mode == "TARLAND":
            self._reset_fsm()
        return True

    def latest_gps(self, max_age=1.0):
        lat, lon = tt.to_ll(HOME, self.n, self.e)
        return {"lat": lat, "lon": lon, "alt": self.alt, "relative_alt": self.alt - GROUND,
                "vx": self.vn, "vy": self.ve, "vz": -self.vu}
    get_gps_position = latest_gps
    vn = ve = vu = 0.0

    def follow_target(self, lat, lon, alt, vx, vy, vz=0.0):
        n, e = tt.to_ne(HOME, lat, lon)
        self.last = (self.clock.now(), n, e, alt, vx, vy)
        return int(self.clock.now() * 1000)

    def get_new_transitions(self):
        out, self.trans = self.trans, []
        return out, []

    def tarland_diag(self, max_age=2.0):
        return dict(self.diag)

    # ---- the pretend firmware -------------------------------------------------
    def _reset_fsm(self):
        self.tstate, self.t_entry = "INITIALIZE", self.clock.now()
        self.valid_since = self.lost_since = self.xyok_since = None
        self.retries = 0
        self.ref_alt = self.goal = 0.0
        self.climb_done = False
        self.contact_t = None
        self.last = None            # stale FOLLOW_TARGET from an earlier run must not count

    def _set(self, new, ev):
        old, self.tstate = self.tstate, new
        self.t_entry = self.clock.now()
        self.trans.append((self.clock.now(), old, new, EVENT.get((old, new), "Contact confirmed")))
        if new == "HOLD":
            self.ref_alt, self.goal = self.alt, (self.params["TLND_HOLD_CLMB"] if old == "DESCENT" else 0.0)
        elif new == "ABORT":
            self.ref_alt, self.goal, self.climb_done = self.alt, self.params["TLND_ABRT_CLMB"], False
        elif new == "FOLLOW" and old == "RECOVERY":
            self.retries += 1
            self.goal = 0.0
        elif new == "LAND":
            self.set_mode("LAND")

    def poll(self):
        t = self.clock.now()
        dt, self.t_step = t - self.t_step, t
        if not self.armed or dt <= 0:
            return 0
        if self.mav_conn.flightmode == "LAND":
            self.alt = max(SIM_GROUND, self.alt - 0.5 * dt)
            self.vn = self.ve = self.vu = 0.0
            if self.alt <= SIM_GROUND:
                self.ground_t = self.ground_t or t
                if t - self.ground_t > 1.0:
                    self.armed = False
            return 1
        if self.mav_conn.flightmode == "TARLAND":
            self._tarland(t, dt)
        return 1

    def _tarland(self, t, dt):
        P = self.params
        # ---- target status (AP_Follow + TLND_TRK_TMO) ----
        have = self.last is not None
        age = t - self.last[0] if have else 99.0
        valid = have and age <= P["TLND_TRK_TMO"]
        if valid and self.valid_since is None:
            self.valid_since, self.lost_since = t, None
        if not valid and self.lost_since is None:
            self.lost_since, self.valid_since = t, None
        if have:
            _, tn, te, ta, tvn, tve = self.last
            tn, te = tn + tvn * age, te + tve * age
            dn, de, height = tn - self.n, te - self.e, self.alt - ta
        else:
            dn = de = 0.0
            height = float("inf")
        xy = math.hypot(dn, de)
        lim = P["TLND_FOLL_DIST"] + (P["TLND_XY_TOL"] if self.xyok_since is not None else 0.0)
        if valid and xy <= lim:
            self.xyok_since = self.xyok_since or t
        else:
            self.xyok_since = None
        ms = lambda x: 0 if x is None else (t - x) * 1000.0
        # ---- contact (stalled descent / ground) ----
        on_ground = self.alt <= SIM_GROUND
        if self.tstate == "TERMINAL" and on_ground:
            self.contact_t = self.contact_t or t
        elif self.tstate != "TERMINAL":
            self.contact_t = None
        contact_ms = ms(self.contact_t)
        # ---- supervisor (port of mode_tarland_fsm.h) ----
        s, lost = self.tstate, (not valid) and ms(self.lost_since) >= P["TLND_LOSS_TOL"] * 1000
        state_ms, stable = (t - self.t_entry) * 1000, P["TLND_TRK_OK"] * 1000
        tol = P["TLND_XY_TOL"]
        new = None
        if on_ground and self.tstate not in ("INITIALIZE", "TOUCHDOWN", "LAND") and \
                self.mav_conn.flightmode == "TARLAND" and s != "TERMINAL":
            new = "TOUCHDOWN"
        elif s == "INITIALIZE":
            new = "ABORT" if state_ms > P["TLND_INIT_TMO"] * 1000 else ("TARGET_ACQ" if valid else None)
        elif s == "TARGET_ACQ":
            new = "HOLD" if lost else ("FOLLOW" if ms(self.valid_since) >= stable else None)
        elif s == "FOLLOW":
            new = "HOLD" if lost else ("APPROACH" if xy <= P["TLND_INT_DIST"] else None)
        elif s == "APPROACH":
            if lost or xy > P["TLND_INT_DIST"] * P["TLND_APP_HYST"]:
                new = "HOLD"
            elif ms(self.xyok_since) >= stable and self.xyok_since is not None:
                new = "DESCENT"
        elif s == "DESCENT":
            if lost or xy > P["TLND_DESC_XYMX"] + tol:
                new = "HOLD"
            elif height <= P["TLND_DESC_OFS"] + P["TLND_TERM_BAND"] and xy <= P["TLND_FOLL_DIST"] + tol:
                new = "TERMINAL"
        elif s == "TERMINAL":
            if contact_ms >= 300:
                if contact_ms >= P["TLND_TD_CONF"] * 1000 and height <= 1.0:
                    new = "TOUCHDOWN"
            elif xy > P["TLND_ABRT_XY"] + tol or ms(self.lost_since) > P["TLND_TERM_LOST"] * 1000:
                new = "ABORT"
        elif s == "HOLD":
            if valid and ms(self.valid_since) >= stable:
                new = "FOLLOW"
            elif state_ms >= P["TLND_HOLD_TMO"] * 1000:
                new = "ABORT"
        elif s == "ABORT":
            new = "RECOVERY"
        elif s == "RECOVERY":
            if self.retries >= P["TLND_MAX_RETRY"] or state_ms >= P["TLND_RCV_TMO"] * 1000:
                new = "LAND"
            elif self.climb_done and valid and ms(self.valid_since) >= stable:
                new = "FOLLOW"
        if new:
            self._set(new, None)
            s = new
        # ---- actuation (crude) ----
        kp, vh, vz = P["FOLL_POS_P"], (0.0, 0.0), 0.0
        if s in ("FOLLOW", "APPROACH", "DESCENT", "TERMINAL") and have:
            off = {"FOLLOW": P["TLND_HOVER_ALT"], "APPROACH": P["TLND_INT_ALT"],
                   "DESCENT": P["TLND_DESC_OFS"], "TERMINAL": 0.0}[s]
            tvn, tve = (self.last[4], self.last[5])
            vh = (tvn + kp * dn, tve + kp * de)
            sp = math.hypot(*vh)
            if sp > 5.0:
                vh = (vh[0] * 5 / sp, vh[1] * 5 / sp)
            vz = max(-1.5, min(3.0, kp * (off - height)))
            if s == "TERMINAL":
                vz = -P["TLND_DESC_SPD"] / 100.0
                if contact_ms >= 300:
                    vh = (0.0, 0.0)
        elif s in ("HOLD", "RECOVERY"):
            if self.goal > 0 and self.alt - self.ref_alt < self.goal:
                vz = 1.0
            elif s == "RECOVERY":
                self.climb_done = True
        if self.alt <= SIM_GROUND and vz < 0:
            vz, vh = 0.0, ((0.0, 0.0) if s == "TERMINAL" else vh)
        if s == "TOUCHDOWN":
            self.armed = False
        if self.alt <= SIM_GROUND:
            vh = (0.0, 0.0)
        self.vn, self.ve, self.vu = vh[0], vh[1], vz
        self.n += self.vn * dt
        self.e += self.ve * dt
        self.alt = max(SIM_GROUND, self.alt + vz * dt)
        # ---- diagnostics ----
        self.diag = {"state": TARLAND_STATES.index(s), "state_name": s, "age": min(age, 99.0),
                     "dn": dn, "de": de, "dd": height if height != float("inf") else -1.0,
                     "cnt": contact_ms / 1000.0}
