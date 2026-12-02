"""
tarland_tools.py - small shared harness for TARLAND tests (SITL, HITL and flight).

    drone  = DroneMavlink(...)                      # the copter (drone_mavlink.py)
    target = VirtualTarget() | RoverTarget(rover)   # where the "truth" comes from
    run    = Run(drone, target, "name", out_dir)
    run.setup(params={...})                         # params, arm, takeoff, stage target
    result = run.fly(policy, expect=[...])          # enter TARLAND and run until done
    run.finish()                                    # land, restore params, CSV + plots

A *policy* is a function called every tick with a Ctx; it may mute the target link, move
the reported target, or change the target's velocity - that is how failures are injected.
"""

import csv
import math
import os
import time
from datetime import datetime

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

try:
    from drone_mavlink import TARLAND_STATES
except ImportError:      # pymavlink not installed: fine for the --fake self-test
    TARLAND_STATES = ["INITIALIZE", "TARGET_ACQ", "FOLLOW", "APPROACH", "DESCENT", "TERMINAL",
                      "TOUCHDOWN", "HOLD", "ABORT", "RECOVERY", "LAND"]

DT = 0.2                      # target message period (5 Hz, same as flight)
M_PER_DEG = 111111.0

# time source: replaced by a virtual clock in tarland_selftest.py
_clock = {"now": time.monotonic, "sleep": time.sleep}


def now():
    return _clock["now"]()


def sleep(s):
    _clock["sleep"](max(0.0, s))


# ---------------------------------------------------------------------------
# The state diagram (mermaid) as data
# ---------------------------------------------------------------------------

EDGE_LABEL = {
    ("INITIALIZE", "TARGET_ACQ"): "Valid target",
    ("INITIALIZE", "ABORT"): "Initialization failure",
    ("TARGET_ACQ", "FOLLOW"): "Target state validated",
    ("TARGET_ACQ", "HOLD"): "Temporary data problem",
    ("FOLLOW", "APPROACH"): "Approach envelope reached",
    ("FOLLOW", "HOLD"): "Tracking degradation",
    ("APPROACH", "DESCENT"): "Landing conditions authorized",
    ("APPROACH", "HOLD"): "Conditions unstable",
    ("DESCENT", "TERMINAL"): "Terminal envelope reached",
    ("DESCENT", "HOLD"): "Safety condition violated",
    ("TERMINAL", "TOUCHDOWN"): "Contact confirmed",
    ("TERMINAL", "ABORT"): "Unsafe touchdown conditions",
    ("HOLD", "FOLLOW"): "Tracking recovered",
    ("HOLD", "ABORT"): "Recovery timeout",
    ("ABORT", "RECOVERY"): "Abort action initiated",
    ("RECOVERY", "FOLLOW"): "Landing attempt permitted again",
    ("RECOVERY", "LAND"): "Emergency landing selected",
}
DIAGRAM_EDGES = list(EDGE_LABEL)
# firmware extra: ground contact detected in any airborne state
LEGAL_EDGES = set(DIAGRAM_EDGES) | {(s, "TOUCHDOWN") for s in
                                    ("TARGET_ACQ", "FOLLOW", "APPROACH", "DESCENT", "HOLD", "ABORT", "RECOVERY")}

PARAM_NAMES = ["FOLL_ENABLE", "FOLL_SYSID", "FOLL_POS_P"] + [
    "TLND_" + n for n in ("DESC_OFS FOLL_DIST HOVER_ALT INT_ALT INT_DIST DESC_SPD TRK_TMO TRK_OK HOLD_TMO "
                          "HOLD_CLMB DESC_XYMX ABRT_XY TERM_LOST ABRT_CLMB ABRT_SPD RCV_TMO MAX_RETRY "
                          "INIT_TMO APP_HYST TERM_BAND LOSS_TOL XY_TOL TD_HGT TD_CONF").split()]

DIAG_KEYS = ["state", "age", "dn", "de", "dd", "on", "oe", "od", "tvx", "tvy", "tvz",
             "cvx", "cvy", "cvz", "pvx", "pvy", "pvz", "flg", "cnt"]


def to_ll(ref, n, e):
    """Metres north/east of ref=(lat, lon) -> (lat, lon)."""
    return ref[0] + n / M_PER_DEG, ref[1] + e / (M_PER_DEG * math.cos(math.radians(ref[0])))


def to_ne(ref, lat, lon):
    return (lat - ref[0]) * M_PER_DEG, (lon - ref[1]) * M_PER_DEG * math.cos(math.radians(ref[0]))


# ---------------------------------------------------------------------------
# Target truth sources. state() -> {n, e, alt (AMSL), vn, ve, vd} in the ref frame
# ---------------------------------------------------------------------------

class VirtualTarget:
    """A point that moves in a straight line (SITL / HITL without a second vehicle)."""
    kind = "virtual"

    def __init__(self, vn=0.6, ve=0.2):
        self.vn, self.ve = vn, ve

    def prepare(self, ref, ground_alt, drone_ne, ahead):
        self.n, self.e, self.alt = drone_ne[0] + ahead, drone_ne[1], ground_alt
        self.t = now()

    def state(self):
        t = now()
        dt, self.t = t - self.t, t
        self.n += self.vn * dt
        self.e += self.ve * dt
        return {"n": self.n, "e": self.e, "alt": self.alt, "vn": self.vn, "ve": self.ve, "vd": 0.0}

    def set_velocity(self, vn, ve):
        self.vn, self.ve = vn, ve

    def stop(self):
        self.vn = self.ve = 0.0

    def close(self):
        pass


class RoverTarget:
    """A real (simulated) rover: driven by velocity commands, its own GPS is the truth."""
    kind = "rover"

    def __init__(self, rover, vn=0.6, ve=0.2):
        self.rover, self.vn, self.ve = rover, vn, ve
        self.started = False

    def _read(self):
        self.rover.poll()
        g = self.rover.latest_gps(1.5) or self.rover.get_gps_position()
        if g is None:
            raise RuntimeError("no GPS from the rover")
        return g

    def prepare(self, ref, ground_alt, drone_ne, ahead, timeout=180.0):
        """Drive the rover to `ahead` metres north of the drone, then start the test velocity."""
        self.ref = ref
        if not self.started:
            self.rover.start()
            self.started = True
        goal = (drone_ne[0] + ahead, drone_ne[1])
        end = now() + timeout
        while now() < end:
            g = self._read()
            n, e = to_ne(ref, g["lat"], g["lon"])
            dn, de = goal[0] - n, goal[1] - e
            dist = math.hypot(dn, de)
            if dist < 1.5:
                self.rover.drive(self.vn, self.ve)
                return
            k = min(3.0, 0.5 * dist) / dist
            self.rover.drive(dn * k, de * k)
            sleep(0.3)
        raise RuntimeError("rover could not reach its start position")

    def state(self):
        g = self._read()
        n, e = to_ne(self.ref, g["lat"], g["lon"])
        return {"n": n, "e": e, "alt": g["alt"], "vn": g["vx"], "ve": g["vy"], "vd": g["vz"]}

    def set_velocity(self, vn, ve):
        self.vn, self.ve = vn, ve
        self.rover.drive(vn, ve)

    def stop(self):
        self.rover.stop()

    def close(self):
        self.rover.stop()


class Link:
    """The FOLLOW_TARGET link. Failures are injected here, the truth is never touched."""

    def __init__(self, drone):
        self.drone, self.muted, self._until = drone, False, 0.0
        self.shift_n = self.shift_e = 0.0

    @property
    def active(self):
        return not self.muted and now() >= self._until

    def send(self, ref, st):
        if not self.active:
            return None
        lat, lon = to_ll(ref, st["n"] + self.shift_n, st["e"] + self.shift_e)
        return self.drone.follow_target(lat, lon, st["alt"], st["vn"], st["ve"], st["vd"])


class Ctx:
    """What a policy sees and can change."""

    def __init__(self, link, target):
        self.link, self.target = link, target
        self.state, self.t0, self.state_t0 = "INITIALIZE", now(), now()
        self.xy = self.height = None
        self.diag = {}
        self._flags = set()

    t = property(lambda s: now() - s.t0)
    t_state = property(lambda s: now() - s.state_t0)

    def once(self, key):
        """True only the first time for this key (fire an injection once)."""
        if key in self._flags:
            return False
        self._flags.add(key)
        return True

    def mute(self, seconds=None):
        """Stop sending the target for `seconds` (None = until unmute())."""
        if seconds is None:
            self.link.muted = True
        else:
            self.link._until = now() + seconds

    def unmute(self):
        self.link.muted = False
        self.link._until = 0.0

    def shift(self, north, east):
        """Make the reported target jump by (north, east) metres; the truth does not move."""
        self.link.shift_n += north
        self.link.shift_e += east

    def set_target_velocity(self, vn, ve):
        self.target.set_velocity(vn, ve)


# ---------------------------------------------------------------------------
# CSV log + plots
# ---------------------------------------------------------------------------

COLS = (["t", "event", "mode", "state", "tgt_n", "tgt_e", "tgt_alt", "drn_n", "drn_e", "drn_alt",
         "drn_vn", "drn_ve", "drn_vd", "xy_err", "height", "sent"]
        + ["tl_" + k for k in DIAG_KEYS] + ["details"])


class Log:
    def __init__(self, path):
        self.f = open(path, "w", newline="", buffering=1)
        self.w = csv.DictWriter(self.f, fieldnames=COLS, restval="", extrasaction="ignore")
        self.w.writeheader()
        self.t0 = now()

    def row(self, event, **kw):
        kw["event"] = event
        kw.setdefault("t", round(now() - self.t0, 3))
        self.w.writerow(kw)

    def close(self):
        self.f.close()


def save_plots(prefix, rows, transitions, params, muted_spans, title):
    if len(rows) < 2:
        return []
    t = [r["t"] for r in rows]
    col = lambda k: [r.get(k, float("nan")) for r in rows]

    fig, ax = plt.subplots(4, 1, figsize=(12, 11), sharex=True)
    ax[0].plot(t, col("height"), label="height above target")
    for name, style in (("TLND_DESC_OFS", "--"), ("TLND_TERM_BAND", ":")):
        v = params.get(name)
        if v is not None and name == "TLND_DESC_OFS":
            ax[0].axhline(v, color="r", ls=style, label=f"DESC_OFS {v:g}")
            band = params.get("TLND_TERM_BAND") or 0
            if band:
                ax[0].axhline(v + band, color="g", ls=":", label=f"TERMINAL trigger {v + band:g}")
    ax[0].set_ylabel("m")
    ax[0].set_title("Height above target")
    ax[1].plot(t, col("xy_err"), color="purple", label="horizontal error")
    for name, c in (("TLND_FOLL_DIST", "r"), ("TLND_DESC_XYMX", "orange"), ("TLND_ABRT_XY", "brown")):
        v = params.get(name)
        if v is not None:
            ax[1].axhline(v, color=c, ls="--", lw=0.8, label=f"{name[5:]} {v:g}")
    top = max([v for v in col("xy_err") if v == v] or [3.0])
    ax[1].set_ylim(0, max(3.0, min(25.0, top * 1.05)))
    ax[1].set_ylabel("m")
    ax[1].set_title("Horizontal error")
    ax[2].step(t, col("tl_state"), where="post")
    ax[2].set_yticks(range(len(TARLAND_STATES)))
    ax[2].set_yticklabels(TARLAND_STATES, fontsize=7)
    ax[2].set_title("TARLAND state")
    ax[3].plot(t, col("tl_age"), color="#d35400", label="target age seen by firmware")
    v = params.get("TLND_TRK_TMO")
    if v is not None:
        ax[3].axhline(v, color="r", ls="--", label=f"TRK_TMO {v:g}")
    ax[3].set_ylabel("s")
    ax[3].set_xlabel("time in TARLAND (s)")
    ax[3].set_title("Target age")
    for a in ax:
        a.grid(alpha=0.3)
        for t_tr, label in transitions:
            a.axvline(t_tr, color="k", lw=0.5, alpha=0.4)
        for a0, a1 in muted_spans:
            a.axvspan(a0, a1, color="grey", alpha=0.25)
        if a.get_legend_handles_labels()[0]:
            a.legend(loc="upper right", fontsize=7)
    for t_tr, label in transitions:
        ax[2].text(t_tr, 10.4, label, rotation=90, fontsize=6, va="bottom")
    fig.suptitle(title + "   (grey = target link muted, black = state change)")
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(prefix + "_timeline.png", dpi=130)
    plt.close(fig)

    plt.figure(figsize=(8, 8))
    plt.plot(col("drn_e"), col("drn_n"), "b", label="drone")
    plt.plot(col("tgt_e"), col("tgt_n"), "r", label="target (truth)")
    plt.scatter([col("drn_e")[-1]], [col("drn_n")[-1]], c="b", marker="x")
    plt.scatter([col("tgt_e")[-1]], [col("tgt_n")[-1]], c="r", marker="x")
    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    plt.xlabel("East (m)")
    plt.ylabel("North (m)")
    plt.title(title)
    plt.savefig(prefix + "_trajectory.png", dpi=130, bbox_inches="tight")
    plt.close()
    return [prefix + "_timeline.png", prefix + "_trajectory.png"]


# ---------------------------------------------------------------------------
# One test run
# ---------------------------------------------------------------------------

class Run:
    def __init__(self, drone, target, name, out_dir, ahead=15.0, takeoff_alt=10.0, plots=True,
                 verbose=False, stop_target_on_contact=True, sender_sysid=42):
        self.drone, self.target, self.name = drone, target, name
        self.ahead, self.takeoff_alt, self.plots = ahead, takeoff_alt, plots
        self.verbose, self.stop_on_contact = verbose, stop_target_on_contact
        self.link = Link(drone)
        os.makedirs(out_dir, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.prefix = os.path.join(out_dir, f"{stamp}_{name}")
        self.log = Log(self.prefix + ".csv")
        self.saved, self.params, self.rows = {}, {}, []
        self.transitions, self.muted_spans, self.contact_err = [], [], None
        drone.target_src_system = sender_sysid or None

    # ---- setup ----------------------------------------------------------
    def setup(self, params=None):
        d = self.drone
        for name, value in (params or {}).items():
            self.saved[name] = d.get_param(name)
            ok = d.set_param(name, value)
            self.log.row("PARAM_SET", details=f"{name}: {self.saved[name]} -> {value} ({'ok' if ok else 'FAILED'})")
            if not ok:
                raise RuntimeError(f"could not set {name} (does it exist in this firmware?)")
        self.params = d.snapshot_params(PARAM_NAMES)
        for k, v in self.params.items():
            self.log.row("PARAM", details=f"{k}={v}")
        missing = [k for k in ("TLND_TERM_BAND", "TLND_LOSS_TOL", "TLND_XY_TOL", "TLND_TD_HGT")
                   if self.params.get(k) is None]
        if missing:
            raise RuntimeError(f"old firmware: {', '.join(missing)} not found - rebuild and flash first")
        if self.params.get("FOLL_ENABLE") != 1:
            raise RuntimeError("FOLL_ENABLE must be 1 (reboot after setting it)")
        sid = self.params.get("FOLL_SYSID")
        if d.target_src_system and sid not in (0.0, float(d.target_src_system)):
            raise RuntimeError(f"FOLL_SYSID={sid:g} but the target is sent as sysid {d.target_src_system}")

        g = d.arm_and_takeoff(self.takeoff_alt)
        self.ref = (g["lat"], g["lon"])
        self.ground_alt = g["alt"] - g["relative_alt"]
        if self.target is not None:
            self.target.prepare(self.ref, self.ground_alt, (0.0, 0.0), self.ahead)
        d.clear_tarland()

    # ---- the test -------------------------------------------------------
    def fly(self, policy=None, expect=(), forbid=(), until=None, timeout=240.0, settle=3.0):
        """
        Enter TARLAND and run. Ends when the vehicle disarms, `until(ctx)` is true, all `expect`ed
        edges were seen for `settle` seconds, or `timeout`. `forbid` = states that must never be entered.
        """
        d = self.drone
        d.set_mode("TARLAND")
        ctx = Ctx(self.link, self.target)
        text_edges, polled_edges = [], []
        expect, last_expected = list(expect), None
        next_tick, prev, last_print, span = now(), None, -9.0, None
        gps, ended_by = None, "timeout"

        while True:
            t_now = now()
            ctx_t = t_now - ctx.t0
            truth = self.target.state() if self.target else None

            if policy:
                policy(ctx)
            ts = self.link.send(self.ref, truth) if truth else None
            sent = int(ts is not None)
            if not self.link.active and span is None:
                span = ctx_t
            elif self.link.active and span is not None:
                self.muted_spans.append((span, ctx_t))
                span = None

            d.poll()
            diag = d.tarland_diag()
            trans, other = d.get_new_transitions()
            for text in other:
                print(f"  [FC] {text}")
                self.log.row("STATUSTEXT", t=round(ctx_t, 3), details=text)
            for _rx, a, b, ev in trans:
                text_edges.append((a, b))
                self.transitions.append((ctx_t, f"{a}>{b}"))
                self.log.row("TRANSITION", t=round(ctx_t, 3), state=b, details=f"{a} -> {b} ({ev})")
                print(f"  [t={ctx_t:6.1f}s] {a} -> {b}   ({ev})")
                if (a, b) in expect:
                    last_expected = t_now
            name = diag.get("state_name")
            if name and name != ctx.state:
                if (ctx.state, name) in LEGAL_EDGES:
                    polled_edges.append((ctx.state, name))
                ctx.state, ctx.state_t0 = name, t_now
            ctx.diag = diag

            g = d.latest_gps(1.5) or d.get_gps_position()
            gps = g or gps
            if gps is None:
                next_tick += DT
                sleep(next_tick - now())
                continue
            dn, de = to_ne(self.ref, gps["lat"], gps["lon"])
            if truth:
                xy = math.hypot(truth["n"] - dn, truth["e"] - de)
                height = gps["alt"] - truth["alt"]
            else:                       # observe-only (real target): use the firmware's own numbers
                xy, height = math.hypot(diag.get("dn", 0.0), diag.get("de", 0.0)), diag.get("dd", float("nan"))
            ctx.xy, ctx.height = xy, height

            row = dict(t=round(ctx_t, 3), mode=getattr(d.mav_conn, "flightmode", ""), state=ctx.state,
                       drn_n=dn, drn_e=de, drn_alt=gps["alt"], drn_vn=gps["vx"], drn_ve=gps["vy"],
                       drn_vd=gps["vz"], xy_err=xy, height=height, sent=sent,
                       **{"tl_" + k: diag.get(k, "") for k in DIAG_KEYS})
            if truth:
                row.update(tgt_n=truth["n"], tgt_e=truth["e"], tgt_alt=truth["alt"])
            self.log.row("TICK", **row)
            self.rows.append({**row, "tl_state": diag.get("state", float("nan")),
                              "tl_age": diag.get("age", float("nan"))})

            if diag.get("cnt", 0) > 0 and self.contact_err is None:
                self.contact_err = xy
                print(f"  [CONTACT] vehicle on the surface, horizontal error {xy:.2f} m")
                self.log.row("CONTACT", t=round(ctx_t, 3), xy_err=xy, height=height, details=f"error at contact {xy:.3f} m")
                if self.stop_on_contact and self.target:
                    self.target.stop()
            if self.verbose or ctx_t - last_print >= 1.0:
                last_print = ctx_t
                print(f"  t={ctx_t:6.1f} {ctx.state:<10} xy={xy:6.2f} h={height:6.2f} "
                      f"age={diag.get('age', float('nan')):5.2f} {'SENT' if sent else '----'}")

            seen = set(text_edges) | set(polled_edges)
            if d.is_armed() is False and ctx_t > 3.0:
                ended_by = "disarmed"
                break
            if until and until(ctx):
                ended_by = "until"
                break
            if expect and set(expect) <= seen and last_expected and t_now - last_expected >= settle:
                ended_by = "all expected edges seen"
                break
            if ctx_t > timeout:
                break
            next_tick += DT
            sleep(next_tick - now())

        text_set = set(text_edges)
        found = text_set | set(polled_edges)
        problems = []
        miss = [e for e in expect if e not in found]
        if miss:
            problems.append("missing: " + ", ".join(f"{a}->{b}" for a, b in miss))
        ill = [e for e in text_set if e not in LEGAL_EDGES]
        if ill:
            problems.append("ILLEGAL edge: " + ", ".join(f"{a}->{b}" for a, b in ill))
        bad = [e for e in found if e[1] in forbid]
        if bad:
            problems.append("forbidden state entered: " + ", ".join(f"{a}->{b}" for a, b in bad))
        res = dict(name=self.name, passed=not problems, problems=problems, ended_by=ended_by,
                   edges=sorted(f"{a}->{b}" for a, b in found), contact_err=self.contact_err,
                   final_err=self.rows[-1]["xy_err"] if self.rows else None, csv=self.prefix + ".csv")
        self.log.row("RESULT", t=round(now() - ctx.t0, 3), details=f"{'PASS' if res['passed'] else 'FAIL'} {problems} ended by {ended_by}")
        return res

    # ---- cleanup --------------------------------------------------------
    def finish(self):
        """Always safe to call: stop the target, land, restore parameters, write CSV + plots."""
        try:
            if self.target:
                self.target.stop()
            self.drone.land_and_disarm()
        finally:
            for name, old in self.saved.items():
                if old is not None and not self.drone.set_param(name, old):
                    print(f"  WARNING: could not restore {name}={old}")
            self.log.close()
            if self.plots:
                try:
                    save_plots(self.prefix, self.rows, self.transitions, self.params, self.muted_spans, self.name)
                except Exception as exc:
                    print(f"  plotting failed: {exc!r}")
