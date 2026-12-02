#pragma once

/*
  TARLAND supervisory state machine (pure decision logic).

  This header has no ArduPilot dependencies on purpose: it only decides
  *which state to be in*. All actuation (velocity commands, offsets, mode
  changes, disarm) lives in mode_tarland.cpp. That split keeps the failsafe
  logic unit-testable on a host machine (see Tools/tests/tarland_fsm_test.cpp)
  and means every edge of the design diagram maps to exactly one `if` below.

  States / edges follow the TARLAND state diagram:

    INITIALIZE         -> TARGET_ACQUISITION  Valid target
    INITIALIZE         -> ABORT               Initialization failure
    TARGET_ACQUISITION -> FOLLOW              Target state validated
    TARGET_ACQUISITION -> HOLD                Temporary data problem
    FOLLOW             -> APPROACH            Approach envelope reached
    FOLLOW             -> HOLD                Tracking degradation
    APPROACH           -> DESCENT             Landing conditions authorized
    APPROACH           -> HOLD                Conditions unstable
    DESCENT            -> TERMINAL            Terminal envelope reached
    DESCENT            -> HOLD                Safety condition violated
    TERMINAL           -> TOUCHDOWN           Contact confirmed
    TERMINAL           -> ABORT               Unsafe touchdown conditions
    HOLD               -> FOLLOW              Tracking recovered
    HOLD               -> ABORT               Recovery timeout
    ABORT              -> RECOVERY            Abort action initiated
    RECOVERY           -> FOLLOW              Landing attempt permitted again
    RECOVERY           -> LAND                Emergency landing selected
    TOUCHDOWN, LAND    -> [end]

  Additions beyond the diagram (marked "ADDED" below):
    * Ground contact detected in any airborne state -> TOUCHDOWN
    * RECOVERY has an overall timeout and a retry budget, so the
      RECOVERY -> FOLLOW -> ... -> ABORT loop cannot repeat forever.
*/

#include <stdint.h>

namespace TarLandFSM {

enum class State : uint8_t {
    INITIALIZE = 0,
    TARGET_ACQUISITION = 1,
    FOLLOW = 2,
    APPROACH = 3,
    DESCENT = 4,
    TERMINAL = 5,
    TOUCHDOWN = 6,
    HOLD = 7,
    ABORT = 8,
    RECOVERY = 9,
    LAND = 10,
};

// The edge label from the diagram that caused a transition (for logging).
enum class Event : uint8_t {
    NONE = 0,
    VALID_TARGET,
    INIT_FAILURE,
    TARGET_VALIDATED,
    TEMP_DATA_PROBLEM,
    APPROACH_ENVELOPE,
    TRACKING_DEGRADATION,
    LANDING_AUTHORIZED,
    CONDITIONS_UNSTABLE,
    SAFETY_VIOLATED,
    TERMINAL_ENVELOPE,
    CONTACT_CONFIRMED,
    UNSAFE_TOUCHDOWN,
    TRACKING_RECOVERED,
    RECOVERY_TIMEOUT,
    ABORT_INITIATED,
    LANDING_PERMITTED,
    EMERGENCY_LANDING,
};

// Thresholds. Distances in metres, durations in milliseconds.
struct Config {
    float    approach_dist_m;      // FOLLOW -> APPROACH when XY error <= this        (TLND_INT_DIST)
    float    approach_hyst;        // APPROACH -> HOLD when XY error > dist * hyst     (TLND_APP_HYST)
    float    follow_dist_m;        // landing authorization XY error                   (TLND_FOLL_DIST)
    float    terminal_alt_m;       // DESCENT hover height above target                (TLND_DESC_OFS)
    float    terminal_band_m;      // TERMINAL when height <= terminal_alt + this band  (TLND_TERM_BAND)
                                   // The controller approaches terminal_alt asymptotically and
                                   // never reaches it, so the trigger must sit above the setpoint.
    float    xy_tol_m;             // tolerance added to the EXIT limits (descent_xy_max, abort_xy)
                                   // and to the TERMINAL entry gate, i.e. hysteresis      (TLND_XY_TOL)
    float    descent_xy_max_m;     // DESCENT -> HOLD when XY error > this             (TLND_DESC_XYMX)
    float    abort_xy_m;           // TERMINAL -> ABORT when XY error > this           (TLND_ABRT_XY)
    uint32_t init_timeout_ms;      // INITIALIZE -> ABORT                              (TLND_INIT_TMO)
    uint32_t stable_ms;            // how long a condition must hold to be believed    (TLND_TRK_OK)
    uint32_t hold_timeout_ms;      // HOLD -> ABORT                                    (TLND_HOLD_TMO)
    uint32_t terminal_lost_ms;     // TERMINAL -> ABORT if target lost this long       (TLND_TERM_LOST)
    uint32_t loss_tol_ms;          // target must be invalid this long before FOLLOW/APPROACH/
                                   // DESCENT/ACQ drop to HOLD (rides out 1-loop flicker) (TLND_LOSS_TOL)
    uint32_t contact_settle_ms;    // TERMINAL: contact must persist this long before the vehicle is
                                   // treated as "on the surface" (XY abort suppressed)  (fixed 300 ms)
    uint32_t contact_confirm_ms;   // TERMINAL -> TOUCHDOWN after this much continuous contact even if the
                                   // Copter land detector has not fired (backup)          (TLND_TD_CONF)
    float    force_touchdown_h_m;  // the backup only applies at/below this height above the target
    uint32_t recovery_timeout_ms;  // RECOVERY -> LAND                                 (TLND_RCV_TMO)
    int8_t   max_retries;          // RECOVERY -> FOLLOW attempts allowed              (TLND_MAX_RETRY)
};

// Snapshot of everything the supervisor needs, built fresh each loop.
struct Inputs {
    bool     init_ok;          // home set, follow enabled, estimator usable
    bool     target_valid;     // fresh, finite target estimate available right now
    uint32_t valid_ms;         // how long target_valid has been continuously true
    uint32_t lost_ms;          // how long target_valid has been continuously false
    float    xy_m;             // horizontal distance to target (actual, not offset)
    float    height_m;         // height above target, positive = above
    uint32_t xy_ok_ms;         // how long (target_valid && xy <= follow_dist) has held
    uint32_t state_ms;         // time spent in the current state
    uint32_t contact_ms;       // how long ground/target contact has continuously been detected (TERMINAL)
    bool     land_complete;    // Copter land detector says we are on a surface
    bool     recovery_climb_done; // RECOVERY safe-altitude climb finished
    int8_t   retries_used;     // RECOVERY -> FOLLOW re-attempts consumed so far
};

struct Result {
    State state;
    Event event;
};

inline Result next_state(State s, const Inputs &in, const Config &cfg)
{
    auto go = [](State to, Event ev) { return Result{to, ev}; };
    const Result stay{s, Event::NONE};

    // Target counts as lost only after it has been invalid for loss_tol_ms,
    // so a single-loop glitch cannot throw the vehicle into HOLD.
    const bool target_lost = !in.target_valid && in.lost_ms >= cfg.loss_tol_ms;

    // ADDED: ground contact anywhere in flight is end of mission. Without this,
    // a vehicle that touches down early (e.g. in HOLD/DESCENT) would stay
    // armed with its motors spinning.
    if (in.land_complete &&
        s != State::INITIALIZE && s != State::TOUCHDOWN && s != State::LAND) {
        return go(State::TOUCHDOWN, Event::CONTACT_CONFIRMED);
    }

    switch (s) {

    case State::INITIALIZE:
        if (!in.init_ok || in.state_ms > cfg.init_timeout_ms) {
            return go(State::ABORT, Event::INIT_FAILURE);
        }
        if (in.target_valid) {
            return go(State::TARGET_ACQUISITION, Event::VALID_TARGET);
        }
        return stay;

    case State::TARGET_ACQUISITION:
        if (target_lost) {
            return go(State::HOLD, Event::TEMP_DATA_PROBLEM);
        }
        if (in.valid_ms >= cfg.stable_ms) {
            return go(State::FOLLOW, Event::TARGET_VALIDATED);
        }
        return stay;

    case State::FOLLOW:
        if (target_lost) {
            return go(State::HOLD, Event::TRACKING_DEGRADATION);
        }
        if (in.xy_m <= cfg.approach_dist_m) {
            return go(State::APPROACH, Event::APPROACH_ENVELOPE);
        }
        return stay;

    case State::APPROACH:
        // Hysteresis (approach_hyst > 1) stops a target hovering right at the
        // boundary from bouncing APPROACH <-> HOLD <-> FOLLOW.
        if (target_lost || in.xy_m > cfg.approach_dist_m * cfg.approach_hyst) {
            return go(State::HOLD, Event::CONDITIONS_UNSTABLE);
        }
        if (in.xy_ok_ms >= cfg.stable_ms) {
            return go(State::DESCENT, Event::LANDING_AUTHORIZED);
        }
        return stay;

    case State::DESCENT:
        if (target_lost || in.xy_m > cfg.descent_xy_max_m + cfg.xy_tol_m) {
            return go(State::HOLD, Event::SAFETY_VIOLATED);
        }
        if (in.height_m <= cfg.terminal_alt_m + cfg.terminal_band_m && in.xy_m <= cfg.follow_dist_m + cfg.xy_tol_m) {
            return go(State::TERMINAL, Event::TERMINAL_ENVELOPE);
        }
        return stay;

    case State::TERMINAL:
        // TERMINAL is committed: the only ways out are contact or abort.
        // (Contact is already handled by the global check above.)
        {
            // Once the vehicle is sitting on the surface the horizontal error and target
            // age no longer describe an unsafe touchdown (the target simply drives away
            // from a vehicle that cannot follow), so the abort checks are suspended.
            const bool on_surface = in.contact_ms >= cfg.contact_settle_ms;
            if (on_surface) {
                // Backup for the Copter land detector: contact held long enough, close to the target
                if (in.contact_ms >= cfg.contact_confirm_ms && in.height_m <= cfg.force_touchdown_h_m) {
                    return go(State::TOUCHDOWN, Event::CONTACT_CONFIRMED);
                }
                return stay;
            }
            if (in.xy_m > cfg.abort_xy_m + cfg.xy_tol_m || in.lost_ms > cfg.terminal_lost_ms) {
                return go(State::ABORT, Event::UNSAFE_TOUCHDOWN);
            }
        }
        return stay;

    case State::HOLD:
        if (in.target_valid && in.valid_ms >= cfg.stable_ms) {
            return go(State::FOLLOW, Event::TRACKING_RECOVERED);
        }
        if (in.state_ms >= cfg.hold_timeout_ms) {
            return go(State::ABORT, Event::RECOVERY_TIMEOUT);
        }
        return stay;

    case State::ABORT:
        // One-shot state: latch reason + reference altitude (done by the
        // caller on entry) and hand over to RECOVERY on the next tick.
        return go(State::RECOVERY, Event::ABORT_INITIATED);

    case State::RECOVERY: {
        // ADDED: bounded retries and overall timeout.
        const bool retry_left = in.retries_used < cfg.max_retries;
        if (!retry_left || in.state_ms >= cfg.recovery_timeout_ms) {
            return go(State::LAND, Event::EMERGENCY_LANDING);
        }
        if (in.recovery_climb_done && in.target_valid && in.valid_ms >= cfg.stable_ms) {
            return go(State::FOLLOW, Event::LANDING_PERMITTED);
        }
        return stay;
    }

    case State::TOUCHDOWN:
    case State::LAND:
        return stay;   // terminal states
    }

    return stay;
}

inline const char *state_name(State s)
{
    switch (s) {
    case State::INITIALIZE:         return "INITIALIZE";
    case State::TARGET_ACQUISITION: return "TARGET_ACQ";
    case State::FOLLOW:             return "FOLLOW";
    case State::APPROACH:           return "APPROACH";
    case State::DESCENT:            return "DESCENT";
    case State::TERMINAL:           return "TERMINAL";
    case State::TOUCHDOWN:          return "TOUCHDOWN";
    case State::HOLD:               return "HOLD";
    case State::ABORT:              return "ABORT";
    case State::RECOVERY:           return "RECOVERY";
    case State::LAND:               return "LAND";
    }
    return "?";
}

inline const char *event_name(Event e)
{
    switch (e) {
    case Event::NONE:                 return "-";
    case Event::VALID_TARGET:         return "Valid target";
    case Event::INIT_FAILURE:         return "Initialization failure";
    case Event::TARGET_VALIDATED:     return "Target state validated";
    case Event::TEMP_DATA_PROBLEM:    return "Temporary data problem";
    case Event::APPROACH_ENVELOPE:    return "Approach envelope reached";
    case Event::TRACKING_DEGRADATION: return "Tracking degradation";
    case Event::LANDING_AUTHORIZED:   return "Landing conditions authorized";
    case Event::CONDITIONS_UNSTABLE:  return "Conditions unstable";
    case Event::SAFETY_VIOLATED:      return "Safety condition violated";
    case Event::TERMINAL_ENVELOPE:    return "Terminal envelope reached";
    case Event::CONTACT_CONFIRMED:    return "Contact confirmed";
    case Event::UNSAFE_TOUCHDOWN:     return "Unsafe touchdown conditions";
    case Event::TRACKING_RECOVERED:   return "Tracking recovered";
    case Event::RECOVERY_TIMEOUT:     return "Recovery timeout";
    case Event::ABORT_INITIATED:      return "Abort action initiated";
    case Event::LANDING_PERMITTED:    return "Landing attempt permitted again";
    case Event::EMERGENCY_LANDING:    return "Emergency landing selected";
    }
    return "?";
}

} // namespace TarLandFSM
