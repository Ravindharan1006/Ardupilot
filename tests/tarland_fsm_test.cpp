// Host-side test for the TARLAND supervisory state machine.
//
//   g++ -std=c++17 -Wall -Wextra -I ArduCopter Tools/tests/tarland_fsm_test.cpp -o /tmp/tarland_fsm_test && /tmp/tarland_fsm_test
//
// 1. Every edge of the design diagram is exercised explicitly.
// 2. A random fuzz walk asserts that NO transition outside the diagram's edge
//    set (plus the two documented additions) can ever occur.
// 3. Terminal states are absorbing; ABORT always hands to RECOVERY; the
//    RECOVERY retry budget guarantees an exit to LAND.

#include "mode_tarland_fsm.h"
#include <cstdio>
#include <cstdlib>
#include <set>
#include <utility>

using namespace TarLandFSM;

static int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

static Config cfg()
{
    Config c{};
    c.approach_dist_m = 5.0f;  c.approach_hyst = 1.5f;
    c.follow_dist_m = 1.0f;    c.terminal_alt_m = 1.5f;  c.terminal_band_m = 0.5f;
    c.descent_xy_max_m = 2.0f; c.abort_xy_m = 2.0f;
    c.init_timeout_ms = 3000;  c.stable_ms = 1000;
    c.hold_timeout_ms = 5000;  c.terminal_lost_ms = 1000;
    c.recovery_timeout_ms = 15000; c.max_retries = 2;
    c.loss_tol_ms = 500;  c.xy_tol_m = 0.5f;
    c.contact_settle_ms = 300; c.contact_confirm_ms = 2500; c.force_touchdown_h_m = 1.0f;
    return c;
}

// A healthy, mid-flight input set; tests tweak what they need.
static Inputs good()
{
    Inputs i{};
    i.init_ok = true;  i.target_valid = true;
    i.valid_ms = 5000; i.lost_ms = 0;
    i.xy_m = 20.0f;    i.height_m = 15.0f;
    i.xy_ok_ms = 0;    i.state_ms = 100;
    i.land_complete = false; i.recovery_climb_done = false; i.retries_used = 0;
    return i;
}

// target invalid for long enough to exceed the loss tolerance
static Inputs lost(Inputs i, uint32_t ms = 600) { i.target_valid = false; i.valid_ms = 0; i.lost_ms = ms; return i; }

static void expect(State from, const Inputs &in, State to, Event ev, const char *label)
{
    const Result r = next_state(from, in, cfg());
    CHECK(r.state == to && r.event == ev, "%s: %s -> got %s (%s), want %s (%s)", label,
          state_name(from), state_name(r.state), event_name(r.event), state_name(to), event_name(ev));
}

static void expect_stay(State from, const Inputs &in, const char *label)
{
    const Result r = next_state(from, in, cfg());
    CHECK(r.state == from && r.event == Event::NONE, "%s: %s should stay, got %s", label, state_name(from), state_name(r.state));
}

static void test_diagram_edges()
{
    Inputs i;

    // INITIALIZE
    i = good(); expect(State::INITIALIZE, i, State::TARGET_ACQUISITION, Event::VALID_TARGET, "init valid");
    i = good(); i.target_valid = false; i.state_ms = 500; expect_stay(State::INITIALIZE, i, "init waiting");
    i = good(); i.init_ok = false; expect(State::INITIALIZE, i, State::ABORT, Event::INIT_FAILURE, "init not ok");
    i = good(); i.target_valid = false; i.state_ms = 3001; expect(State::INITIALIZE, i, State::ABORT, Event::INIT_FAILURE, "init timeout");

    // TARGET_ACQUISITION
    i = good(); i.valid_ms = 1000; expect(State::TARGET_ACQUISITION, i, State::FOLLOW, Event::TARGET_VALIDATED, "acq validated");
    i = good(); i.valid_ms = 400;  expect_stay(State::TARGET_ACQUISITION, i, "acq still validating");
    i = lost(good()); expect(State::TARGET_ACQUISITION, i, State::HOLD, Event::TEMP_DATA_PROBLEM, "acq data problem");

    // FOLLOW
    i = good(); i.xy_m = 4.9f; expect(State::FOLLOW, i, State::APPROACH, Event::APPROACH_ENVELOPE, "follow->approach");
    i = good(); i.xy_m = 30.0f; expect_stay(State::FOLLOW, i, "follow far");
    i = lost(good()); expect(State::FOLLOW, i, State::HOLD, Event::TRACKING_DEGRADATION, "follow degraded");
    i = lost(good(), 200); expect_stay(State::FOLLOW, i, "follow rides out short glitch");

    // APPROACH
    i = good(); i.xy_m = 0.8f; i.xy_ok_ms = 1000; expect(State::APPROACH, i, State::DESCENT, Event::LANDING_AUTHORIZED, "approach authorized");
    i = good(); i.xy_m = 0.8f; i.xy_ok_ms = 300;  expect_stay(State::APPROACH, i, "approach not yet stable");
    i = good(); i.xy_m = 4.0f; expect_stay(State::APPROACH, i, "approach inside hysteresis");
    i = good(); i.xy_m = 7.6f; expect(State::APPROACH, i, State::HOLD, Event::CONDITIONS_UNSTABLE, "approach drifted");
    i = lost(good()); i.xy_m = 3.0f; expect(State::APPROACH, i, State::HOLD, Event::CONDITIONS_UNSTABLE, "approach lost target");
    i = lost(good(), 200); i.xy_m = 3.0f; expect_stay(State::APPROACH, i, "approach rides out short glitch");

    // DESCENT
    i = good(); i.xy_m = 0.5f; i.height_m = 1.4f; expect(State::DESCENT, i, State::TERMINAL, Event::TERMINAL_ENVELOPE, "descent->terminal");
    i = good(); i.xy_m = 0.5f; i.height_m = 6.0f; expect_stay(State::DESCENT, i, "descent still high");
    i = good(); i.xy_m = 2.4f; i.height_m = 3.0f; expect(State::DESCENT, i, State::DESCENT, Event::NONE, "descent xy inside tolerance");
    i = good(); i.xy_m = 2.6f; i.height_m = 3.0f; expect(State::DESCENT, i, State::HOLD, Event::SAFETY_VIOLATED, "descent xy blown");
    i = good(); i.xy_m = 1.4f; i.height_m = 1.9f; expect(State::DESCENT, i, State::TERMINAL, Event::TERMINAL_ENVELOPE, "terminal entry inside tolerance");
    i = good(); i.xy_m = 1.6f; i.height_m = 1.9f; expect(State::DESCENT, i, State::DESCENT, Event::NONE, "terminal entry outside tolerance");
    i = lost(good()); i.xy_m = 0.5f; i.height_m = 3.0f; expect(State::DESCENT, i, State::HOLD, Event::SAFETY_VIOLATED, "descent lost target");
    i = lost(good(), 200); i.xy_m = 0.5f; i.height_m = 3.0f; expect_stay(State::DESCENT, i, "descent rides out short glitch");
    // REGRESSION (HITL 2026-11-30): controller creeps toward the 1.5 m setpoint and stalls at ~1.65 m
    i = good(); i.xy_m = 0.15f; i.height_m = 1.65f; expect(State::DESCENT, i, State::TERMINAL, Event::TERMINAL_ENVELOPE, "stall height enters terminal");
    i = good(); i.xy_m = 0.15f; i.height_m = 2.01f; expect_stay(State::DESCENT, i, "above band stays in descent");

    // TERMINAL
    i = good(); i.xy_m = 0.4f; i.height_m = 0.5f; i.land_complete = true; expect(State::TERMINAL, i, State::TOUCHDOWN, Event::CONTACT_CONFIRMED, "terminal contact");
    i = good(); i.xy_m = 0.4f; i.height_m = 0.5f; expect_stay(State::TERMINAL, i, "terminal ok");
    i = good(); i.xy_m = 2.4f; i.height_m = 0.5f; expect(State::TERMINAL, i, State::TERMINAL, Event::NONE, "terminal drift inside tolerance");
    i = good(); i.xy_m = 5.0f; i.height_m = 0.1f; i.contact_ms = 100; expect(State::TERMINAL, i, State::ABORT, Event::UNSAFE_TOUCHDOWN, "contact not yet settled still aborts");
    i = good(); i.xy_m = 5.0f; i.height_m = 0.1f; i.contact_ms = 400; expect(State::TERMINAL, i, State::TERMINAL, Event::NONE, "on surface: drift ignored");
    i = good(); i.xy_m = 5.0f; i.height_m = 0.1f; i.lost_ms = 5000; i.target_valid = false; i.contact_ms = 400; expect(State::TERMINAL, i, State::TERMINAL, Event::NONE, "on surface: target loss ignored");
    i = good(); i.xy_m = 5.0f; i.height_m = 0.1f; i.contact_ms = 2600; expect(State::TERMINAL, i, State::TOUCHDOWN, Event::CONTACT_CONFIRMED, "forced touchdown backup");
    i = good(); i.xy_m = 5.0f; i.height_m = 1.7f; i.contact_ms = 2600; expect(State::TERMINAL, i, State::TERMINAL, Event::NONE, "no forced touchdown far above target");
    i = good(); i.xy_m = 2.6f; i.height_m = 0.5f; expect(State::TERMINAL, i, State::ABORT, Event::UNSAFE_TOUCHDOWN, "terminal drifted");
    i = good(); i.xy_m = 0.4f; i.target_valid = false; i.lost_ms = 500;  expect_stay(State::TERMINAL, i, "terminal brief dropout");
    i = good(); i.xy_m = 0.4f; i.target_valid = false; i.lost_ms = 1500; expect(State::TERMINAL, i, State::ABORT, Event::UNSAFE_TOUCHDOWN, "terminal long dropout");
    // contact wins over a simultaneous unsafe reading
    i = good(); i.xy_m = 3.0f; i.land_complete = true; expect(State::TERMINAL, i, State::TOUCHDOWN, Event::CONTACT_CONFIRMED, "contact beats unsafe");

    // HOLD
    i = good(); i.valid_ms = 1000; i.state_ms = 2000; expect(State::HOLD, i, State::FOLLOW, Event::TRACKING_RECOVERED, "hold recovered");
    i = good(); i.valid_ms = 300;  i.state_ms = 2000; expect_stay(State::HOLD, i, "hold recovering");
    i = lost(good()); i.state_ms = 5000; expect(State::HOLD, i, State::ABORT, Event::RECOVERY_TIMEOUT, "hold timeout");
    i = lost(good()); i.state_ms = 1000; expect_stay(State::HOLD, i, "hold waiting");
    // recovered target on the same tick as the timeout: prefer recovery
    i = good(); i.valid_ms = 2000; i.state_ms = 6000; expect(State::HOLD, i, State::FOLLOW, Event::TRACKING_RECOVERED, "recovery beats timeout");

    // ABORT -> RECOVERY (unconditional)
    i = good(); i.target_valid = false; expect(State::ABORT, i, State::RECOVERY, Event::ABORT_INITIATED, "abort->recovery");

    // RECOVERY
    i = good(); i.recovery_climb_done = true; i.valid_ms = 1000; i.state_ms = 4000;
    expect(State::RECOVERY, i, State::FOLLOW, Event::LANDING_PERMITTED, "recovery retry");
    i = good(); i.recovery_climb_done = false; i.state_ms = 1000; expect_stay(State::RECOVERY, i, "recovery still climbing");
    i = good(); i.recovery_climb_done = true; i.target_valid = false; i.state_ms = 2000; expect_stay(State::RECOVERY, i, "recovery waiting for target");
    i = good(); i.recovery_climb_done = true; i.target_valid = false; i.state_ms = 15000; expect(State::RECOVERY, i, State::LAND, Event::EMERGENCY_LANDING, "recovery timeout");
    i = good(); i.recovery_climb_done = true; i.valid_ms = 5000; i.retries_used = 2; expect(State::RECOVERY, i, State::LAND, Event::EMERGENCY_LANDING, "retries exhausted");

    // terminal states absorb everything
    i = good(); expect_stay(State::TOUCHDOWN, i, "touchdown absorbing");
    i = good(); expect_stay(State::LAND, i, "land absorbing");
    i = good(); i.land_complete = true; expect_stay(State::LAND, i, "land absorbing w/ contact");

    // ADDED: ground contact anywhere airborne -> TOUCHDOWN, but not in INITIALIZE
    const State airborne[] = {State::TARGET_ACQUISITION, State::FOLLOW, State::APPROACH, State::DESCENT,
                              State::HOLD, State::ABORT, State::RECOVERY};
    for (State s : airborne) {
        i = good(); i.land_complete = true;
        expect(s, i, State::TOUCHDOWN, Event::CONTACT_CONFIRMED, "ground contact");
    }
}

// Edge set allowed by the diagram, plus documented additions.
static std::set<std::pair<State, State>> allowed_edges()
{
    std::set<std::pair<State, State>> e = {
        {State::INITIALIZE, State::TARGET_ACQUISITION}, {State::INITIALIZE, State::ABORT},
        {State::TARGET_ACQUISITION, State::FOLLOW},     {State::TARGET_ACQUISITION, State::HOLD},
        {State::FOLLOW, State::APPROACH},               {State::FOLLOW, State::HOLD},
        {State::APPROACH, State::DESCENT},              {State::APPROACH, State::HOLD},
        {State::DESCENT, State::TERMINAL},              {State::DESCENT, State::HOLD},
        {State::TERMINAL, State::TOUCHDOWN},            {State::TERMINAL, State::ABORT},
        {State::HOLD, State::FOLLOW},                   {State::HOLD, State::ABORT},
        {State::ABORT, State::RECOVERY},
        {State::RECOVERY, State::FOLLOW},               {State::RECOVERY, State::LAND},
    };
    // ADDED: ground contact from any airborne state
    for (State s : {State::TARGET_ACQUISITION, State::FOLLOW, State::APPROACH, State::DESCENT,
                    State::HOLD, State::ABORT, State::RECOVERY}) {
        e.insert({s, State::TOUCHDOWN});
    }
    return e;
}

static float rnd(float lo, float hi) { return lo + (hi - lo) * (float(std::rand()) / float(RAND_MAX)); }
static uint32_t rndu(uint32_t hi) { return uint32_t(std::rand()) % (hi + 1); }

static void test_fuzz_edges()
{
    const auto allowed = allowed_edges();
    const Config c = cfg();
    long transitions = 0;
    std::srand(12345);

    for (int run = 0; run < 2000; ++run) {
        State s = State::INITIALIZE;
        int retries = 0;
        for (int step = 0; step < 400; ++step) {
            Inputs in{};
            in.init_ok = (std::rand() % 50) != 0;
            in.target_valid = (std::rand() % 4) != 0;
            in.valid_ms = in.target_valid ? rndu(4000) : 0;
            in.lost_ms = in.target_valid ? 0 : rndu(4000);
            in.xy_m = rnd(0.0f, 12.0f);
            in.height_m = rnd(0.0f, 20.0f);
            in.xy_ok_ms = rndu(3000);
            in.state_ms = rndu(20000);
            in.land_complete = (std::rand() % 40) == 0;
            in.recovery_climb_done = (std::rand() % 2) == 0;
            in.retries_used = int8_t(retries);

            const Result r = next_state(s, in, c);
            if (r.state != s) {
                ++transitions;
                CHECK(allowed.count({s, r.state}), "illegal edge %s -> %s (%s)", state_name(s), state_name(r.state), event_name(r.event));
                CHECK(r.event != Event::NONE, "transition %s -> %s has no event", state_name(s), state_name(r.state));
                if (s == State::RECOVERY && r.state == State::FOLLOW) ++retries;   // mirror ModeTarLand::set_state
            } else {
                CHECK(r.event == Event::NONE, "stay in %s carried event %s", state_name(s), event_name(r.event));
            }
            s = r.state;
            if (s == State::TOUCHDOWN || s == State::LAND) {
                // absorbing: must never leave
                for (int k = 0; k < 5; ++k) {
                    CHECK(next_state(s, in, c).state == s, "terminal state %s left", state_name(s));
                }
                break;
            }
        }
    }
    std::printf("fuzz: %ld transitions checked, all on diagram edges\n", transitions);
}

// Worst case: target comes back just long enough every time to be re-tried,
// then vanishes again. The retry budget must still force an emergency landing.
static void test_retry_budget_terminates()
{
    const Config c = cfg();
    State s = State::RECOVERY;
    int retries = 0, entered_follow = 0;
    for (int cycle = 0; cycle < 20 && s != State::LAND; ++cycle) {
        Inputs in = good();
        in.retries_used = int8_t(retries);
        in.recovery_climb_done = true; in.valid_ms = 2000; in.state_ms = 3000;
        Result r = next_state(s, in, c);
        if (r.state == State::FOLLOW) { ++retries; ++entered_follow; s = State::FOLLOW; }
        else { s = r.state; break; }
        // FOLLOW immediately loses the target, HOLD times out, ABORT, RECOVERY again
        in = lost(good());
        s = next_state(s, in, c).state;                       // -> HOLD
        in.state_ms = c.hold_timeout_ms;
        s = next_state(s, in, c).state;                       // -> ABORT
        s = next_state(s, in, c).state;                       // -> RECOVERY
    }
    // one more evaluation after the budget is spent
    Inputs in = good(); in.retries_used = int8_t(retries); in.recovery_climb_done = true; in.valid_ms = 2000;
    s = next_state(s, in, c).state;
    CHECK(entered_follow == c.max_retries, "expected %d retries, saw %d", c.max_retries, entered_follow);
    CHECK(s == State::LAND, "retry budget did not end in LAND (ended in %s)", state_name(s));
}

int main()
{
    test_diagram_edges();
    test_fuzz_edges();
    test_retry_budget_terminates();
    if (failures) {
        std::printf("%d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("all TARLAND FSM tests passed\n");
    return 0;
}
