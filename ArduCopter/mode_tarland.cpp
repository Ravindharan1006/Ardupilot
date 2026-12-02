#include "Copter.h"

#if MODE_TARLAND_ENABLED

// #define MIN_DESCENT_ALT_OFF 1.5f   // switch to Landing at 1.0 m above target
// #define MIN_FOLLOW_DIST     1.0f   // horizontal error must be <= 1.0 m
// #define HOVER_ALT           15.0f  // normal follow altitude
// #define INTERMEDIATE_ALT    10.0f
// #define INTERMEDIATE_DIST   5.0f

// #define TARLAND_SOFT_DESCENT_SPEED_CMS 30.0f  // Downward speed: cm/s

const AP_Param::GroupInfo ModeTarLand::var_info[] = {

    // @Param: DESC_OFS
    // @DisplayName: TarLand final descent offset
    // @Description: Height above target at which the vehicle switches to LAND
    // @Units: m
    // @Range: 0.2 5
    // @User: Standard
    AP_GROUPINFO("DESC_OFS", 1, ModeTarLand, _min_descent_alt_off, 1.5f),

    // @Param: FOLL_DIST
    // @DisplayName: TarLand max horizontal error for descent
    // @Units: m
    // @Range: 0.1 5
    // @User: Standard
    AP_GROUPINFO("FOLL_DIST", 2, ModeTarLand, _min_follow_dist, 1.0f),

    // @Param: HOVER_ALT
    // @DisplayName: TarLand follow altitude
    // @Units: m
    // @User: Standard
    AP_GROUPINFO("HOVER_ALT", 3, ModeTarLand, _hover_alt, 15.0f),

    // @Param: INT_ALT
    // @DisplayName: TarLand intermediate altitude
    // @Units: m
    // @User: Standard
    AP_GROUPINFO("INT_ALT", 4, ModeTarLand, _intermediate_alt, 10.0f),

    // @Param: INT_DIST
    // @DisplayName: TarLand intermediate distance
    // @Units: m
    // @User: Standard
    AP_GROUPINFO("INT_DIST", 5, ModeTarLand, _intermediate_dist, 5.0f),

    // @Param: DESC_SPD
    // @DisplayName: TarLand soft descent speed
    // @Units: cm/s
    // @Range: 10 200
    // @User: Standard
    AP_GROUPINFO("DESC_SPD", 6, ModeTarLand, _soft_descent_speed, 30.0f),

    // @Param: TRK_TMO
    // @DisplayName: TarLand target age limit
    // @Description: Target is treated as lost when no position update has arrived for this long (FOLLOW/APPROACH/DESCENT -> HOLD)
    // @Units: s
    // @Range: 0.2 3
    // @User: Standard
    AP_GROUPINFO("TRK_TMO", 7, ModeTarLand, _trk_timeout, 1.0f),

    // @Param: TRK_OK
    // @DisplayName: TarLand stable time
    // @Description: A condition (target valid, inside landing envelope) must hold this long before it is trusted. Used for TARGET_ACQUISITION->FOLLOW, APPROACH->DESCENT, HOLD->FOLLOW and RECOVERY->FOLLOW
    // @Units: s
    // @Range: 0.2 5
    // @User: Standard
    AP_GROUPINFO("TRK_OK", 8, ModeTarLand, _trk_ok_time, 1.0f),

    // @Param: HOLD_TMO
    // @DisplayName: TarLand hold timeout
    // @Description: Time allowed in HOLD waiting for tracking to recover before ABORT
    // @Units: s
    // @Range: 1 30
    // @User: Standard
    AP_GROUPINFO("HOLD_TMO", 9, ModeTarLand, _hold_timeout, 5.0f),

    // @Param: HOLD_CLMB
    // @DisplayName: TarLand hold climb
    // @Description: Height gained when HOLD is entered from DESCENT, to get clear of the target. 0 disables
    // @Units: m
    // @Range: 0 10
    // @User: Standard
    AP_GROUPINFO("HOLD_CLMB", 10, ModeTarLand, _hold_climb, 2.0f),

    // @Param: DESC_XYMX
    // @DisplayName: TarLand max horizontal error in DESCENT
    // @Description: DESCENT -> HOLD when horizontal error to target exceeds this
    // @Units: m
    // @Range: 0.5 10
    // @User: Standard
    AP_GROUPINFO("DESC_XYMX", 11, ModeTarLand, _descent_xy_max, 2.0f),

    // @Param: ABRT_XY
    // @DisplayName: TarLand max horizontal error in TERMINAL
    // @Description: TERMINAL -> ABORT (unsafe touchdown) when horizontal error to target exceeds this
    // @Units: m
    // @Range: 0.5 10
    // @User: Standard
    AP_GROUPINFO("ABRT_XY", 12, ModeTarLand, _abort_xy, 2.0f),

    // @Param: TERM_LOST
    // @DisplayName: TarLand target-loss tolerance in TERMINAL
    // @Description: TERMINAL -> ABORT if the target estimate is lost for longer than this
    // @Units: s
    // @Range: 0 5
    // @User: Standard
    AP_GROUPINFO("TERM_LOST", 13, ModeTarLand, _term_lost_time, 1.0f),

    // @Param: ABRT_CLMB
    // @DisplayName: TarLand abort climb
    // @Description: Height gained above the abort point while in RECOVERY
    // @Units: m
    // @Range: 1 30
    // @User: Standard
    AP_GROUPINFO("ABRT_CLMB", 14, ModeTarLand, _abort_climb, 5.0f),

    // @Param: ABRT_SPD
    // @DisplayName: TarLand abort climb speed
    // @Units: cm/s
    // @Range: 20 500
    // @User: Standard
    AP_GROUPINFO("ABRT_SPD", 15, ModeTarLand, _abort_climb_speed, 100.0f),

    // @Param: RCV_TMO
    // @DisplayName: TarLand recovery timeout
    // @Description: RECOVERY -> LAND (emergency landing) if tracking is not restored within this time
    // @Units: s
    // @Range: 3 120
    // @User: Standard
    AP_GROUPINFO("RCV_TMO", 16, ModeTarLand, _recovery_timeout, 15.0f),

    // @Param: MAX_RETRY
    // @DisplayName: TarLand landing re-attempts
    // @Description: Number of times RECOVERY may send the vehicle back to FOLLOW before an emergency landing is forced
    // @Range: 0 10
    // @User: Standard
    AP_GROUPINFO("MAX_RETRY", 17, ModeTarLand, _max_retries, 2),

    // @Param: INIT_TMO
    // @DisplayName: TarLand initialization timeout
    // @Description: INITIALIZE -> ABORT if no valid target arrives within this time of entering the mode
    // @Units: s
    // @Range: 1 30
    // @User: Standard
    AP_GROUPINFO("INIT_TMO", 18, ModeTarLand, _init_timeout, 3.0f),

    // @Param: APP_HYST
    // @DisplayName: TarLand approach hysteresis
    // @Description: APPROACH -> HOLD when horizontal error exceeds INT_DIST times this
    // @Range: 1.1 3
    // @User: Advanced
    AP_GROUPINFO("APP_HYST", 19, ModeTarLand, _approach_hyst, 1.5f),

    // @Param: TERM_BAND
    // @DisplayName: TarLand terminal trigger band
    // @Description: TERMINAL (soft descent) starts when height above target <= DESC_OFS + this. The follow controller approaches DESC_OFS asymptotically and never reaches it, so this band must be > 0
    // @Units: m
    // @Range: 0.1 2
    // @User: Standard
    AP_GROUPINFO("TERM_BAND", 20, ModeTarLand, _term_band, 0.5f),

    // @Param: LOSS_TOL
    // @DisplayName: TarLand target-loss tolerance
    // @Description: Target must be invalid for this long before FOLLOW/APPROACH/DESCENT drop to HOLD. Rides out single-loop glitches
    // @Units: s
    // @Range: 0 2
    // @User: Standard
    AP_GROUPINFO("LOSS_TOL", 21, ModeTarLand, _loss_tol, 0.5f),

    // @Param: XY_TOL
    // @DisplayName: TarLand horizontal tolerance
    // @Description: Margin added to the exit limits (DESC_XYMX, ABRT_XY), to the TERMINAL entry gate and to the "on target" latch (FOLL_DIST). Entering a condition uses the nominal limit, leaving it needs the nominal limit plus this tolerance (hysteresis)
    // @Units: m
    // @Range: 0 2
    // @User: Standard
    AP_GROUPINFO("XY_TOL", 22, ModeTarLand, _xy_tol, 0.5f),

    // @Param: TD_HGT
    // @DisplayName: TarLand touchdown height
    // @Description: In TERMINAL, a stalled descent (vertical speed under 8 cm/s although a descent is commanded) at or below this height above the target is treated as ground contact: horizontal chasing stops and the abort checks are suspended so the land detector can fire
    // @Units: m
    // @Range: 0 3
    // @User: Standard
    AP_GROUPINFO("TD_HGT", 23, ModeTarLand, _td_hgt, 1.0f),

    // @Param: TD_CONF
    // @DisplayName: TarLand touchdown confirmation time
    // @Description: Continuous contact (stalled descent, see TD_HGT, or throttle at minimum with no descent) before TERMINAL forces TOUCHDOWN if the Copter land detector has not fired. Applies only within 1 m of the target
    // @Units: s
    // @Range: 0.5 10
    // @User: Standard
    AP_GROUPINFO("TD_CONF", 24, ModeTarLand, _td_conf, 1.0f),

    // @Param: TD_MODE
    // @DisplayName: TarLand horizontal velocity after ground contact
    // @Description: What the horizontal velocity command is once ground contact is seen in TERMINAL. 0 = zero ground velocity (target is not carrying the vehicle: static ground, HITL, SITL). 1 = match the target's velocity, so the vehicle is stationary relative to a moving platform and its skids do not drag or trip
    // @Values: 0:Zero ground velocity,1:Match target velocity
    // @User: Standard
    AP_GROUPINFO("TD_MODE", 25, ModeTarLand, _td_mode, 0),

    AP_GROUPEND
};
/**
 * mode_tarland.cpp - follow another mavlink enabled vehicle and land on it
 * Use AP_FOLLOW library to achieve follow the target
 */
ModeTarLand::ModeTarLand(void) : ModeGuided()
{
    AP_Param::setup_object_defaults(this, var_info);
}

bool ModeTarLand::init(bool ignore_checks)
{

    if(!ignore_checks){
        if(!AP::ahrs().home_is_set()){
            return false;
        }
    }

    if(!g2.follow.enabled()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Set FOLL_ENABLE = 1");
        return false;
    }

    // TARLAND is a mid-air mode. Entering it on the ground would trip the
    // touchdown logic immediately and try to disarm.
    if (copter.ap.land_complete) {
        gcs().send_text(MAV_SEVERITY_WARNING, "TARLAND: must be airborne");
        return false;
    }

    // reuse guided mode
    if (!ModeGuided::init(ignore_checks)) {
        return false;
    }

    // reset supervisor
    _state = SubMode::INITIALIZE;
    _state_entry_ms = AP_HAL::millis();
    _valid_flag = false;
    _lost_flag = false;
    _xy_ok_flag = false;
    _have_fix = false;
    _target_valid = false;
    _target_age_ms = UINT32_MAX;
    _retries_used = 0;
    _climb_goal_cm = 0.0f;
    _recovery_climb_done = false;
    _last_land_diag_ms = 0;
    _last_status_ms = 0;
    has_target_info = false;
    desired_velocity_neu_cms.zero();

    return true;
}

/*
  Build the threshold set the supervisor uses from the TLND_ parameters.
*/
TarLandFSM::Config ModeTarLand::make_fsm_config() const
{
    TarLandFSM::Config cfg;
    cfg.approach_dist_m     = _intermediate_dist.get();
    cfg.approach_hyst       = MAX(1.1f, _approach_hyst.get());
    cfg.follow_dist_m       = _min_follow_dist.get();
    cfg.terminal_alt_m      = _min_descent_alt_off.get();
    cfg.terminal_band_m     = MAX(0.1f, _term_band.get());
    cfg.xy_tol_m            = MAX(0.0f, _xy_tol.get());
    cfg.loss_tol_ms         = (uint32_t)(MAX(0.0f, _loss_tol.get()) * 1000.0f);
    cfg.descent_xy_max_m    = MAX(_descent_xy_max.get(), _min_follow_dist.get());
    cfg.abort_xy_m          = MAX(_abort_xy.get(), _min_follow_dist.get());
    cfg.init_timeout_ms     = (uint32_t)(MAX(0.0f, _init_timeout.get()) * 1000.0f);
    cfg.stable_ms           = (uint32_t)(MAX(0.0f, _trk_ok_time.get()) * 1000.0f);
    cfg.hold_timeout_ms     = (uint32_t)(MAX(0.0f, _hold_timeout.get()) * 1000.0f);
    cfg.terminal_lost_ms    = (uint32_t)(MAX(0.0f, _term_lost_time.get()) * 1000.0f);
    cfg.contact_settle_ms   = 300;
    cfg.contact_confirm_ms  = (uint32_t)(MAX(0.5f, _td_conf.get()) * 1000.0f);
    cfg.force_touchdown_h_m = 1.0f;
    cfg.recovery_timeout_ms = (uint32_t)(MAX(0.0f, _recovery_timeout.get()) * 1000.0f);
    cfg.max_retries         = _max_retries.get();
    return cfg;
}

/*
  Refresh target-relative vectors and decide whether the estimate can be
  trusted *this loop*. "Trusted" means all of:
    - AP_Follow reports a valid estimate
    - the newest position update is younger than TLND_TRK_TMO (much tighter
      than AP_Follow's own 3 s timeout, which at ship/car speeds is tens of
      metres of extrapolation)
    - the numbers are finite
  Continuous valid / lost / in-envelope durations are tracked here so the
  supervisor only ever sees plain durations.
*/
void ModeTarLand::update_target_status()
{
    const uint32_t now = AP_HAL::millis();

    get_target_info();

    const uint32_t last_update_ms = g2.follow.get_last_update_ms();
    _target_age_ms = (last_update_ms == 0) ? UINT32_MAX : (now - last_update_ms);

    const bool finite = dist_vec.is_nan() == false && dist_vec.is_inf() == false &&
                        target_vel.is_nan() == false && target_vel.is_inf() == false;

    _target_valid = has_target_info && finite && g2.follow.have_target() &&
                    (_target_age_ms <= (uint32_t)(_trk_timeout.get() * 1000.0f));

    // dist_vec / target_vel keep their last good values while the target is
    // briefly invalid; the supervisor's loss tolerance decides how long that
    // is acceptable.
    if (_target_valid) {
        _have_fix = true;
    }

    if (_target_valid) {
        if (!_valid_flag) {
            _valid_flag = true;
            _valid_since_ms = now;
        }
        _lost_flag = false;
    } else {
        if (!_lost_flag) {
            _lost_flag = true;
            _lost_since_ms = now;
        }
        _valid_flag = false;
    }

    // Hysteresis: become "on target" inside FOLL_DIST, stay so until FOLL_DIST + XY_TOL
    const float xy_limit = _min_follow_dist.get() + (_xy_ok_flag ? MAX(0.0f, _xy_tol.get()) : 0.0f);
    const bool xy_ok = _target_valid && (dist_vec.xy().length() <= xy_limit);
    if (xy_ok) {
        if (!_xy_ok_flag) {
            _xy_ok_flag = true;
            _xy_ok_since_ms = now;
        }
    } else {
        _xy_ok_flag = false;
    }
}

/*
  Detect that the vehicle is on (or pressing on) the surface during TERMINAL.
  Two independent signs, either is enough:
    - stalled descent: TERMINAL always commands a descent, so a vertical speed
      of less than 8 cm/s within TLND_TD_HGT of the target (and 2 s after
      entering TERMINAL, once the descent has built up) means the ground is
      holding the vehicle up
    - blocked: the motors are at their lower throttle limit while the vehicle
      is not descending
  Horizontal tracking (feed-forward + error) continues right up to this
  point, so the touchdown position error stays minimal. The land detector
  cannot fire while the horizontal controller keeps demanding a large lean
  (large_angle_request), so once contact is seen soft_land_target() stops
  chasing the target.
*/
void ModeTarLand::update_contact_status()
{
    bool contact = false;

    if (_state == SubMode::TERMINAL) {
        const float vz_cms = pos_control->get_vel_estimate_NEU_cms().z;
        const bool descent_built_up = (AP_HAL::millis() - _state_entry_ms) > 2000U;
        const bool stalled = descent_built_up && _have_fix &&
                             dist_vec.z <= _td_hgt.get() && vz_cms > -8.0f;
        const bool blocked = motors->limit.throttle_lower && vz_cms > -10.0f;
        contact = stalled || blocked;
    }

    const uint32_t now = AP_HAL::millis();
    if (contact) {
        if (!_contact_flag) {
            _contact_flag = true;
            _contact_since_ms = now;
        }
    } else {
        _contact_flag = false;
        _contact_relaxed = false;
    }
}

/*
  Apply entry actions and announce a transition.
*/
void ModeTarLand::set_state(SubMode new_state, TarLandFSM::Event ev)
{
    const SubMode old_state = _state;
    if (new_state == old_state) {
        return;
    }

    _state = new_state;
    _state_entry_ms = AP_HAL::millis();

    // The snapshot after the event is what tells you WHY a transition fired:
    // v = target valid now, hti = AP_Follow getter ok, hv = AP_Follow have_target(),
    // age = ms since newest target update, xy/z = last-known distance to target.
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "TL: %s -> %s (%s) v=%d hti=%d hv=%d age=%u xy=%.2f z=%.2f",
                  TarLandFSM::state_name(old_state),
                  TarLandFSM::state_name(new_state),
                  TarLandFSM::event_name(ev),
                  (int)_target_valid, (int)has_target_info, (int)g2.follow.have_target(),
                  (unsigned)MIN(_target_age_ms, 99999U),
                  _have_fix ? dist_vec.xy().length() : -1.0f,
                  _have_fix ? dist_vec.z : -1.0f);

    const float alt_cm = pos_control->get_pos_estimate_NEU_cm().z;

    switch (new_state) {
    case SubMode::HOLD:
        // Entering HOLD from DESCENT means we are low over a target we can no
        // longer trust: gain some height first, then hold. Everywhere else
        // simply hold position.
        _ref_alt_cm = alt_cm;
        _climb_goal_cm = (old_state == SubMode::DESCENT) ? MAX(0.0f, _hold_climb.get()) * 100.0f : 0.0f;
        break;

    case SubMode::ABORT:
        _ref_alt_cm = alt_cm;
        _climb_goal_cm = MAX(0.0f, _abort_climb.get()) * 100.0f;
        _recovery_climb_done = false;
        break;

    case SubMode::RECOVERY:
        // keep the reference altitude latched in ABORT
        break;

    case SubMode::FOLLOW:
        if (old_state == SubMode::RECOVERY) {
            _retries_used++;
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "TL: landing re-attempt %d/%d",
                          (int)_retries_used, (int)_max_retries.get());
        }
        _climb_goal_cm = 0.0f;
        break;

    default:
        break;
    }
}

void ModeTarLand::run()
{
    if (!motors->armed()) {
        return;
    }

    update_target_status();
    update_contact_status();

    const uint32_t now = AP_HAL::millis();

    // ---- supervisor: decide the state for this loop -------------------------
    TarLandFSM::Inputs in {};
    in.init_ok       = AP::ahrs().home_is_set() && g2.follow.enabled();
    in.target_valid  = _target_valid;
    in.valid_ms      = _valid_flag ? (now - _valid_since_ms) : 0;
    in.lost_ms       = _lost_flag ? (now - _lost_since_ms) : 0;
    // last-known geometry (not INFINITY) while the target is briefly invalid,
    // otherwise a one-loop glitch would look like a huge horizontal error
    in.xy_m          = _have_fix ? dist_vec.xy().length() : INFINITY;
    in.height_m      = _have_fix ? dist_vec.z : INFINITY;
    in.xy_ok_ms      = _xy_ok_flag ? (now - _xy_ok_since_ms) : 0;
    in.state_ms      = now - _state_entry_ms;
    in.contact_ms    = _contact_flag ? (now - _contact_since_ms) : 0;
    in.land_complete = copter.ap.land_complete;
    in.recovery_climb_done = _recovery_climb_done;
    in.retries_used  = _retries_used;

    const TarLandFSM::Result r = TarLandFSM::next_state(_state, in, make_fsm_config());
    if (r.state != _state) {
        set_state(r.state, r.event);
    }

    // ---- actuation for the (possibly new) state ------------------------------
    run_state_actions();

    // diagnostics in every state (HOLD/RECOVERY/etc. are exactly when they matter)
    log_tarland_diagnostics();

    // 1 Hz status line
    if ((now - _last_status_ms) >= 1000U) {
        _last_status_ms = now;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "TL %s valid=%d age=%ums xy=%.2f z=%.2f",
                      TarLandFSM::state_name(_state), (int)_target_valid,
                      (unsigned)MIN(_target_age_ms, 99999U),
                      _have_fix ? dist_vec.xy().length() : -1.0f,
                      _have_fix ? dist_vec.z : -1.0f);
    }
}

void ModeTarLand::run_state_actions()
{
    switch (_state) {

    // Nothing to track yet: hold where we are.
    case SubMode::INITIALIZE:
    case SubMode::TARGET_ACQUISITION:
    case SubMode::ABORT:
        hold_position();
        break;

    // Normal approach: track the target at a state-dependent offset above it.
    case SubMode::FOLLOW:
        g2.follow.set_offset(Vector3f{0, 0, -_hover_alt.get()}, offset_type);
        follow_target();
        break;

    case SubMode::APPROACH:
        g2.follow.set_offset(Vector3f{0, 0, -_intermediate_alt.get()}, offset_type);
        follow_target();
        break;

    case SubMode::DESCENT:
        g2.follow.set_offset(Vector3f{0, 0, -_min_descent_alt_off.get()}, offset_type);
        follow_target();
        break;

    // Committed final descent onto the target.
    case SubMode::TERMINAL:
        soft_land_target();
        break;

    // Degraded tracking: stop chasing a stale estimate. If we came from
    // DESCENT, climb clear of the target first.
    case SubMode::HOLD:
        climb_to_goal(100.0f);
        break;

    // Climb to a safe altitude; the supervisor decides when to retry or land.
    case SubMode::RECOVERY:
        climb_to_goal(_abort_climb_speed.get());
        if (!_recovery_climb_done &&
            (pos_control->get_pos_estimate_NEU_cm().z - _ref_alt_cm) >= (_climb_goal_cm - 50.0f)) {
            _recovery_climb_done = true;
        }
        break;

    case SubMode::TOUCHDOWN:
        do_touchdown();
        break;

    case SubMode::LAND:
        do_emergency_land();
        break;
    }
}

/*
  Command a velocity through Guided's controller and run it. Used for every
  state that is not tracking the target.
*/
void ModeTarLand::command_velocity(const Vector3f &vel_neu_cms)
{
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    desired_velocity_neu_cms = vel_neu_cms;
    ModeGuided::set_velocity(vel_neu_cms, false, 0.0f, false, 0.0f, false, false);
    ModeGuided::run();
}

/*
  Hold position horizontally; climb at speed_cms until _climb_goal_cm above
  the latched reference altitude has been gained (0 goal = pure hold).
*/
void ModeTarLand::climb_to_goal(float speed_cms)
{
    Vector3f vel;
    if (_climb_goal_cm > 0.0f) {
        const float gained_cm = pos_control->get_pos_estimate_NEU_cm().z - _ref_alt_cm;
        if (gained_cm < _climb_goal_cm) {
            vel.z = MIN(speed_cms, MAX(20.0f, (_climb_goal_cm - gained_cm)));  // taper into the goal
        }
    }
    command_velocity(vel);
}

/*
  TOUCHDOWN: same ground handling and disarm condition as native LAND.
*/
void ModeTarLand::do_touchdown()
{
    make_safe_ground_handling();

    if (motors->get_spool_state() == AP_Motors::SpoolState::GROUND_IDLE) {
        const uint32_t now = AP_HAL::millis();
        if ((now - _last_land_diag_ms) >= 1000U) {
            _last_land_diag_ms = now;
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "TL: touchdown, disarming");
        }
        copter.arming.disarm(AP_Arming::Method::LANDED);
    }
}

/*
  LAND: hand over to native LAND mode, which is the most-tested descent
  path in Copter. If the hand-over is refused for any reason, keep descending
  here so a failed mode switch can never leave the vehicle hovering.
*/
void ModeTarLand::do_emergency_land()
{
    if (copter.set_mode(Mode::Number::LAND, ModeReason::FAILSAFE)) {
        return;   // this mode no longer runs
    }

    const uint32_t now = AP_HAL::millis();
    if ((now - _last_land_diag_ms) >= 1000U) {
        _last_land_diag_ms = now;
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "TL: LAND mode refused, descending locally");
    }
    command_velocity(Vector3f{0.0f, 0.0f, -MAX(10.0f, _soft_descent_speed.get())});
}


void ModeTarLand::get_target_info()
{

    has_target_info = g2.follow.get_target_dist_and_vel_NED_m(dist_vec, dist_vec_offs, target_vel);
}


void ModeTarLand::follow_target(bool soft_landing)
{

    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // convert pos_err_off to cm in NEU frame
    const Vector3f pos_err_off_neu(dist_vec_offs.x * 100.0f, dist_vec_offs.y * 100.0f, -dist_vec_offs.z * 100.0f);
    get_desired_vel_neu_cms(desired_velocity_neu_cms, pos_err_off_neu, dist_vec, dist_vec_offs);

    limit_desired_velocity_xy(desired_velocity_neu_cms, pos_err_off_neu);
    add_feedforward_velocity_xy(desired_velocity_neu_cms);

    limit_desired_velocity_z(desired_velocity_neu_cms, pos_err_off_neu);
    add_feedforward_velocity_z(desired_velocity_neu_cms);
    
    if (soft_landing) {
        // NEU frame: negative Z means downward.
        desired_velocity_neu_cms.z = -_soft_descent_speed.get() - target_vel.z * 100.0f;
    }
    
    // limit the velocity for obstacle/fence avoidance
    copter.avoid.adjust_velocity(desired_velocity_neu_cms, pos_control->get_pos_NE_p().kP().get(), pos_control->get_max_accel_NE_cmss(), pos_control->get_pos_U_p().kP().get(), pos_control->get_max_accel_U_cmss(), G_Dt);

    ModeTarLand::yaw_behaviour yaw_info = get_yaw_behaviour();

    // log output at 1 Hz (guided's own request-logging flag)
    const uint32_t now = AP_HAL::millis();
    bool log_request = false;
    if ((now - last_log_ms >= 1000) || (last_log_ms == 0)) {
        log_request = true;
        last_log_ms = now;
    }

    // re-use guided mode's velocity controller (takes NEU)
    ModeGuided::set_velocity(desired_velocity_neu_cms, yaw_info.use_yaw, yaw_info.yaw_cd, false, 0.0f, false, log_request);
    
    ModeGuided::run();
}

/**
 * Calculates the desired velocity from position error using P controller
 */
void ModeTarLand::get_desired_vel_neu_cms(Vector3f &desired_vel_neu_cms, const Vector3f pos_err_off_neu, Vector3f pos_err, Vector3f pos_err_off)
{

    // calculate the desired relative velocity vector in cm/s in NEU frame
const float kp = g2.follow.get_pos_p().kP();
    desired_vel_neu_cms = pos_err_off_neu*kp;
}

void ModeTarLand::limit_desired_velocity_xy(Vector3f &desired_vel_neu_cms, Vector3f pos_err_off_neu)
{
    // create horizontal unit vector towards target (required for slow down calculations)
    Vector2f dir_to_target_xy(desired_vel_neu_cms.x, desired_vel_neu_cms.y);
    if (!dir_to_target_xy.is_zero()) {
        dir_to_target_xy.normalize();
    }

    // slow down horizontally as we approach target (use 1/2 of maximum deceleration for gentle slow down)
    const float dist_to_target_xy = Vector2f(pos_err_off_neu.x, pos_err_off_neu.y).length();
    // apply sqrt controller to limit velocity
    Vector2f desired_vel_xy_cms(desired_vel_neu_cms.x, desired_vel_neu_cms.y);
    copter.avoid.limit_velocity_2D(pos_control->get_pos_NE_p().kP().get(), pos_control->get_max_accel_NE_cmss() * 0.5f, desired_vel_xy_cms, dir_to_target_xy, dist_to_target_xy, copter.G_Dt);
    desired_vel_neu_cms.xy() = desired_vel_xy_cms;
}

void ModeTarLand::limit_desired_velocity_z(Vector3f &desired_vel_neu_cms, Vector3f pos_err_off_neu)
{
    // limit vertical desired_velocity_neu_cms to slow as we approach target (we use 1/2 of maximum deceleration for gentle slow down)
    const float des_vel_z_max = copter.avoid.get_max_speed(pos_control->get_pos_U_p().kP().get(), pos_control->get_max_accel_U_cmss() * 0.5f, fabsf(pos_err_off_neu.z), copter.G_Dt);
    desired_vel_neu_cms.z = constrain_float(desired_vel_neu_cms.z, -des_vel_z_max, des_vel_z_max);
}

void ModeTarLand::add_feedforward_velocity_xy(Vector3f &desired_vel_neu_cms)
{
    desired_vel_neu_cms.xy() += target_vel.xy()*100.0f;
    desired_vel_neu_cms.xy().limit_length(pos_control->get_max_speed_NE_cms());
}

void ModeTarLand::add_feedforward_velocity_z(Vector3f &desired_vel_neu_cms)
{
    desired_vel_neu_cms.z += -target_vel.z * 100.0f;
    // limit desired velocity to be between maximum climb and descent rates
    desired_vel_neu_cms.z = constrain_float(desired_vel_neu_cms.z, -fabsf(pos_control->get_max_speed_down_cms()), pos_control->get_max_speed_up_cms());

}

ModeTarLand::yaw_behaviour ModeTarLand::get_yaw_behaviour()
{
    bool use_yaw = false;
    float yaw_cd = 0.0f;
    // calculate vehicle heading
    switch (g2.follow.get_yaw_behave()) {
        case AP_Follow::YAW_BEHAVE_FACE_LEAD_VEHICLE: {
            if (dist_vec.xy().length_squared() > 1.0) {
                yaw_cd = get_bearing_cd(Vector2f{}, dist_vec.xy());
                use_yaw = true;
            }
            break;
        }

        case AP_Follow::YAW_BEHAVE_SAME_AS_LEAD_VEHICLE: {
            float target_hdg = 0.0f;
            if (g2.follow.get_target_heading_deg(target_hdg)) {
                yaw_cd = target_hdg * 100.0f;
                use_yaw = true;
            }
            break;
        }

        case AP_Follow::YAW_BEHAVE_DIR_OF_FLIGHT: {
            if (desired_velocity_neu_cms.xy().length_squared() > (100.0 * 100.0)) {
                yaw_cd = get_bearing_cd(Vector2f{}, desired_velocity_neu_cms.xy());
                use_yaw = true;
            }
            break;
        }

        case AP_Follow::YAW_BEHAVE_NONE:
        default:
            // do nothing
            break;

    }

    ModeTarLand::yaw_behaviour yaw_info;
    yaw_info.use_yaw = use_yaw;
    yaw_info.yaw_cd = yaw_cd;

    return yaw_info;
}

void ModeTarLand::soft_land_target()
{
    // On the surface: stop chasing the target (feed-forward and position error
    // both), clear any wound-up lean and just keep pressing down so the land
    // detector can confirm touchdown. A target driving away is expected here.
    if (_contact_flag && (AP_HAL::millis() - _contact_since_ms) >= 300U) {
        if (!_contact_relaxed) {
            _contact_relaxed = true;
            pos_control->relax_velocity_controller_NE();
        }
        Vector3f vel{0.0f, 0.0f, -MAX(10.0f, _soft_descent_speed.get())};
        if (_td_mode.get() == 1) {
            // Moving platform: stay still relative to it. Position error is not chased
            // (that is what tipped the vehicle over), only the platform's own velocity
            // is matched, and only while the estimate is fresh.
            get_target_info();
            if (_target_valid && has_target_info) {
                Vector2f v_xy = target_vel.xy() * 100.0f;
                v_xy.limit_length(pos_control->get_max_speed_NE_cms());
                vel.x = v_xy.x;
                vel.y = v_xy.y;
            }
        }
        command_velocity(vel);
        return;
    }

    // Track the target's zero-offset position during descent.
    const Vector3f offset = {0.0f, 0.0f, 0.0f};
    g2.follow.set_offset(offset, offset_type);

    // Refresh the target-relative estimates after changing offset.
    get_target_info();

    // Target dropped out inside the TERMINAL grace period (TLND_TERM_LOST):
    // keep descending straight down rather than issuing no command at all.
    // The supervisor aborts if the dropout outlasts the grace period.
    if (!_target_valid || !has_target_info) {
        command_velocity(Vector3f{0.0f, 0.0f, -MAX(10.0f, _soft_descent_speed.get())});
        return;
    }

    // Reuse the existing controller with soft descent enabled.
    follow_target(true);
}

void ModeTarLand::log_tarland_diagnostics()
{
    // Limit diagnostic traffic to 2 Hz.
    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - last_diag_ms < 500) {
        return;
    }
    last_diag_ms = now_ms;

    // Target-relative position (NED, metres).
    gcs().send_named_float("TL_DN", dist_vec.x);
    gcs().send_named_float("TL_DE", dist_vec.y);
    gcs().send_named_float("TL_DD", dist_vec.z);

    // Offset-relative position (NED, metres).
    gcs().send_named_float("TL_ON", dist_vec_offs.x);
    gcs().send_named_float("TL_OE", dist_vec_offs.y);
    gcs().send_named_float("TL_OD", dist_vec_offs.z);

    // Target velocity. Verify the getter's frame and units
    // in your checkout before interpreting these values.
    gcs().send_named_float("TL_TVX", target_vel.x);
    gcs().send_named_float("TL_TVY", target_vel.y);
    gcs().send_named_float("TL_TVZ", target_vel.z);

    // Final velocity setpoint sent to Guided, in NEU cm/s.
    gcs().send_named_float("TL_CVX", desired_velocity_neu_cms.x);
    gcs().send_named_float("TL_CVY", desired_velocity_neu_cms.y);
    gcs().send_named_float("TL_CVZ", desired_velocity_neu_cms.z);

    // What the position controller is actually following (Guided may differ from
    // the TL_CV* request, e.g. zeroed by a timeout or avoidance) and landing flags:
    // bit0 land_complete, bit1 land_complete_maybe, bit2 throttle at lower limit.
    const Vector3f &pv = pos_control->get_vel_desired_NEU_cms();
    gcs().send_named_float("TL_PVX", pv.x);
    gcs().send_named_float("TL_PVY", pv.y);
    gcs().send_named_float("TL_PVZ", pv.z);
    gcs().send_named_float("TL_CNT", _contact_flag ? (now_ms - _contact_since_ms) * 0.001f : 0.0f);
    gcs().send_named_float("TL_FLG", static_cast<float>(
        (copter.ap.land_complete ? 1 : 0) |
        (copter.ap.land_complete_maybe ? 2 : 0) |
        (motors->limit.throttle_lower ? 4 : 0)));

    // Current supervisor state (TarLandFSM::State, numeric) and target age.
    gcs().send_named_float("TL_STATE", static_cast<float>(static_cast<uint8_t>(_state)));
    gcs().send_named_float("TL_AGE", _target_age_ms == UINT32_MAX ? -1.0f : _target_age_ms * 0.001f);
}

#endif