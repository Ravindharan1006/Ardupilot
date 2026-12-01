
/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once

#include "AP_Follow_config.h"

#if AP_FOLLOW_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_Common/Location.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS_MAVLink.h>
#include <AC_PID/AC_P.h>
#include <AP_RTC/JitterCorrection.h>

//==============================================================================
// AP_Follow Class
// Target Following Logic for ArduPilot Vehicles
//==============================================================================

class AP_Follow
{

public:
    //==========================================================================
    // Public Enums
    //==========================================================================

    // enum for FOLLOW_OPTIONS parameter
    enum class Option {
        MOUNT_FOLLOW_ON_ENTER = 1
    };

    // enum for YAW_BEHAVE parameter
    enum YawBehave {
        YAW_BEHAVE_NONE = 0,
        YAW_BEHAVE_FACE_LEAD_VEHICLE = 1,
        YAW_BEHAVE_SAME_AS_LEAD_VEHICLE = 2,
        YAW_BEHAVE_DIR_OF_FLIGHT = 3
    };

    // Source currently supplying the accepted target state.
    enum class TargetSource : uint8_t {
        NONE = 0,
        GLOBAL_POSITION_INT,
        FOLLOW_TARGET
    };

    //==========================================================================
    // Constructor and Singleton Access
    //==========================================================================

    // constructor
    AP_Follow();

    // enable as singleton
    static AP_Follow *get_singleton(void) {
        return _singleton;
    }

    // returns true if library is enabled
    bool enabled() const { return _enabled; }

    // set which target to follow
    void set_target_sysid(uint8_t sysid) { _sysid.set(sysid); }

    // Resets the follow mode offsets to zero if they were automatically
    // initialized. Should be called when exiting Follow mode.
    void clear_offsets_if_required();

    //==========================================================================
    // Target Estimation and Tracking Methods
    //==========================================================================

    // Returns true if following is enabled and a recent target location
    // update has been received.
    bool have_target() const;

    // Projects the target's position, velocity, and heading forward using
    // the latest updates, smoothing with input shaping if necessary.
    void update_estimates();

    // Retrieves the estimated target position, velocity, and acceleration
    // in the NED frame relative to the origin (meters, m/s, m/s^2).
    bool get_target_pos_vel_accel_NED_m(Vector3p &pos_ned_m,
                                        Vector3f &vel_ned_ms,
                                        Vector3f &accel_ned_mss) const;

    // Retrieves the estimated target position, velocity, and acceleration
    // in the NED frame, including configured positional offsets.
    bool get_ofs_pos_vel_accel_NED_m(Vector3p &pos_ofs_ned_m,
                                     Vector3f &vel_ofs_ned_ms,
                                     Vector3f &accel_ofs_ned_mss) const;

    // Retrieves the estimated target heading and heading rate in radians.
    bool get_heading_heading_rate_rad(float &heading_rad,
                                      float &heading_rate_rads) const;

    //==========================================================================
    // Target Data Quality and Source Status
    //==========================================================================

    // Returns the source of the currently accepted target state.
    TargetSource get_target_source() const {
        return _active_source;
    }

    // True only when an accepted target position measurement is available.
    bool target_position_valid() const {
        return _target_position_valid;
    }

    // True only when the accepted target data contains a valid velocity.
    // A missing velocity field must not be interpreted as measured zero.
    bool target_velocity_valid() const {
        return _target_velocity_valid;
    }

    // True only when the accepted target data contains a valid acceleration.
    bool target_acceleration_valid() const {
        return _target_acceleration_valid;
    }

    // Returns the age of the most recently accepted target position update.
    // Caller supplies the current system time to keep this accessor
    // independent of a particular clock implementation.
    uint32_t get_target_age_ms(uint32_t now_ms) const {
        return _target_position_valid ?
            (now_ms - _last_location_update_ms) : UINT32_MAX;
    }

    // Returns true if a target position update is within the supplied
    // freshness limit.
    bool is_target_fresh(uint32_t now_ms,
                         uint32_t timeout_ms) const {
        return _target_position_valid &&
               (get_target_age_ms(now_ms) <= timeout_ms);
    }

    // Returns the last accepted update time for the active target state.
    uint32_t get_last_update_ms() const {
        return _last_location_update_ms;
    }

    //==========================================================================
    // Global Location and Velocity Retrieval (LUA Bindings)
    //==========================================================================

    // Retrieves the estimated global location and velocity of the target.
    bool get_target_location_and_velocity(Location &loc,
                                          Vector3f &vel_ned);

    // Retrieves the estimated global location and velocity of the target,
    // including configured positional offsets (for LUA bindings).
    bool get_target_location_and_velocity_ofs(Location &loc,
                                              Vector3f &vel_ned);

    // Retrieves the estimated target heading in degrees
    // (0 degrees = North, 90 degrees = East) for LUA bindings.
    bool get_target_heading_deg(float &heading);

    // Retrieves the estimated target heading rate in degrees per second.
    bool get_target_heading_rate_degs(float &_target_heading_rate_degs);

    // Retrieves the distance vector to the target, the distance vector
    // including configured offsets, and target velocity in the NED frame.
    bool get_target_dist_and_vel_NED_m(Vector3f &dist_ned,
                                       Vector3f &dist_with_ofs,
                                       Vector3f &vel_ned);

    //==========================================================================
    // Accessor Methods
    //==========================================================================

    // get target sysid
    uint8_t get_target_sysid() const {
        return _sysid.get();
    }

    // get position controller. This controller is not used within this
    // library but it is convenient to hold it here.
    const AC_P& get_pos_p() const {
        return _p_pos;
    }

    // get user defined yaw behaviour
    YawBehave get_yaw_behave() const {
        return (YawBehave)_yaw_behave.get();
    }

    // initialise offsets to provided distance vector to other vehicle
    // (in meters in NED frame) if required
    void init_offsets_if_required();

    //==========================================================================
    // MAVLink Message Handling
    //==========================================================================

    // Parse MAVLink messages which may hold target position, velocity,
    // and attitude information.
    void handle_msg(const mavlink_message_t &msg);

    //==========================================================================
    // GCS Reporting Methods
    //==========================================================================

    // get horizontal distance to target (including offset) in meters
    float get_distance_to_target_m() const {
        return _dist_to_target_m;
    }

    // get bearing to target (including offset) in degrees
    float get_bearing_to_target_deg() const {
        return _bearing_to_target_deg;
    }

    // returns true if a follow option enabled
    bool option_is_enabled(Option option) const {
        return (_options.get() & (uint16_t)option) != 0;
    }

    //==========================================================================
    // Parameter Group Info
    //==========================================================================

    // parameter list
    static const struct AP_Param::GroupInfo var_info[];

    // set offset and offset type
    void set_offset(Vector3f offset, int8_t offset_type);
    Vector3f get_offset() const;

private:
    //==========================================================================
    // Private Helper Functions and Singleton
    //==========================================================================

    // Singleton instance of the AP_Follow class.
    static AP_Follow *_singleton;

    // returns true if we should extract information from msg
    bool should_handle_message(const mavlink_message_t &msg) const;

    // Checks whether the current estimate should be reset based on position
    // and velocity errors.
    bool estimate_error_too_large() const;

    // Calculates max velocity change under trapezoidal or triangular
    // acceleration profile (jerk-limited).
    float calc_max_velocity_change(float accel_max,
                                   float jerk_max,
                                   float timeout_sec) const;

    // Rotates a 3D vector clockwise by the specified angle in degrees.
    Vector3f rotate_vector(const Vector3f &vec,
                           float angle_deg) const;

    // Resets the recorded distance and bearing to zero.
    void clear_dist_and_bearing_to_target();
    void update_dist_and_bearing_to_target();

    // Handle various MAVLink messages supplying target position.
    bool handle_global_position_int_message(const mavlink_message_t &msg);
    bool handle_follow_target_message(const mavlink_message_t &msg);

    // write out an onboard-log message to help diagnose follow problems
    void Log_Write_FOLL();

    //==========================================================================
    // Parameters
    //==========================================================================

    AP_Int8     _enabled;           // 1 = Follow mode enabled; 0 = disabled
    AP_Int16    _sysid;             // Target MAVLink system ID (0 = auto-select)
    AP_Float    _dist_max_m;        // Maximum allowed target distance (meters)
    AP_Int8     _offset_type;       // 0 = NED; 1 = relative to lead heading
    AP_Vector3f _offset_m;          // Target offset (NED or FRD, depending on type)
    AP_Int8     _yaw_behave;        // Yaw behaviour mode
    AP_Int8     _alt_type;          // 0 = absolute; 1 = relative to home
    AC_P        _p_pos;             // Position error P-controller
    AP_Int16    _options;           // Follow behaviour options bitmask

    AP_Float    _accel_max_ne_mss;  // Max horizontal acceleration (m/s^2)
    AP_Float    _jerk_max_ne_msss;  // Max horizontal jerk (m/s^3)
    AP_Float    _accel_max_d_mss;   // Max vertical acceleration (m/s^2)
    AP_Float    _jerk_max_d_msss;   // Max vertical jerk (m/s^3)
    AP_Float    _accel_max_h_degss; // Max angular acceleration (deg/s^2)
    AP_Float    _jerk_max_h_degsss; // Max angular jerk (deg/s^3)

    //==========================================================================
    // Internal State Variables
    //==========================================================================

    // Timestamp of the most recently accepted target position measurement.
    uint32_t    _last_location_update_ms;

    // Timestamp of the last estimate update.
    uint32_t    _last_estimation_update_ms;

    // Timestamps are retained separately so source arbitration can determine
    // whether FOLLOW_TARGET is still fresh before accepting GPI fallback.
    uint32_t    _last_follow_target_update_ms;
    uint32_t    _last_global_position_update_ms;

    // Latest accepted target state.
    Vector3p    _target_pos_ned_m;
    Vector3f    _target_vel_ned_ms;
    Vector3f    _target_accel_ned_mss;
    float       _target_heading_deg;
    float       _target_heading_rate_degs;

    // Explicit validity flags. These prevent absent MAVLink fields from
    // silently being interpreted as valid zero-valued measurements.
    bool        _target_position_valid;
    bool        _target_velocity_valid;
    bool        _target_acceleration_valid;

    // Source of the currently accepted target state.
    TargetSource _active_source;

    // Estimated target state.
    bool        _estimate_valid;
    Vector3p    _estimate_pos_ned_m;
    Vector3f    _estimate_vel_ned_ms;
    Vector3f    _estimate_accel_ned_mss;
    float       _estimate_heading_rad;
    float       _estimate_heading_rate_rads;
    float       _estimate_heading_accel_radss;

    // Estimated target state with offsets applied.
    Vector3p    _ofs_estimate_pos_ned_m;
    Vector3f    _ofs_estimate_vel_ned_ms;
    Vector3f    _ofs_estimate_accel_ned_mss;

    bool        _automatic_sysid;
    int16_t     _sysid_used;

    float       _dist_to_target_m;
    float       _bearing_to_target_deg;
    bool        _offsets_were_zero;

    // Retained for compatibility with the existing message-processing
    // implementation. Source arbitration will be refined in AP_Follow.cpp.
    bool        _using_follow_target;

    HAL_Semaphore _follow_sem;

    // Jitter correction helper for smoothing offboard timestamps.
    JitterCorrection _jitter{500};
};

//==============================================================================
// AP_Follow Accessor
//==============================================================================

namespace AP {
    AP_Follow &follow();
};

#endif // AP_FOLLOW_ENABLED
