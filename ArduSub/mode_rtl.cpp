#include "Sub.h"

/*
 * Init and run calls for RTL flight mode
 *
 * The vehicle faces home, returns in a straight line to the surface above
 * home and holds position there. Vehicles that only have a position estimate at
 * the surface can surface first and return at the surface. If the
 * position estimate is bad on arming or lost on the way the vehicle surfaces
 * and waits for the position estimate, then returns. If the depth sensor
 * reads deeper than SURFACE_DEPTH at the surface, the vehicle is treated as
 * surfaced once it stops climbing. If it reads shallower, the vehicle may
 * believe it is surfaced while still submerged, so once surfaced without
 * position it stops trusting depth and climbs with SURFACE_MAX_THR of
 * upward thrust until position is good.
 */

#define RTL_POSITION_OK_TIME_MS     3000    // position must be good for this long before returning at the surface
#define RTL_POSITION_LOST_TIME_MS   1000    // position must be bad for this long before it is treated as lost
#define RTL_CLIMB_EXIT_TIME_MS      1000    // position must be good for this long before holding depth again after climbing
#define RTL_SURFACE_MARGIN_CM       20      // how far above SURFACE_DEPTH to aim while surfacing
#define RTL_SURFACE_STALL_SPEED_MS  0.05f   // vertical speed below which the vehicle is not climbing
#define RTL_SURFACE_STALL_TIME_MS   5000    // not climbing for this long while surfacing counts as surfaced
#define RTL_ARRIVED_SPEED_MS        0.2f    // horizontal speed below which the vehicle has stopped at home
#define RTL_WAIT_TEXT_INTERVAL_MS   10000   // interval between "waiting for position" messages

const AP_Param::GroupInfo ModeRTL::var_info[] = {

    // @Param: OPTIONS
    // @DisplayName: RTL options
    // @Description: Bitmask of RTL mode options. By default the vehicle returns in a straight line to the surface above home, facing home, then holds position at the surface. "Surface before returning" ascends vertically and waits at the surface for a good position estimate before returning home at the surface, for vehicles that only have GPS at the surface.
    // @Bitmask: 0:Surface before returning (for vehicles with GPS only at the surface)
    // @User: Standard
    AP_GROUPINFO("OPTIONS", 1, ModeRTL, options, 0),

    // @Param: SPEED_MS
    // @DisplayName: RTL speed
    // @Description: The horizontal speed the vehicle will attempt to maintain while returning home. If this is set to zero, WP_SPD will be used instead.
    // @Units: m/s
    // @Range: 0 5
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("SPEED_MS", 2, ModeRTL, speed_ms, 0),

    AP_GROUPEND
};

ModeRTL::ModeRTL(void) : Mode()
{
    AP_Param::setup_object_defaults(this, var_info);
}

bool ModeRTL::init(bool ignore_checks)
{
    if (!ahrs.home_is_set()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RTL requires home");
        return false;
    }

    if (!sub.control_check_barometer()) {
        return false;
    }

    if (!option_is_set(Option::SurfaceFirst) && !sub.position_ok()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RTL requires position (RTL_OPTIONS bit 0 for surface GPS)");
        return false;
    }

    // MANUAL and other modes can leave a stale attitude target. RTL holds the
    // target heading, so start from the current attitude
    attitude_control->reset_target_and_rate(false);

    // the first armed run() selects the initial state
    restart = true;

    return true;
}

// select the first state on entering RTL or re-arming, surfacing first without a good position
void ModeRTL::set_initial_state()
{
    last_position_ok_ms = AP_HAL::millis();
    set_state((option_is_set(Option::SurfaceFirst) || !sub.position_ok()) ? State::SURFACE : State::RETURN);
}

void ModeRTL::run()
{
    float lateral_out = 0.0f;
    float forward_out = 0.0f;

    // if not armed set throttle to zero and exit immediately
    if (!motors.armed()) {
        // Sub vehicles do not stabilize roll/pitch/yaw when disarmed
        motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        attitude_control->set_throttle_out(NEUTRAL_THROTTLE,true,g.throttle_filt);
        attitude_control->relax_attitude_controllers();
        sub.wp_nav.wp_and_spline_init_m();
        motors.set_lateral(lateral_out);
        motors.set_forward(forward_out);
        restart = true;
        return;
    }

    if (restart) {
        restart = false;
        set_initial_state();
    }

    update_state();

    // set motors to full range
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    motors.set_surface_max_throttle(1.0f);

    switch (state) {
    case State::RETURN:
        run_leg(lateral_out, forward_out);
        update_track_heading();
        break;

    case State::SURFACE:
        hold_position_ne(lateral_out, forward_out);
        if (climbing) {
            // open loop upward thrust of SURFACE_MAX_THR, like a pilot holding the throttle stick up
            motors.set_surface_max_throttle(g.surface_max_throttle);
            attitude_control->set_throttle_out(NEUTRAL_THROTTLE + 0.5f * g.surface_max_throttle, false, g.throttle_filt);
            break;
        }
        // aim above SURFACE_DEPTH until surfaced, a target at SURFACE_DEPTH would stall just below it
        position_control->set_alt_target_with_slew_cm(g.surface_depth_cm + (surfaced ? 0.0f : RTL_SURFACE_MARGIN_CM));
        limit_surface_throttle();
        position_control->D_update_controller();
        break;
    }

    motors.set_lateral(lateral_out);
    motors.set_forward(forward_out);

    // roll and pitch from the pilot to keep the joystick attitude trim
    float target_roll, target_pitch;
    sub.get_pilot_desired_lean_angles(channel_roll->get_control_in(), channel_pitch->get_control_in(), target_roll, target_pitch, attitude_control->lean_angle_max_cd());

    attitude_control->input_euler_angle_roll_pitch_yaw_cd(target_roll, target_pitch, heading_cd, true);
}

// check for the end of the current state and move on to the next one
void ModeRTL::update_state()
{
    // ignore short drop outs of the position estimate
    const uint32_t now_ms = AP_HAL::millis();
    if (sub.position_ok()) {
        last_position_ok_ms = now_ms;
    }
    const bool position_lost = now_ms - last_position_ok_ms >= RTL_POSITION_LOST_TIME_MS;

    switch (state) {
    case State::RETURN:
        if (position_lost) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RTL: position lost");
            set_state(State::SURFACE);
        } else if (!arrived && sub.position_ok() && reached_surface_at_home() && stopped_ne()) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RTL: arrived");
            arrived = true;
        }
        break;

    case State::SURFACE:
        // wait for the surface, then for a good position
        surfaced |= sub.ap.at_surface;
        // at_surface is never set if the depth sensor reads deeper than SURFACE_DEPTH at the surface
        if (!surfaced) {
            if (fabsf(position_control->get_vel_estimate_U_ms()) >= RTL_SURFACE_STALL_SPEED_MS) {
                surface_stall_start_ms = 0;
            } else if (surface_stall_start_ms == 0) {
                surface_stall_start_ms = now_ms;
            } else if (now_ms - surface_stall_start_ms >= RTL_SURFACE_STALL_TIME_MS) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RTL: assuming surfaced");
                surfaced = true;
            }
        }
        if (!surfaced || !sub.position_ok()) {
            position_ok_start_ms = 0;
        } else if (position_ok_start_ms == 0) {
            position_ok_start_ms = now_ms;
        } else if (now_ms - position_ok_start_ms >= RTL_POSITION_OK_TIME_MS) {
            set_state(State::RETURN);
            break;
        }
        // the depth sensor may read shallower than the truth, so without position
        // climb against the real surface until position has been good for a while
        if (!surfaced) {
            climbing = false;
        } else if (!climbing && position_lost) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RTL: climbing without position");
            climbing = true;
        } else if (climbing && position_ok_start_ms != 0 && now_ms - position_ok_start_ms >= RTL_CLIMB_EXIT_TIME_MS) {
            climbing = false;
            // hold depth from the current depth, the D limits are still set from set_state()
            position_control->D_init_controller();
        }
        if (surfaced && !sub.position_ok() &&
            (last_wait_text_ms == 0 || now_ms - last_wait_text_ms >= RTL_WAIT_TEXT_INTERVAL_MS)) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RTL: waiting for position");
            last_wait_text_ms = now_ms;
        }
        break;
    }
}

void ModeRTL::set_state(State new_state)
{
    state = new_state;

    // hold the current heading, update_track_heading() turns along the track on the way home
    heading_cd = attitude_control->get_att_target_euler_cd().z;

    switch (state) {
    case State::RETURN:
        arrived = false;
        // start_leg() only fails without an EKF origin. This cannot spin as
        // SURFACE needs RTL_POSITION_OK_TIME_MS of good position to retry
        if (!start_leg()) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RTL: position lost");
            set_state(State::SURFACE);
            return;
        }
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RTL: returning");
        break;

    case State::SURFACE:
        // hold horizontal position while position is good
        position_control->NE_set_max_speed_accel_cm(sub.wp_nav.get_default_speed_NE_cms(), sub.wp_nav.get_wp_acceleration_cmss());
        position_control->NE_set_correction_speed_accel_cm(sub.wp_nav.get_default_speed_NE_cms(), sub.wp_nav.get_wp_acceleration_cmss());
        position_control->NE_init_controller_stopping_point();

        // All limits must be positive
        position_control->D_set_max_speed_accel_cm(sub.wp_nav.get_default_speed_down_cms(), sub.wp_nav.get_default_speed_up_cms(), sub.wp_nav.get_accel_D_cmss());
        position_control->D_set_correction_speed_accel_cm(sub.wp_nav.get_default_speed_down_cms(), sub.wp_nav.get_default_speed_up_cms(), sub.wp_nav.get_accel_D_cmss());
        if (!position_control->D_is_active()) {
            position_control->D_init_controller();
        }
        surfaced = false;
        climbing = false;
        surface_stall_start_ms = 0;
        position_ok_start_ms = 0;
        last_wait_text_ms = 0;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RTL: surfacing");
        break;
    }
}

// start a wp_nav leg to the surface at home
bool ModeRTL::start_leg()
{
    Vector2f home_ne_cm;
    if (!ahrs.get_home().get_vector_xy_from_origin_NE_cm(home_ne_cm)) {
        return false;
    }

    // RTL_SPEED_MS of zero uses the default WP_SPD
    sub.wp_nav.wp_and_spline_init_m(speed_ms);

    // no need to check return status because terrain data is not used
    sub.wp_nav.set_wp_destination_NEU_cm(Vector3f{home_ne_cm.x, home_ne_cm.y, float(g.surface_depth_cm)}, false);

    return true;
}

// follow the current wp_nav leg
void ModeRTL::run_leg(float &lateral_out, float &forward_out)
{
    sub.wp_nav.update_wpnav();
    sub.translate_wpnav_rp(lateral_out, forward_out);
    limit_surface_throttle();
    position_control->D_update_controller();
}

// face along the track to home, holding the heading within WP_RADIUS_M of home where the bearing is unstable
void ModeRTL::update_track_heading()
{
    if (!within_home_radius()) {
        // wp_nav keeps the current heading target while the desired horizontal speed is low
        heading_cd = sub.wp_nav.get_yaw();
    }
}

// returns true if the vehicle is horizontally within WP_RADIUS_M of home
bool ModeRTL::within_home_radius() const
{
    Vector2f home_rel_ne_m;
    if (!ahrs.get_relative_position_NE_home(home_rel_ne_m)) {
        return false;
    }
    return home_rel_ne_m.length() <= sub.wp_nav.get_wp_radius_m();
}

// returns true once a leg to the surface at home is complete
bool ModeRTL::reached_surface_at_home() const
{
    // the limited surface throttle may keep the vehicle from getting within WP_RADIUS_M of the target in 3D
    return sub.wp_nav.reached_wp_destination() || (sub.ap.at_surface && within_home_radius());
}

// returns true if the vehicle has stopped horizontally
bool ModeRTL::stopped_ne() const
{
    Vector3f vel_ned_ms;
    return ahrs.get_velocity_NED(vel_ned_ms) && vel_ned_ms.xy().length() < RTL_ARRIVED_SPEED_MS;
}

// hold horizontal position while the position estimate is good
void ModeRTL::hold_position_ne(float &lateral_out, float &forward_out)
{
    if (!sub.position_ok()) {
        return;
    }
    if (!position_control->NE_is_active()) {
        position_control->NE_init_controller_stopping_point();
    }
    Vector2f vel_ne_cms;
    position_control->input_vel_accel_NE_cm(vel_ne_cms, Vector2f());
    position_control->NE_update_controller();
    sub.translate_pos_control_rp(lateral_out, forward_out);
}

// scale the maximum throttle between SURFACE_MAX_THR and 1 over the last metre below the surface
void ModeRTL::limit_surface_throttle()
{
    float distance_to_surface_m = (g.surface_depth_cm - position_control->get_pos_estimate_U_m() * 100.0f) * 0.01f;
    distance_to_surface_m = constrain_float(distance_to_surface_m, 0.0f, 1.0f);
    motors.set_surface_max_throttle(g.surface_max_throttle + (1.0f - g.surface_max_throttle) * distance_to_surface_m);
}
