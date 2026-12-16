// SPDX-License-Identifier: GPL-3.0-or-later

#include "hakoniwa/drone/control_adapter/ap_position_control_3d_backend.hpp"
#include "hakoniwa/drone/control_adapter/ap_flight_supervisor.hpp"

#include <AP_Math/AP_Math.h>
#include <AP_Math/control.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace hakoniwa::drone::control_adapter {

namespace {

// Body (FRD) velocity from the NED velocity and the body-to-NED attitude.
Vector3D ned_to_body(const AttitudeQuaternion& q, const Vector3D& v)
{
    // Rotate by the conjugate of q (NED -> body).
    const double w = q.w, x = -q.x, y = -q.y, z = -q.z;
    const double tx = 2.0 * (y * v.z - z * v.y);
    const double ty = 2.0 * (z * v.x - x * v.z);
    const double tz = 2.0 * (x * v.y - y * v.x);
    return {v.x + w * tx + (y * tz - z * ty), v.y + w * ty + (z * tx - x * tz), v.z + w * tz + (x * ty - y * tx)};
}

AttitudeQuaternion from_euler(double roll, double pitch, double yaw)
{
    const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
    const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
    const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
    return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy};
}

}  // namespace

ApPositionControl3DBackend::ApPositionControl3DBackend(
    const ApAltitudeControlBackendConfig& altitude,
    const ApHorizontalPositionControlBackendConfig& horizontal,
    const ApPositionShapingConfig& shaping,
    const ApFlightPhaseConfig& flight_phase)
    : altitude_(altitude), horizontal_(horizontal), shaping_(shaping), hover_thrust_(altitude.hover_thrust), flight_phase_config_(flight_phase)
{
    altitude_.set_input_shaping(false);  // this stage shapes the 3D target itself
    const double limits[]{shaping.acceleration_xy_mps2, shaping.jerk_xy_mps3, shaping.acceleration_z_mps2, shaping.jerk_z_mps3};
    for (double limit : limits) {
        if (shaping.enabled && !(std::isfinite(limit) && limit > 0.0)) {
            throw std::invalid_argument("ArduPilot position shaping limits must be positive");
        }
    }
    const double phase_limits[]{flight_phase.arming_delay_sec, flight_phase.motor_spool_time_sec, flight_phase.takeoff_slew_time_sec,
                                flight_phase.takeoff_throttle_max, flight_phase.land_speed_mps,
                                flight_phase.land_speed_high_mps, flight_phase.land_alt_low_m};
    for (double value : phase_limits) {
        if (!std::isfinite(value) || value < 0.0) {
            throw std::invalid_argument("ArduPilot flight phase values must be finite and non-negative");
        }
    }
    if (flight_phase.takeoff_slew_time_sec <= 0.0 || flight_phase.takeoff_throttle_max <= 0.0 ||
        flight_phase.land_speed_mps <= 0.0 || flight_phase.land_alt_low_m <= 0.0 ||
        !std::isfinite(flight_phase.takeoff_slew_loop_rate_hz) ||
        flight_phase.takeoff_slew_loop_rate_hz < 0.0) {
        throw std::invalid_argument("ArduPilot flight phase time, throttle, speed and altitude must be positive");
    }
    if (flight_phase.ground_motor_output &&
        (!(flight_phase.motor_spin_arm >= 0.0) ||
         !(flight_phase.motor_spin_min > flight_phase.motor_spin_arm) ||
         !(flight_phase.motor_spin_max > flight_phase.motor_spin_min) ||
         !(flight_phase.motor_spin_max <= 1.0) ||
         !(flight_phase.motor_thrust_expo >= -1.0 && flight_phase.motor_thrust_expo <= 1.0) ||
         !(flight_phase.motor_model_a_coef >= 0.0) ||
         !(flight_phase.motor_model_b_coef > 0.0) ||
         !(flight_phase.motor_nominal_voltage > 0.0) ||
         !(flight_phase.motor_hover_omega > 0.0))) {
        throw std::invalid_argument("ArduPilot ground motor rotor-model values are invalid");
    }
}

double ApPositionControl3DBackend::takeoff_throttle_to_normalized_thrust(double throttle) const
{
    if (!flight_phase_config_.ground_motor_output) {
        return throttle / std::max(1.0e-9, hover_thrust_);
    }
    const double thrust = std::clamp(throttle, 0.0, 1.0);
    const double expo = flight_phase_config_.motor_thrust_expo;
    const double curve = std::abs(expo) < 1.0e-9
        ? thrust
        : ((expo - 1.0) + std::sqrt((1.0 - expo) * (1.0 - expo) + 4.0 * expo * thrust)) /
            (2.0 * expo);
    const double duty = flight_phase_config_.motor_spin_min +
        (flight_phase_config_.motor_spin_max - flight_phase_config_.motor_spin_min) *
            std::clamp(curve, 0.0, 1.0);
    return normalized_thrust_at_duty(duty);
}

double ApPositionControl3DBackend::normalized_thrust_at_duty(double duty) const
{
    if (!flight_phase_config_.ground_motor_output || duty <= 0.0) {
        return 0.0;
    }
    const double a = flight_phase_config_.motor_model_a_coef;
    const double b = flight_phase_config_.motor_model_b_coef;
    const double voltage = flight_phase_config_.motor_nominal_voltage;
    const double omega = a > 0.0
        ? (-b + std::sqrt(b * b + 4.0 * a * voltage * duty)) / (2.0 * a)
        : voltage * duty / b;
    const double hover_omega = flight_phase_config_.motor_hover_omega;
    return (omega * omega) / (hover_omega * hover_omega);
}

void ApPositionControl3DBackend::reset()
{
    altitude_.reset();
    horizontal_.reset();
    altitude_.set_acceleration_feedforward(0.0);
    horizontal_.set_acceleration_feedforward(0.0, 0.0);
    shaping_started_ = false;
    phase_started_ = false;
    phase_time_sec_ = 0.0;
    landed_candidate_sec_ = 0.0;
    landed_maybe_ = landed_ = false;
    takeoff_land_complete_ = true;
    takeoff_controller_initialized_ = false;
    takeoff_slew_throttle_ = 0.0;
    landing_vel_up_mps_ = landing_accel_up_mps2_ = 0.0;
    landing_shaping_started_ = false;
}

void ApPositionControl3DBackend::enter_phase(FlightPhase phase, const PositionControl3DState& state)
{
    const bool continue_landing = phase_started_ && flight_phase_ == FlightPhase::Landing && landing_shaping_started_;
    const bool leaving_descend = phase_started_ && flight_phase_ == FlightPhase::Descend;
    flight_phase_ = phase;
    phase_started_ = true;
    if (phase == FlightPhase::Descend) {
        descend_yaw_rad_ = state.yaw_rad;
        // ModeLand::do_not_use_GPS keeps the vertical path and landing detector running.
        if (continue_landing) {
            return;
        }
    }
    phase_time_sec_ = 0.0;
    landed_candidate_sec_ = 0.0;
    landed_maybe_ = landed_ = false;
    takeoff_land_complete_ = true;
    takeoff_controller_initialized_ = false;
    takeoff_slew_throttle_ = 0.0;
    landing_vel_up_mps_ = -state.velocity.z;
    landing_accel_up_mps2_ = 0.0;
    landing_shaping_started_ = phase == FlightPhase::Descend ||
        (phase == FlightPhase::Landing && flight_phase_config_.landing_profile);
    shaping_started_ = false;
    // ModeLand::init keeps an active vertical controller. The altitude backend
    // is already reset at construction, on reset, and while on the ground.
    if (phase == FlightPhase::Descend) {
        return;
    }
    hold_x_ned_ = state.position.x;
    hold_y_ned_ = state.position.y;
    if (phase == FlightPhase::Takeoff || !std::isfinite(ground_z_ned_)) {
        ground_z_ned_ = state.position.z;
    }
    altitude_.reset();
    horizontal_.reset();
    if (leaving_descend) {
        altitude_.set_acceleration_feedforward(0.0);
        horizontal_.set_acceleration_feedforward(0.0, 0.0);
    }
}

PositionControl3DOutput ApPositionControl3DBackend::run_takeoff(
    const PositionControl3DPositionInput& input, double dt_sec)
{
    const auto ground_output = [&](double throttle) {
        PositionControl3DOutput output{};
        // _AutoTakeoff::run resets the yaw target during spool-up and commands a
        // zero heading rate while land_complete remains set.
        output.target_attitude = from_euler(0.0, 0.0, input.state.yaw_rad);
        output.thrust.body_z = -throttle / std::max(1.0e-9, hover_thrust_);
        output.target_yaw_rate_rad_sec = 0.0;
        return output;
    };

    phase_time_sec_ += dt_sec;
    if (phase_time_sec_ <= flight_phase_config_.arming_delay_sec) {
        // ArduCopter keeps the motor interlock off for ARMING_DELAY_SEC after arming.  The common
        // contract does not expose the arm timestamp, so this adapter starts that delay on entry
        // to Takeoff.  This matches the supported mission/Commander sequence (takeoff immediately
        // after arm), but intentionally differs if Takeoff is requested long after arming.
        altitude_.reset();
        horizontal_.reset();
        return ground_output(0.0);
    }

    const double takeoff_elapsed = phase_time_sec_ - flight_phase_config_.arming_delay_sec;
    if (takeoff_elapsed <= flight_phase_config_.motor_spool_time_sec) {
        // ArduCopter takeoff.cpp waits for THROTTLE_UNLIMITED while relaxing its position
        // controllers.  The adapter has no spool-state output, so this interval is represented by
        // a Duty ramp from zero to MOT_SPIN_MIN and a level attitude.  Convert
        // each Duty through the vehicle rotor model because the public output
        // is T/T_hover, not an ESC actuator value.  Interlock and motor spool
        // feedback are not part of the common contract.
        altitude_.reset();
        horizontal_.reset();
        const double ratio = std::clamp(
            takeoff_elapsed / flight_phase_config_.motor_spool_time_sec, 0.0, 1.0);
        const double duty = ratio * flight_phase_config_.motor_spin_min;
        return ground_output(normalized_thrust_at_duty(duty) * hover_thrust_);
    }

    // ArduCopter takeoff.cpp increments throttle by dt/TKOFF_SLEW_TIME and
    // constrains the result to 0..1.  TKOFF_THR_MAX is only the landed-state
    // exit threshold; it does not scale the slew rate.  These are normalized
    // thrust units before MOT_THST_EXPO and the MOT_SPIN_MIN/MAX actuator map.
    const double slew_dt = flight_phase_config_.takeoff_slew_loop_rate_hz > 0.0
        ? 1.0 / flight_phase_config_.takeoff_slew_loop_rate_hz
        : dt_sec;
    takeoff_slew_throttle_ = std::clamp(
        takeoff_slew_throttle_ + slew_dt / flight_phase_config_.takeoff_slew_time_sec,
        0.0, 1.0);
    const double throttle_cap = takeoff_slew_throttle_;
    // _AutoTakeoff::run keeps land_complete set after spool-up, slews throttle,
    // and calls init_z_controller every cycle.  It does not begin
    // input_pos_vel_accel_z until motion is detected or the slew reaches 90%
    // (bounded by TKOFF_THR_MAX).  Starting at hover thrust instead makes the
    // desired path run ahead of a vehicle that has not actually left ground.
    if (takeoff_land_complete_) {
        altitude_.reset();
        horizontal_.reset();
        const bool throttle_reached = throttle_cap >= std::min(flight_phase_config_.takeoff_throttle_max, 0.9);
        const bool acceleration_detected = -input.state.acceleration.z >= 0.5 * shaping_.acceleration_z_mps2;
        const bool velocity_detected = -input.state.velocity.z >= 0.1 * altitude_.speed_up_mps();
        if (throttle_reached || acceleration_detected || velocity_detected) {
            takeoff_land_complete_ = false;
        }
        // ArduCopter returns on the cycle that clears land_complete; position
        // shaping starts on the following controller cycle.
        return ground_output(
            takeoff_throttle_to_normalized_thrust(throttle_cap) * hover_thrust_);
    }

    // Start the path from the measured position, velocity and acceleration on
    // the first cycle after the ArduCopter-equivalent liftoff decision.  Seed
    // the acceleration PID with the preceding open-loop throttle, as
    // AC_PosControl::init_z_controller does, to keep output continuous.
    if (!takeoff_controller_initialized_) {
        AltitudeControlInput altitude{};
        altitude.attitude = input.state.attitude;
        altitude.position.z = -input.state.position.z;
        altitude.velocity.vz = -input.state.velocity.z;
        altitude.acceleration.az = -input.state.acceleration.z;
        altitude_.initialize_from_throttle(
            altitude, takeoff_throttle_to_normalized_thrust(throttle_cap) * hover_thrust_);
        takeoff_controller_initialized_ = true;
    }
    phase_dispatch_bypass_ = true;
    auto output = run_position(input, dt_sec);
    phase_dispatch_bypass_ = false;
    const double normalized_cap = takeoff_throttle_to_normalized_thrust(throttle_cap);
    output.thrust.body_z = std::max(output.thrust.body_z, -normalized_cap);
    return output;
}

PositionControl3DOutput ApPositionControl3DBackend::run_landing(
    const PositionControl3DPositionInput& input, double dt_sec, bool pause_descent)
{
    if (!std::isfinite(dt_sec) || dt_sec <= 0.0) {
        throw std::invalid_argument("landing control dt must be positive");
    }
    phase_time_sec_ += dt_sec;
    const bool descend = input.flight_phase == FlightPhase::Descend;
    const double yaw = descend ? descend_yaw_rad_ : input.target_yaw_rad.value_or(input.state.yaw_rad);
    const std::optional<double> yaw_rate = descend ? std::optional{0.0} : input.target_yaw_rate_rad_sec;
    if (landed_) {
        PositionControl3DOutput output{};
        output.target_attitude = from_euler(0.0, 0.0, yaw);
        // ArduCopter returns to GROUND_IDLE after touchdown.  Its actuator
        // settles at MOT_SPIN_ARM; expose the equivalent rotor thrust.
        output.thrust.body_z = -normalized_thrust_at_duty(
            flight_phase_config_.motor_spin_arm);
        output.target_yaw_rate_rad_sec = yaw_rate;
        return output;
    }

    // ArduCopter mode.cpp land_run_vertical_control: LAND_SPEED below LAND_ALT_LOW; above it,
    // approach from LAND_SPEED_HIGH (or WPNAV_SPEED_DN).  This adapter deliberately has no
    // rangefinder/WoW input, so height is the estimated local position above the takeoff ground.
    const double height = std::max(0.0, ground_z_ned_ - input.state.position.z);
    const double high_speed = flight_phase_config_.land_speed_high_mps > 0.0
        ? flight_phase_config_.land_speed_high_mps : altitude_.speed_down_mps();
    double descent_speed = flight_phase_config_.land_speed_mps;
    if (height > flight_phase_config_.land_alt_low_m) {
        const double excess = height - flight_phase_config_.land_alt_low_m;
        descent_speed = std::min(high_speed, std::max(flight_phase_config_.land_speed_mps,
            std::sqrt(2.0 * shaping_.acceleration_z_mps2 * excess)));
    }
    // ArduCopter passes this climb-rate command through land_at_climb_rate_cm(),
    // input_vel_accel_z() and shape_vel_accel().  Keep the same up-positive desired
    // velocity/acceleration state and apply WPNAV_ACCEL_Z and PSC_JERK_Z before the
    // vertical controller sees the landing command.
    if (!landing_shaping_started_) {
        landing_vel_up_mps_ = -input.state.velocity.z;
        landing_accel_up_mps2_ = 0.0;
        landing_shaping_started_ = true;
    }
    const float dt = static_cast<float>(dt_sec);
    float shaped_velocity = static_cast<float>(landing_vel_up_mps_);
    float shaped_acceleration = static_cast<float>(landing_accel_up_mps2_);
    update_vel_accel(shaped_velocity, shaped_acceleration, dt, 0.0f, 0.0f);
    const float climb_rate = pause_descent ? 0.0f : -static_cast<float>(descent_speed);
    shape_vel_accel(climb_rate, 0.0f,
                    shaped_velocity, shaped_acceleration,
                    -static_cast<float>(shaping_.acceleration_z_mps2),
                    static_cast<float>(shaping_.acceleration_z_mps2),
                    static_cast<float>(shaping_.jerk_z_mps3), dt, true);
    landing_vel_up_mps_ = shaped_velocity;
    landing_accel_up_mps2_ = shaped_acceleration;
    altitude_.set_acceleration_feedforward(landing_accel_up_mps2_);

    AltitudeControlInput altitude{};
    altitude.mode = AltitudeControlMode::Velocity;
    altitude.target_velocity.vz = landing_vel_up_mps_;
    PositionControl3DOutput output{};
    if (descend) {
        // ModeLand::nogps_run with no pilot input commands level attitude and zero yaw rate.
        output.target_attitude = from_euler(0.0, 0.0, yaw);
        output.target_yaw_rate_rad_sec = yaw_rate;
        output.thrust = run_altitude(input.state, altitude, dt_sec);
        altitude_.set_target_thrust_angle(0.0);
    } else {
        HorizontalPositionControlInput horizontal{};
        horizontal.mode = HorizontalControlMode::Position;
        horizontal.target_position = {hold_x_ned_, hold_y_ned_};
        output = run(input.state, altitude, horizontal, input.target_yaw_rad, yaw_rate, dt_sec);
    }

    // In positionless LAND, use vertical acceleration for the touchdown gate.
    const double acceleration = descend ? std::abs(input.state.acceleration.z) :
        std::sqrt(input.state.acceleration.x * input.state.acceleration.x +
                  input.state.acceleration.y * input.state.acceleration.y +
                  input.state.acceleration.z * input.state.acceleration.z);
    const bool thrust_lower = output.thrust.body_z >= -1.0e-3 || (motor_limits_ && motor_limits_->lower);
    const bool contact = height <= 0.10 && std::abs(input.state.velocity.z) < 1.0 &&
                         acceleration < 1.0 && thrust_lower;
    landed_candidate_sec_ = contact ? landed_candidate_sec_ + dt_sec : 0.0;
    landed_maybe_ = landed_candidate_sec_ >= 0.2;
    if (landed_candidate_sec_ >= 1.0) {
        landed_ = true;
        std::clog << "AP adapter landed phase_time_sec=" << phase_time_sec_ << '\n';
        altitude_.reset();
        horizontal_.reset();
        output.thrust.body_z = -normalized_thrust_at_duty(
            flight_phase_config_.motor_spin_arm);
    }
    return output;
}

// AC_PosControl::input_pos_xyz (and init_xy_controller / init_z_controller for the first call):
// advance the desired path by dt with its acceleration, then shape a new jerk-limited acceleration
// toward the target, the speed split between xy and z along the direction to it (kinematic_limit).
void ApPositionControl3DBackend::shape_position_target(
    const PositionControl3DState& state, const Vector3D& target_ned, double dt_sec)
{
    if (!shaping_started_) {
        pos_ne_[0] = state.position.x; pos_ne_[1] = state.position.y;
        vel_ne_[0] = state.velocity.x; vel_ne_[1] = state.velocity.y;
        accel_ne_[0] = state.acceleration.x; accel_ne_[1] = state.acceleration.y;
        pos_up_ = -state.position.z; vel_up_ = -state.velocity.z;
        accel_up_ = -state.acceleration.z;
        shaping_started_ = true;
    }
    const float dt = static_cast<float>(dt_sec);

    Vector2p pos_xy{pos_ne_[0], pos_ne_[1]};
    Vector2f vel_xy{float(vel_ne_[0]), float(vel_ne_[1])};
    Vector2f accel_xy{float(accel_ne_[0]), float(accel_ne_[1])};
    update_pos_vel_accel_xy(pos_xy, vel_xy, accel_xy, dt, Vector2f{}, Vector2f{}, Vector2f{});
    postype_t pos_z = pos_up_;
    float vel_z = float(vel_up_);
    float accel_z = float(accel_up_);
    update_pos_vel_accel(pos_z, vel_z, accel_z, dt, 0.0f, 0.0f, 0.0f);

    // NEU, as AC_PosControl
    const postype_t target_up = -target_ned.z;
    Vector3f dest{float(target_ned.x - pos_xy.x), float(target_ned.y - pos_xy.y), float(target_up - pos_z)};
    float vel_max_xy = 0.0f;
    float vel_max_z = 0.0f;
    if (is_positive(dest.length_squared())) {
        dest.normalize();
        const float vel_max = kinematic_limit(dest, float(horizontal_.speed_max_mps()),
                                              float(altitude_.speed_up_mps()), float(altitude_.speed_down_mps()));
        vel_max_xy = vel_max * dest.xy().length();
        vel_max_z = fabsf(vel_max * dest.z);
    }
    shape_pos_vel_accel_xy(Vector2p{target_ned.x, target_ned.y}, Vector2f{}, Vector2f{}, pos_xy, vel_xy, accel_xy,
                           vel_max_xy, float(shaping_.acceleration_xy_mps2), float(shaping_.jerk_xy_mps3), dt, false);
    const float accel_max_z = float(shaping_.acceleration_z_mps2);
    shape_pos_vel_accel(target_up, 0.0f, 0.0f, pos_z, vel_z, accel_z, -vel_max_z, vel_max_z,
                        -constrain_float(accel_max_z, 0.0f, 7.5f), accel_max_z, float(shaping_.jerk_z_mps3), dt, false);

    pos_ne_[0] = pos_xy.x; pos_ne_[1] = pos_xy.y;
    vel_ne_[0] = vel_xy.x; vel_ne_[1] = vel_xy.y;
    accel_ne_[0] = accel_xy.x; accel_ne_[1] = accel_xy.y;
    pos_up_ = pos_z; vel_up_ = vel_z; accel_up_ = accel_z;
}

PositionControl3DOutput ApPositionControl3DBackend::run(
    const PositionControl3DState& state,
    AltitudeControlInput altitude,
    HorizontalPositionControlInput horizontal,
    const std::optional<double>& target_yaw_rad,
    const std::optional<double>& target_yaw_rate_rad_sec,
    double dt_sec)
{
    const Vector3D body = ned_to_body(state.attitude, state.velocity);
    altitude.body_velocity = {body.x, body.y, -body.z};

    horizontal.position = {state.position.x, state.position.y};
    horizontal.velocity = {state.velocity.x, state.velocity.y};
    horizontal.acceleration = {state.acceleration.x, state.acceleration.y};
    // Without a yaw target the heading is held. The lean angles are computed
    // in the heading the target attitude has, so that the attitude's thrust
    // vector points where the horizontal stage asks while the vehicle turns
    // (lean angles in the current heading, applied at the target heading,
    // tilt the wrong way by the heading difference).
    const double yaw = target_yaw_rad.value_or(state.yaw_rad);
    horizontal.yaw_rad = yaw;

    const NormalizedVerticalThrustCommand thrust = run_altitude(state, altitude, dt_sec);
    const HorizontalTiltTarget tilt = horizontal_.run(horizontal, dt_sec);

    PositionControl3DOutput output{};
    output.target_attitude = from_euler(tilt.roll_rad, tilt.pitch_rad, yaw);
    // The attitude stage tracks this target from the next cycle; AC_PosControl's throttle boost on
    // the next cycle uses its thrust angle (AC_AttitudeControl _thrust_angle).
    altitude_.set_target_thrust_angle(std::acos(std::clamp(std::cos(tilt.roll_rad) * std::cos(tilt.pitch_rad), -1.0, 1.0)));
    output.thrust = thrust;
    output.target_yaw_rate_rad_sec = target_yaw_rate_rad_sec;
    return output;
}

NormalizedVerticalThrustCommand ApPositionControl3DBackend::run_altitude(
    const PositionControl3DState& state, AltitudeControlInput altitude, double dt_sec)
{
    // The altitude stage is up-positive. The 3D stage is NED.
    altitude.attitude = state.attitude;
    altitude.position.z = -state.position.z;
    altitude.velocity.vz = -state.velocity.z;
    altitude.acceleration.az = -state.acceleration.z;
    return altitude_.run(altitude, dt_sec);
}

PositionControl3DOutput ApPositionControl3DBackend::run_position(
    const PositionControl3DPositionInput& input, double dt_sec)
{
    switch (input.flight_phase) {
    case FlightPhase::Normal:
    case FlightPhase::Takeoff:
    case FlightPhase::Landing:
    case FlightPhase::Descend:
        break;
    default:
        throw std::invalid_argument("unknown position control flight phase");
    }
    if (!phase_dispatch_bypass_) {
        if (!phase_started_ || input.flight_phase != flight_phase_) {
            enter_phase(input.flight_phase, input.state);
        }
        if (input.flight_phase == FlightPhase::Takeoff && flight_phase_config_.takeoff_profile) {
            return run_takeoff(input, dt_sec);
        }
        const bool pause_descent = landing_status_ && landing_status_->pause_descent;
        if (input.flight_phase == FlightPhase::Descend ||
            (input.flight_phase == FlightPhase::Landing && (flight_phase_config_.landing_profile || pause_descent))) {
            return run_landing(input, dt_sec, pause_descent);
        }
        if (input.flight_phase == FlightPhase::Landing && landing_shaping_started_) {
            // The pause ended with the landing profile disabled. Resume the caller's position target.
            landing_shaping_started_ = false;
            shaping_started_ = false;
            altitude_.set_acceleration_feedforward(0.0);
        }
    }
    if (shaping_.enabled) {
        if (!std::isfinite(dt_sec) || dt_sec <= 0.0) {
            throw std::invalid_argument("position control dt must be positive");
        }
        // Control to the shaped path: its position as the target, its velocity and acceleration as
        // feed-forward (on top of any the caller gives), as AC_PosControl update_xy/z_controller.
        shape_position_target(input.state, input.target_position, dt_sec);
        PositionControl3DPositionInput shaped = input;
        shaped.target_position = {pos_ne_[0], pos_ne_[1], -pos_up_};
        const Vector3D given = input.feedforward_velocity.value_or(Vector3D{});
        shaped.feedforward_velocity = Vector3D{given.x + vel_ne_[0], given.y + vel_ne_[1], given.z - vel_up_};
        horizontal_.set_acceleration_feedforward(accel_ne_[0], accel_ne_[1]);
        altitude_.set_acceleration_feedforward(accel_up_);
        AltitudeControlInput altitude{};
        altitude.mode = AltitudeControlMode::Position;
        altitude.target_altitude = -shaped.target_position.z;
        altitude.target_velocity.vz = -shaped.feedforward_velocity->z;
        HorizontalPositionControlInput horizontal{};
        horizontal.mode = HorizontalControlMode::Position;
        horizontal.target_position = {shaped.target_position.x, shaped.target_position.y};
        horizontal.target_velocity = {shaped.feedforward_velocity->x, shaped.feedforward_velocity->y};
        return run(input.state, altitude, horizontal, input.target_yaw_rad, input.target_yaw_rate_rad_sec, dt_sec);
    }
    AltitudeControlInput altitude{};
    altitude.mode = AltitudeControlMode::Position;
    altitude.target_altitude = -input.target_position.z;
    if (input.feedforward_velocity) {
        altitude.target_velocity.vz = -input.feedforward_velocity->z;
    }
    HorizontalPositionControlInput horizontal{};
    horizontal.mode = HorizontalControlMode::Position;
    horizontal.target_position = {input.target_position.x, input.target_position.y};
    if (input.feedforward_velocity) {
        horizontal.target_velocity = {input.feedforward_velocity->x, input.feedforward_velocity->y};
    }
    return run(input.state, altitude, horizontal, input.target_yaw_rad, input.target_yaw_rate_rad_sec, dt_sec);
}

PositionControl3DOutput ApPositionControl3DBackend::run_velocity(
    const PositionControl3DVelocityInput& input, double dt_sec)
{
    if (phase_started_ && flight_phase_ == FlightPhase::Descend) {
        enter_phase(FlightPhase::Normal, input.state);
    }
    // Velocity targets are not shaped here; a later position target restarts the path from the vehicle.
    shaping_started_ = false;
    altitude_.set_acceleration_feedforward(0.0);
    horizontal_.set_acceleration_feedforward(0.0, 0.0);
    AltitudeControlInput altitude{};
    altitude.mode = AltitudeControlMode::Velocity;
    altitude.target_velocity.vz = -input.target_velocity.z;
    HorizontalPositionControlInput horizontal{};
    horizontal.mode = HorizontalControlMode::Velocity;
    horizontal.target_velocity = {input.target_velocity.x, input.target_velocity.y};
    return run(input.state, altitude, horizontal, input.target_yaw_rad, input.target_yaw_rate_rad_sec, dt_sec);
}

}  // namespace hakoniwa::drone::control_adapter
