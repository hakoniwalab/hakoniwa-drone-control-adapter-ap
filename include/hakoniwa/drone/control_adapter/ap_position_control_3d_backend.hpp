// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "hakoniwa/drone/control_adapter/ap_altitude_control_backend.hpp"
#include "hakoniwa/drone/control_adapter/ap_horizontal_position_control_backend.hpp"
#include "hakoniwa/drone/control_adapter/position_control_3d_backend.hpp"

namespace hakoniwa::drone::control_adapter {

struct ApLandingStatus;

/**
 * AC_PosControl::input_pos_xyz: a position target is not handed to the position P controller as it
 * is. ArduPilot moves a desired position toward it along a kinematic path limited in speed,
 * acceleration and jerk, and controls to that path, with its velocity and acceleration as
 * feed-forward (AC_PosControl _pos_desired, _vel_desired, _accel_desired). Guided mode sets the
 * limits to the commanded or default speed (WPNAV_SPEED, WPNAV_SPEED_UP/DN) and WPNAV_ACCEL /
 * WPNAV_ACCEL_Z, and the jerk to PSC_JERK_XY / PSC_JERK_Z. Speeds come from the stages' limits.
 * enabled false hands the target straight to the stages (the interface contract test checks one
 * call's response that way).
 */
struct ApPositionShapingConfig {
    bool enabled{true};
    double acceleration_xy_mps2{2.5};   // WPNAV_ACCEL
    double jerk_xy_mps3{5.0};           // PSC_JERK_XY
    double acceleration_z_mps2{2.5};    // WPNAV_ACCEL_Z
    double jerk_z_mps3{5.0};            // PSC_JERK_Z
};

struct ApFlightPhaseConfig {
    bool takeoff_profile{true};
    bool landing_profile{true};
    double arming_delay_sec{2.0};           // ARMING_DELAY_SEC adapter constant (not an AP_Param)
    double motor_spool_time_sec{0.5};       // MOT_SPOOL_TIME
    double takeoff_slew_time_sec{2.0};      // TKOFF_SLEW_TIME
    // ArduCopter increments takeoff throttle with its cached G_Dt, which can
    // differ from the elapsed simulation time between controller calls.
    // Zero preserves the adapter's historical use of the caller's dt.
    double takeoff_slew_loop_rate_hz{0.0};  // adapter representation of G_Dt
    double takeoff_throttle_max{0.9};       // TKOFF_THR_MAX
    double land_speed_mps{0.5};             // LAND_SPEED
    double land_speed_high_mps{0.0};        // LAND_SPEED_HIGH; 0 uses WPNAV_SPEED_DN
    double land_alt_low_m{10.0};             // LAND_ALT_LOW
    // Adapter-only rotor-model values.  When enabled, ground motor Duty is
    // converted back to the public T/T_hover command.  An absent model keeps
    // the historical zero-thrust behavior.
    bool ground_motor_output{false};
    double motor_spin_arm{0.10};              // MOT_SPIN_ARM
    double motor_spin_min{0.15};              // MOT_SPIN_MIN
    double motor_spin_max{0.95};              // MOT_SPIN_MAX
    double motor_thrust_expo{0.65};            // MOT_THST_EXPO
    double motor_model_a_coef{0.0};           // Cq*R/K
    double motor_model_b_coef{0.0};           // K+D*R/K
    double motor_nominal_voltage{0.0};
    double motor_hover_omega{0.0};
};

/**
 * ArduPilot's 3D position control: AC_PosControl runs its z and xy controllers
 * together, which here are the altitude (AC_P_1D/AC_PID) and horizontal
 * (AC_P_2D/AC_PID_2D) stages of this adapter. The stage turns their collective
 * thrust and lean angles, with the yaw target, into the target attitude.
 */
class ApPositionControl3DBackend final : public IPositionControl3DBackend {
public:
    ApPositionControl3DBackend(
        const ApAltitudeControlBackendConfig& altitude,
        const ApHorizontalPositionControlBackendConfig& horizontal,
        const ApPositionShapingConfig& shaping = ApPositionShapingConfig{false},
        const ApFlightPhaseConfig& flight_phase = {});

    void reset() override;
    PositionControl3DOutput run_position(const PositionControl3DPositionInput& input, double dt_sec) override;
    PositionControl3DOutput run_velocity(const PositionControl3DVelocityInput& input, double dt_sec) override;
    void set_motor_limits_source(std::shared_ptr<const ApMotorThrottleLimits> source) { motor_limits_ = source; altitude_.set_motor_limits_source(std::move(source)); }
    void set_landing_status_source(std::shared_ptr<const ApLandingStatus> source) { landing_status_ = std::move(source); }
    double landing_velocity_target_up_mps() const { return landing_vel_up_mps_; }
    double landing_acceleration_target_up_mps2() const { return landing_accel_up_mps2_; }

private:
    PositionControl3DOutput run(
        const PositionControl3DState& state,
        AltitudeControlInput altitude,
        HorizontalPositionControlInput horizontal,
        const std::optional<double>& target_yaw_rad,
        const std::optional<double>& target_yaw_rate_rad_sec,
        double dt_sec);
    NormalizedVerticalThrustCommand run_altitude(
        const PositionControl3DState& state, AltitudeControlInput altitude, double dt_sec);

    // AC_PosControl's desired path (NE metres, up-positive metres): input_pos_xyz
    void shape_position_target(const PositionControl3DState& state, const Vector3D& target_ned, double dt_sec);
    PositionControl3DOutput run_takeoff(const PositionControl3DPositionInput& input, double dt_sec);
    PositionControl3DOutput run_landing(
        const PositionControl3DPositionInput& input, double dt_sec, bool pause_descent);
    void enter_phase(FlightPhase phase, const PositionControl3DState& state);
    double normalized_thrust_at_duty(double duty) const;
    double takeoff_throttle_to_normalized_thrust(double throttle) const;

    ApAltitudeControlBackend altitude_;
    ApHorizontalPositionControlBackend horizontal_;
    ApPositionShapingConfig shaping_{};
    double hover_thrust_{0.35};
    ApFlightPhaseConfig flight_phase_config_{};
    FlightPhase flight_phase_{FlightPhase::Normal};
    bool phase_started_{false};
    bool phase_dispatch_bypass_{false};
    double phase_time_sec_{0.0};
    double ground_z_ned_{0.0};
    double hold_x_ned_{0.0}, hold_y_ned_{0.0};
    double descend_yaw_rad_{0.0};
    double landed_candidate_sec_{0.0};
    bool landed_maybe_{false}, landed_{false};
    bool takeoff_land_complete_{true};
    bool takeoff_controller_initialized_{false};
    double takeoff_slew_throttle_{0.0};
    double landing_vel_up_mps_{0.0}, landing_accel_up_mps2_{0.0};
    bool landing_shaping_started_{false};
    std::shared_ptr<const ApMotorThrottleLimits> motor_limits_{};
    std::shared_ptr<const ApLandingStatus> landing_status_{};
    bool shaping_started_{false};
    double pos_ne_[2]{0.0, 0.0}, vel_ne_[2]{0.0, 0.0}, accel_ne_[2]{0.0, 0.0};
    double pos_up_{0.0}, vel_up_{0.0}, accel_up_{0.0};
};

}  // namespace hakoniwa::drone::control_adapter
