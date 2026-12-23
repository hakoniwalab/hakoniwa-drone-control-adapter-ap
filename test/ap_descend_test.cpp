// SPDX-License-Identifier: GPL-3.0-or-later

#include "hakoniwa/drone/control_adapter/ap_flight_supervisor.hpp"
#include "hakoniwa/drone/control_adapter/ap_position_control_3d_backend.hpp"
#include "../plugin/ap_sensor_filters.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>

using namespace hakoniwa::drone::control_adapter;

namespace {

constexpr double dt = 0.01;
constexpr double initial_yaw = 0.7;

void require(bool condition, const char* message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

bool same_bits(double a, double b)
{
    return std::memcmp(&a, &b, sizeof(a)) == 0;
}

void require_identical(const PositionControl3DOutput& a, const PositionControl3DOutput& b)
{
    require(same_bits(a.thrust.body_z, b.thrust.body_z) &&
            same_bits(a.target_attitude.w, b.target_attitude.w) &&
            same_bits(a.target_attitude.x, b.target_attitude.x) &&
            same_bits(a.target_attitude.y, b.target_attitude.y) &&
            same_bits(a.target_attitude.z, b.target_attitude.z) &&
            a.target_yaw_rate_rad_sec && b.target_yaw_rate_rad_sec &&
            same_bits(*a.target_yaw_rate_rad_sec, *b.target_yaw_rate_rad_sec) &&
            !a.debug_thrust_sp && !b.debug_thrust_sp, "expected bit-identical position outputs");
}

struct VerticalPlant {
    double z{-7.5};
    double vz{0.0};
    double az{0.0};

    void sample(PositionControl3DPositionInput& input) const
    {
        input.state.position.z = z;
        input.state.velocity.z = vz;
        input.state.acceleration.z = az;
    }

    void step(double thrust_body_z)
    {
        az = 9.80665 * (1.0 + thrust_body_z) - 0.3 * vz;
        vz += az * dt;
        z += vz * dt;
        if (z >= 0.0) {
            z = vz = az = 0.0;
        }
    }
};

void descend_to_touchdown()
{
    ArdupilotControllerConfig config{};
    auto& phase = config.flight_phase;
    phase.landing_profile = false;
    phase.ground_motor_output = true;
    phase.motor_model_b_coef = 1.0;
    phase.motor_nominal_voltage = 10.0;
    phase.motor_hover_omega = 5.0;
    const double idle_omega = phase.motor_spin_arm * phase.motor_nominal_voltage / phase.motor_model_b_coef;
    const double idle_thrust = -(idle_omega * idle_omega) / (phase.motor_hover_omega * phase.motor_hover_omega);
    config.sensor_filter.accel_cutoff_hz = 20.0;
    config.position_shaping.enabled = true;
    plugin_filters::FilteredPositionControl3D finite(config), missing(config);

    VerticalPlant plant;
    PositionControl3DPositionInput input{};
    input.flight_phase = FlightPhase::Descend;
    input.target_position = {42.0, -16.0, -30.0};
    input.target_yaw_rad = -2.0;
    input.target_yaw_rate_rad_sec = 1.5;
    input.state.yaw_rad = initial_yaw;
    input.state.position.x = 100.0;
    input.state.position.y = -100.0;
    input.state.velocity.x = 20.0;
    input.state.velocity.y = -40.0;
    input.state.acceleration.x = 15.0;
    input.state.acceleration.y = -20.0;
    const double nan = std::numeric_limits<double>::quiet_NaN();

    double settled_speed = 0.0;
    double idle_time = 0.0;
    int idle_steps = 0;
    AttitudeQuaternion heading{};
    for (int step = 0; step < 2400; ++step) {
        plant.sample(input);
        auto unavailable = input;
        unavailable.state.position.x = unavailable.state.position.y = nan;
        unavailable.state.velocity.x = unavailable.state.velocity.y = nan;
        unavailable.state.acceleration.x = unavailable.state.acceleration.y = nan;
        unavailable.target_position = {nan, nan, nan};
        unavailable.feedforward_velocity = unavailable.feedforward_acceleration = Vector3D{nan, nan, nan};
        unavailable.target_yaw_rad = unavailable.target_yaw_rate_rad_sec = nan;

        const auto output = finite.run_position(input, dt);
        require_identical(output, missing.run_position(unavailable, dt));
        if (step == 0) {
            heading = output.target_attitude;
            require(std::abs(heading.w - std::cos(initial_yaw / 2.0)) < 1.0e-12 &&
                    std::abs(heading.z - std::sin(initial_yaw / 2.0)) < 1.0e-12,
                    "Descend should capture the measured heading on entry");
        }
        require(std::isfinite(output.thrust.body_z) && output.target_attitude.x == 0.0 &&
                output.target_attitude.y == 0.0 && same_bits(output.target_attitude.w, heading.w) &&
                same_bits(output.target_attitude.z, heading.z) && output.target_yaw_rate_rad_sec == 0.0,
                "Descend should hold its entry heading and command level attitude");
        if (step == 350) {
            settled_speed = plant.vz;
            require(-plant.z < phase.land_alt_low_m && plant.z < 0.0 &&
                    std::abs(settled_speed - phase.land_speed_mps) < 0.03, "descent should settle at LAND_SPEED");
        }
        input.state.yaw_rad += 0.001;
        idle_steps = plant.z == 0.0 && same_bits(output.thrust.body_z, idle_thrust) ? idle_steps + 1 : 0;
        if (idle_steps == 1) {
            idle_time = step * dt;
        }
        if (idle_steps == 100) {
            break;
        }
        plant.step(output.thrust.body_z);
    }
    require(idle_steps == 100, "touchdown should switch to sustained motor idle");
    std::cout << "Settled descent speed: " << settled_speed << " m/s; touchdown idle at " << idle_time << " s\n";

    input = {};
    input.state.position = {11.0, -2.0, -0.4};
    input.target_position = {13.0, -2.0, -1.0};
    input.target_yaw_rate_rad_sec = 0.0;
    plugin_filters::FilteredPositionControl3D fresh(config);
    for (int step = 0; step < 30; ++step) {
        const auto resumed = missing.run_position(input, dt);
        require_identical(resumed, fresh.run_position(input, dt));
        require(std::isfinite(resumed.target_attitude.y) && std::isfinite(resumed.thrust.body_z),
                "Normal should restart with finite control after Descend");
    }
    require(missing.run_position(input, dt).target_attitude.y < 0.0, "Normal should track the horizontal target");
}

void supervisor_pause(FlightPhase phase, bool landing_profile)
{
    ApFlightPhaseConfig profiles{};
    profiles.landing_profile = landing_profile;
    ApPositionControl3DBackend position({}, {}, {}, profiles);
    const auto ekf = std::make_shared<ApEkfStatus>();
    ekf->origin_set = ekf->usable = true;
    ekf->horiz_pos_abs = phase == FlightPhase::Landing;
    const auto landing = std::make_shared<ApLandingStatus>();
    ApFlightSupervisorConfig config{};
    config.radio_action = 3;
    ApFlightSupervisor supervisor(config, ekf, landing);
    position.set_landing_status_source(landing);

    FlightSupervisorInput status{};
    status.armed = status.in_air = true;
    supervisor.update(status);
    status.manual_control_available = false;
    VerticalPlant plant;
    const double starting_z = plant.z;
    double max_pause_drift = 0.0;
    PositionControl3DPositionInput input{};
    input.flight_phase = phase;
    for (int step = 0; step < 600; ++step) {
        status.time_usec = 1'000'000 + step * 10'000;
        const auto decision = supervisor.update(status);
        require(decision.active_mode == (phase == FlightPhase::Descend ? ActiveFlightMode::Descend : ActiveFlightMode::Land),
                "radio failsafe should select the expected LAND mode");
        require(landing->pause_descent == (step < 400), "the supervisor pause should last four seconds");
        plant.sample(input);
        plant.step(position.run_position(input, dt).thrust.body_z);
        if (landing->pause_descent) {
            max_pause_drift = std::max(max_pause_drift, std::abs(plant.z - starting_z));
        }
    }
    require(max_pause_drift <= 0.5 && plant.z - starting_z > 0.5, "LAND should hold altitude and then descend");
    std::cout << (phase == FlightPhase::Descend ? "Descend" : "Landing") << " pause drift: " << max_pause_drift
              << " m; landing_profile=" << landing_profile << '\n';
}

void landing_to_descend_keeps_vertical_control()
{
    ApPositionControl3DBackend continuing({}, {}), switching({}, {});
    PositionControl3DPositionInput input{};
    input.flight_phase = FlightPhase::Landing;
    VerticalPlant plant;
    double previous_thrust = 0.0;
    for (int step = 0; step < 25; ++step) {
        plant.sample(input);
        previous_thrust = continuing.run_position(input, dt).thrust.body_z;
        require(same_bits(previous_thrust, switching.run_position(input, dt).thrust.body_z), "LAND warmup");
        plant.step(previous_thrust);
    }
    plant.sample(input);
    const double next_thrust = continuing.run_position(input, dt).thrust.body_z;
    input.flight_phase = FlightPhase::Descend;
    const double switched_thrust = switching.run_position(input, dt).thrust.body_z;
    const double normal_step = std::abs(next_thrust - previous_thrust);
    const double transition_step = std::abs(switched_thrust - previous_thrust);
    std::cout << std::setprecision(9) << "Landing to Descend thrust step: " << transition_step
              << "; continued Landing step: " << normal_step << " (T/T_hover)\n";
    require(normal_step > 0.0 && transition_step <= normal_step && same_bits(switched_thrust, next_thrust),
            "switching to Descend should preserve vertical controller output");
    require(same_bits(continuing.landing_velocity_target_up_mps(), switching.landing_velocity_target_up_mps()) &&
            same_bits(continuing.landing_acceleration_target_up_mps2(), switching.landing_acceleration_target_up_mps2()),
            "switching to Descend should preserve the shaped vertical path");
}

}  // namespace

int main()
{
    descend_to_touchdown();
    supervisor_pause(FlightPhase::Descend, false);
    supervisor_pause(FlightPhase::Landing, true);
    supervisor_pause(FlightPhase::Landing, false);
    landing_to_descend_keeps_vertical_control();
    std::cout << "ap_descend_test: PASS\n";
}
