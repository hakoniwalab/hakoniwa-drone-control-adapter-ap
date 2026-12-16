// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <array>
#include <memory>

#include "hakoniwa/drone/control_adapter/flight_supervisor.hpp"

namespace hakoniwa::drone::control_adapter {

struct ApFlightSupervisorConfig {
    double ekf_threshold{0.8};        // FS_EKF_THRESH
    double ekf_action{1};             // FS_EKF_ACTION
    double ekf_filter_hz{5.0};        // FS_EKF_FILT
    double radio_action{1};           // FS_THR_ENABLE
    double radio_timeout_sec{1.0};   // RC_FS_TIMEOUT
    double failsafe_options{16};      // FS_OPTIONS

    void validate() const;
};

struct ApEkfStatus {
    bool origin_set{false};
    bool usable{false};
    bool horiz_pos_abs{false};
    bool pred_horiz_pos_abs{false};
    bool const_pos_mode{false};
    bool variances_valid{false};
    float velocity_variance{0.0f};
    float position_variance{0.0f};
    float height_variance{0.0f};
    std::array<float, 3> magnetic_variance{};
    bool yaw_reset_requested{false};
};

struct ApLandingStatus {
    bool pause_descent{false};
};

/**
 * ArduCopter 4.6.3 EKF and radio failsafe decisions for GUIDED and LOITER.
 * The caller owns the flight targets, touchdown and disarm.
 *
 * Outside this implementation: battery, ground station, terrain, crash check,
 * vibration compensation and thrust loss. Motor telemetry is unused:
 * Copter::thrust_loss_check uses throttle, attitude and descent. The interface has no caller-owned
 * landing state, so an EKF failsafe during such a landing still gets the pause.
 * Radio recovery uses the first available input instead of three good frames.
 * Dead reckoning requires wind-relative aiding from airspeed or drag fusion,
 * both disabled in this adapter.
 */
class ApFlightSupervisor final : public IFlightSupervisor {
public:
    ApFlightSupervisor(const ApFlightSupervisorConfig& config,
                       std::shared_ptr<ApEkfStatus> ekf_status,
                       std::shared_ptr<ApLandingStatus> landing_status);
    ~ApFlightSupervisor() override;

    void reset() override;
    FlightSupervisorOutput update(const FlightSupervisorInput& input) override;

private:
    struct State;
    std::unique_ptr<State> state_;
};

}  // namespace hakoniwa::drone::control_adapter
