// SPDX-License-Identifier: GPL-3.0-or-later

#include "hakoniwa/drone/control_adapter/ap_flight_supervisor.hpp"

#include <Filter/LowPassFilter.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

namespace hakoniwa::drone::control_adapter {

void ApFlightSupervisorConfig::validate() const
{
    if (!std::isfinite(ekf_threshold)) {
        throw std::invalid_argument("FS_EKF_THRESH must be finite");
    }
    if (ekf_action != 1 && ekf_action != 2 && ekf_action != 3) {
        throw std::invalid_argument("FS_EKF_ACTION must be 1, 2 or 3");
    }
    if (!std::isfinite(ekf_filter_hz) || ekf_filter_hz < 0.0) {
        throw std::invalid_argument("FS_EKF_FILT must be finite and nonnegative");
    }
    if (radio_action != 0 && radio_action != 1 && radio_action != 3 && radio_action != 7) {
        throw std::invalid_argument("FS_THR_ENABLE must be 0, 1, 3 or 7");
    }
    if (!(radio_timeout_sec >= 0.5 && radio_timeout_sec <= 10.0)) {
        throw std::invalid_argument("RC_FS_TIMEOUT must be 0.5 to 10 seconds");
    }
    if (failsafe_options != std::trunc(failsafe_options) ||
        !(failsafe_options >= std::numeric_limits<std::int32_t>::min() &&
          failsafe_options <= std::numeric_limits<std::uint32_t>::max())) {
        throw std::invalid_argument("FS_OPTIONS must be a 32-bit integer bitmask");
    }
}

struct ApFlightSupervisor::State {
    enum class Mode { Guided, Loiter, AltHold, Land, Rtl, Brake };

    State(const ApFlightSupervisorConfig& config,
          std::shared_ptr<ApEkfStatus> ekf_status,
          std::shared_ptr<ApLandingStatus> landing_status)
        : config(config), ekf(std::move(ekf_status)), landing(std::move(landing_status)),
          radio_timeout_ms(static_cast<std::uint32_t>(static_cast<float>(config.radio_timeout_sec) * 1000.0f)),
          failsafe_options(static_cast<std::uint32_t>(static_cast<std::int64_t>(config.failsafe_options)))
    {
        const float cutoff = static_cast<float>(std::min(
            config.ekf_filter_hz, static_cast<double>(std::numeric_limits<float>::max())));
        for (auto* filter : {&position_filter, &velocity_filter, &height_filter}) {
            filter->set_cutoff_frequency(cutoff);
            filter->reset();
        }
    }

    static Mode requested_mode(RequestedFlightMode requested)
    {
        return requested == RequestedFlightMode::ManualPosition ? Mode::Loiter : Mode::Guided;
    }

    static bool requires_position(Mode mode)
    {
        return mode != Mode::AltHold && mode != Mode::Land;
    }

    bool has_position(bool armed) const
    {
        // Copter has no relative aiding here and accepts predicted absolute position when disarmed.
        return ekf->usable && (armed ? ekf->horiz_pos_abs && !ekf->const_pos_mode
                                    : ekf->horiz_pos_abs || ekf->pred_horiz_pos_abs);
    }

    bool position_ok(bool armed) const
    {
        return !ekf_failsafe && has_position(armed);
    }

    bool set_mode(Mode next, FlightModeReason reason, const FlightSupervisorInput& input)
    {
        if (next != mode) {
            if (input.armed && requires_position(next) && !position_ok(input.armed)) {
                return false;
            }
            if (next == Mode::Land) {
                land_control_position = position_ok(input.armed);
                land_start_usec = input.time_usec;
                land_pause = false;
            }
            mode = next;
        }
        mode_reason = reason;
        return true;
    }

    void land_with_pause(FlightModeReason reason, const FlightSupervisorInput& input)
    {
        set_mode(Mode::Land, reason, input);
        land_pause = true;
    }

    bool ekf_over_threshold(std::uint64_t now_usec)
    {
        if (!ekf->variances_valid) {
            return false;
        }
        const float dt = (now_usec - last_variance_usec) * 1.0e-6f;
        const float position = position_filter.apply(ekf->position_variance, dt);
        const float velocity = velocity_filter.apply(ekf->velocity_variance, dt);
        height_filter.apply(ekf->height_variance, dt);
        last_variance_usec = now_usec;

        // Copter compares the raw maximum magnetic variance against the filtered position and velocity.
        if (config.ekf_threshold > std::numeric_limits<float>::max()) {
            return false;
        }
        const float threshold = static_cast<float>(config.ekf_threshold);
        const auto& mag = ekf->magnetic_variance;
        const float magnetic = std::fmax(std::fmax(mag[0], mag[1]), mag[2]);
        unsigned over = magnetic >= threshold ? 1 : 0;
        if (velocity >= 2.0f * threshold) {
            over += 2;
        } else if (velocity >= threshold) {
            ++over;
        }
        return (position >= threshold && over >= 1) || over >= 2;
    }

    void failsafe_ekf_event(const FlightSupervisorInput& input)
    {
        ekf_failsafe = true;
        ekf_reason = has_position(input.armed) ? FlightModeReason::EstimateInconsistent
                                              : FlightModeReason::PositionInvalid;
        if (!input.armed || disarm_requested) {
            return;
        }
        if (mode == Mode::Land && land_control_position) {
            land_control_position = false;
            mode_reason = ekf_reason;
            return;
        }
        if (!requires_position(mode) && config.ekf_action != 3) {
            return;
        }
        if (config.ekf_action == 2 && !radio_failsafe && set_mode(Mode::AltHold, ekf_reason, input)) {
            return;
        }
        land_with_pause(ekf_reason, input);
    }

    void ekf_check(const FlightSupervisorInput& input)
    {
        if (!ekf->origin_set) {
            return;
        }
        if (config.ekf_threshold <= 0.0) {
            return;
        }

        const bool over = ekf_over_threshold(input.time_usec);
        const bool passed = !over && has_position(input.armed);
        ekf_has_ever_passed |= passed;
        if (!ekf_has_ever_passed) {
            return;
        }
        if (passed) {
            if (ekf_fail_count > 0 && --ekf_fail_count == 0) {
                ekf_failsafe = false;
            }
        } else if (!ekf_failsafe) {
            ++ekf_fail_count;
            if (ekf_fail_count == 8 && over && ekf->usable) {
                ekf->yaw_reset_requested = true;
            }
            // There is no alternate lane to switch to with one EKF core.
            if (ekf_fail_count == 10) {
                failsafe_ekf_event(input);
            }
        }
    }

    void failsafe_radio_on_event(const FlightSupervisorInput& input)
    {
        constexpr auto reason = FlightModeReason::ManualControlLost;
        constexpr std::uint32_t continue_guided = 1u << 2;
        constexpr std::uint32_t continue_landing = 1u << 3;
        if (!input.armed || disarm_requested) {
            return;
        }
        if (!input.in_air) {
            disarm_requested = true;
        } else if (mode == Mode::Land && (failsafe_options & continue_landing)) {
            land_with_pause(reason, input);
        } else if (mode == Mode::Guided && (failsafe_options & continue_guided)) {
            return;
        } else if (config.radio_action == 3 ||
                   !set_mode(config.radio_action == 7 ? Mode::Brake : Mode::Rtl, reason, input)) {
            land_with_pause(reason, input);
        }
    }

    void read_radio(const FlightSupervisorInput& input)
    {
        const auto now_ms = input.time_usec / 1000;
        if (!last_radio_ms || input.manual_control_available) {
            last_radio_ms = now_ms;
        }
        if (input.manual_control_available) {
            radio_seen = true;
            radio_failsafe = false;
        } else if (config.radio_action != 0 && !radio_failsafe && (input.armed || radio_seen) &&
                   now_ms - *last_radio_ms >= radio_timeout_ms) {
            radio_failsafe = true;
            failsafe_radio_on_event(input);
        }
    }

    FlightSupervisorOutput output() const
    {
        if (disarm_requested) {
            return {ActiveFlightMode::Terminate, FlightModeReason::ManualControlLost, false, "DISARM"};
        }
        switch (mode) {
        case Mode::Guided:
        case Mode::Loiter:
            if (ekf_failsafe || radio_failsafe) {
                return {ActiveFlightMode::Normal,
                        ekf_failsafe ? ekf_reason : FlightModeReason::ManualControlLost,
                        true, mode == Mode::Guided ? "GUIDED" : "LOITER"};
            }
            return {ActiveFlightMode::Normal, mode_reason, false, mode == Mode::Guided ? "GUIDED" : "LOITER"};
        case Mode::AltHold:
            return {ActiveFlightMode::ManualFallback, mode_reason, false, "ALT_HOLD"};
        case Mode::Land:
            return {land_control_position ? ActiveFlightMode::Land : ActiveFlightMode::Descend,
                    mode_reason, false, "LAND"};
        case Mode::Rtl:
            return {ActiveFlightMode::ReturnHome, mode_reason, false, "RTL"};
        case Mode::Brake:
            return {ActiveFlightMode::Hold, mode_reason, false, "BRAKE"};
        }
        throw std::logic_error("invalid ArduPilot supervisor mode");
    }

    FlightSupervisorOutput update(const FlightSupervisorInput& input)
    {
        constexpr std::uint64_t ekf_period_usec = 100'000;
        constexpr std::uint64_t land_delay_usec = 4'000'000;
        if (last_update_usec && input.time_usec < *last_update_usec) {
            throw std::invalid_argument("flight supervisor time_usec went backwards");
        }
        const Mode requested = requested_mode(input.requested_mode);
        if (!last_update_usec) {
            mode = requested;
            last_request = requested;
        } else if (!input.armed) {
            disarm_requested = false;
            set_mode(requested, FlightModeReason::None, input);
        }
        last_update_usec = input.time_usec;

        read_radio(input);
        if (input.armed && !disarm_requested && requested != last_request) {
            set_mode(requested, FlightModeReason::None, input);
        }
        last_request = requested;

        if (!ekf_check_slot_usec || input.time_usec - *ekf_check_slot_usec >= ekf_period_usec) {
            // Keep the 10 Hz schedule anchored and take at most one reading per call.
            const auto elapsed = input.time_usec - ekf_check_slot_usec.value_or(input.time_usec);
            ekf_check_slot_usec = input.time_usec - elapsed % ekf_period_usec;
            ekf_check(input);
        }

        landing->pause_descent = mode == Mode::Land && land_pause && !disarm_requested &&
                                 input.time_usec - land_start_usec < land_delay_usec;
        return output();
    }

    const ApFlightSupervisorConfig config;
    const std::shared_ptr<ApEkfStatus> ekf;
    const std::shared_ptr<ApLandingStatus> landing;
    const std::uint32_t radio_timeout_ms;
    const std::uint32_t failsafe_options;
    LowPassFilterFloat position_filter;
    LowPassFilterFloat velocity_filter;
    LowPassFilterFloat height_filter;
    std::optional<std::uint64_t> last_update_usec;
    std::optional<std::uint64_t> ekf_check_slot_usec;
    std::optional<std::uint64_t> last_radio_ms;
    std::uint64_t last_variance_usec{0};
    std::uint64_t land_start_usec{0};
    Mode mode{Mode::Guided};
    Mode last_request{Mode::Guided};
    FlightModeReason mode_reason{FlightModeReason::None};
    FlightModeReason ekf_reason{FlightModeReason::None};
    unsigned ekf_fail_count{0};
    bool ekf_has_ever_passed{false};
    bool ekf_failsafe{false};
    bool radio_seen{false};
    bool radio_failsafe{false};
    bool land_control_position{false};
    bool land_pause{false};
    bool disarm_requested{false};
};

ApFlightSupervisor::ApFlightSupervisor(const ApFlightSupervisorConfig& config,
                                       std::shared_ptr<ApEkfStatus> ekf_status,
                                       std::shared_ptr<ApLandingStatus> landing_status)
{
    config.validate();
    if (!ekf_status || !landing_status) {
        throw std::invalid_argument("flight supervisor requires EKF and landing status");
    }
    state_ = std::make_unique<State>(config, std::move(ekf_status), std::move(landing_status));
}

ApFlightSupervisor::~ApFlightSupervisor()
{
    state_->landing->pause_descent = false;
}

void ApFlightSupervisor::reset()
{
    state_ = std::make_unique<State>(state_->config, state_->ekf, state_->landing);
    state_->ekf->yaw_reset_requested = false;
    state_->landing->pause_descent = false;
}

FlightSupervisorOutput ApFlightSupervisor::update(const FlightSupervisorInput& input)
{
    return state_->update(input);
}

}  // namespace hakoniwa::drone::control_adapter
