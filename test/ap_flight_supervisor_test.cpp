// SPDX-License-Identifier: GPL-3.0-or-later

#include "hakoniwa/drone/control_adapter/ap_flight_supervisor.hpp"
#include "hakoniwa/drone/control_adapter/ardupilot_controller_config_loader.hpp"

#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>

using namespace hakoniwa::drone::control_adapter;

namespace {

void require(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << "ap_flight_supervisor_test: " << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}

void expect(const FlightSupervisorOutput& output, ActiveFlightMode mode,
            const char* name, FlightModeReason reason = FlightModeReason::None, bool warning = false)
{
    if (output.active_mode != mode || output.reason != reason || output.warning != warning ||
        std::strcmp(output.native_mode, name) != 0) {
        std::cerr << "Expected " << name << '/' << static_cast<int>(mode) << '/'
                  << static_cast<int>(reason) << '/' << warning << ", got "
                  << output.native_mode << '/' << static_cast<int>(output.active_mode) << '/'
                  << static_cast<int>(output.reason) << '/' << output.warning << '\n';
        std::exit(EXIT_FAILURE);
    }
}

template<class Action>
void expect_invalid(Action action, const char* parameter)
{
    try {
        action();
    } catch (const std::invalid_argument& error) {
        require(std::strstr(error.what(), parameter) != nullptr, error.what());
        return;
    }
    require(false, parameter);
}

struct Vehicle {
    std::shared_ptr<ApEkfStatus> status{std::make_shared<ApEkfStatus>()};
    std::shared_ptr<ApLandingStatus> landing{std::make_shared<ApLandingStatus>()};
    FlightSupervisorInput input{};
    FlightSupervisorOutput output{};
    ApFlightSupervisor supervisor;

    explicit Vehicle(const ApFlightSupervisorConfig& config = {},
                     RequestedFlightMode requested = RequestedFlightMode::Automatic,
                     bool ready = true)
        : supervisor(config, status, landing)
    {
        status->origin_set = ready;
        status->usable = true;
        status->horiz_pos_abs = ready;
        status->variances_valid = true;
        input.armed = true;
        input.in_air = true;
        input.requested_mode = requested;
        step(0);
    }

    void step(std::uint64_t usec = 100'000)
    {
        input.time_usec += usec;
        output = supervisor.update(input);
    }

    void checks(unsigned count)
    {
        for (unsigned i = 0; i < count; ++i) {
            step();
        }
    }
};

void healthy_and_lost_position()
{
    Vehicle guided;
    Vehicle loiter({}, RequestedFlightMode::ManualPosition);
    guided.checks(15);
    loiter.checks(15);
    expect(guided.output, ActiveFlightMode::Normal, "GUIDED");
    expect(loiter.output, ActiveFlightMode::Normal, "LOITER");

    guided.status->horiz_pos_abs = false;
    guided.checks(9);
    expect(guided.output, ActiveFlightMode::Normal, "GUIDED");
    require(!guided.status->yaw_reset_requested, "position loss alone does not request a yaw reset");
    guided.step();
    expect(guided.output, ActiveFlightMode::Descend, "LAND", FlightModeReason::PositionInvalid);
    require(guided.landing->pause_descent, "EKF failsafe starts the landing pause");
    loiter.step();
    expect(loiter.output, ActiveFlightMode::Normal, "LOITER");
    require(!loiter.landing->pause_descent && !loiter.status->yaw_reset_requested,
            "another supervisor's failsafe does not affect this vehicle");
}

void startup_and_filter_status()
{
    Vehicle vehicle({}, RequestedFlightMode::Automatic, false);
    vehicle.status->horiz_pos_abs = true;
    vehicle.checks(12);
    vehicle.status->origin_set = true;
    vehicle.status->horiz_pos_abs = false;
    vehicle.checks(12);
    expect(vehicle.output, ActiveFlightMode::Normal, "GUIDED");
    vehicle.status->horiz_pos_abs = true;
    vehicle.step();
    vehicle.status->const_pos_mode = true;
    vehicle.checks(10);
    expect(vehicle.output, ActiveFlightMode::Descend, "LAND", FlightModeReason::PositionInvalid);

    Vehicle fault;
    fault.status->usable = false;
    fault.checks(10);
    expect(fault.output, ActiveFlightMode::Descend, "LAND", FlightModeReason::PositionInvalid);

    Vehicle predicted({}, RequestedFlightMode::Automatic, false);
    predicted.input.armed = false;
    predicted.status->origin_set = true;
    predicted.status->pred_horiz_pos_abs = true;
    predicted.step();
    predicted.input.armed = true;
    predicted.checks(10);
    expect(predicted.output, ActiveFlightMode::Descend, "LAND", FlightModeReason::PositionInvalid);
}

void variance_thresholds()
{
    constexpr float threshold = 0.8f;
    const float below = std::nextafter(threshold, 0.0f);
    const float below_twice = std::nextafter(2.0f * threshold, 0.0f);
    struct Variances {
        float magnetic;
        float position;
        float velocity;
        bool fails;
    };
    const Variances cases[]{
        {below, 0, 0, false}, {threshold, 0, 0, false},
        {0, below, 0, false}, {0, threshold, 0, false},
        {0, 0, threshold, false},
        {below, threshold, 0, false}, {threshold, below, 0, false},
        {threshold, threshold, 0, true},
        {below, 0, threshold, false}, {threshold, 0, below, false},
        {threshold, 0, threshold, true},
        {0, threshold, below, false}, {0, threshold, threshold, true},
        {0, 0, below_twice, false}, {0, 0, 2.0f * threshold, true},
    };
    for (const auto& values : cases) {
        Vehicle vehicle;
        vehicle.status->magnetic_variance = {0.0f, values.magnetic, 0.0f};
        vehicle.status->position_variance = values.position;
        vehicle.status->velocity_variance = values.velocity;
        vehicle.status->height_variance = 10.0f;
        vehicle.checks(40);
        if (values.fails) {
            expect(vehicle.output, ActiveFlightMode::Descend, "LAND", FlightModeReason::EstimateInconsistent);
            require(vehicle.status->yaw_reset_requested, "persistent high variance requests yaw reset");
        } else {
            expect(vehicle.output, ActiveFlightMode::Normal, "GUIDED");
            require(!vehicle.status->yaw_reset_requested, "below the threshold does not request yaw reset");
        }
    }

    Vehicle filtered;
    filtered.status->position_variance = 1.0f;
    filtered.status->magnetic_variance = {0.0f, 0.0f, threshold};
    filtered.checks(8);
    require(!filtered.status->yaw_reset_requested, "the variance filter delays the first failing check");
    filtered.step();
    require(filtered.status->yaw_reset_requested, "yaw reset on the eighth failing check");
    expect(filtered.output, ActiveFlightMode::Normal, "GUIDED");
    filtered.step();
    expect(filtered.output, ActiveFlightMode::Normal, "GUIDED");
    filtered.step();
    expect(filtered.output, ActiveFlightMode::Descend, "LAND", FlightModeReason::EstimateInconsistent);

    Vehicle invalid;
    invalid.status->variances_valid = false;
    invalid.status->velocity_variance = 5.0f;
    invalid.checks(30);
    expect(invalid.output, ActiveFlightMode::Normal, "GUIDED");
}

void counting_and_recovery()
{
    Vehicle vehicle;
    vehicle.status->horiz_pos_abs = false;
    vehicle.checks(9);
    vehicle.status->horiz_pos_abs = true;
    vehicle.checks(9);
    expect(vehicle.output, ActiveFlightMode::Normal, "GUIDED");
    vehicle.status->horiz_pos_abs = false;
    vehicle.checks(9);
    expect(vehicle.output, ActiveFlightMode::Normal, "GUIDED");
    vehicle.step();
    expect(vehicle.output, ActiveFlightMode::Descend, "LAND", FlightModeReason::PositionInvalid);

    vehicle.input.requested_mode = RequestedFlightMode::ManualPosition;
    vehicle.step(0);
    expect(vehicle.output, ActiveFlightMode::Descend, "LAND", FlightModeReason::PositionInvalid);
    vehicle.status->horiz_pos_abs = true;
    vehicle.checks(8);
    vehicle.input.requested_mode = RequestedFlightMode::Automatic;
    vehicle.step();
    expect(vehicle.output, ActiveFlightMode::Descend, "LAND", FlightModeReason::PositionInvalid);
    vehicle.step();
    expect(vehicle.output, ActiveFlightMode::Descend, "LAND", FlightModeReason::PositionInvalid);
    vehicle.input.requested_mode = RequestedFlightMode::ManualPosition;
    vehicle.step(0);
    expect(vehicle.output, ActiveFlightMode::Normal, "LOITER");
    require(!vehicle.landing->pause_descent, "leaving LAND clears the shared pause");

    vehicle.status->horiz_pos_abs = false;
    vehicle.checks(10);
    vehicle.input.armed = false;
    vehicle.step(0);
    expect(vehicle.output, ActiveFlightMode::Normal, "LOITER", FlightModeReason::PositionInvalid, true);
    vehicle.supervisor.reset();
    require(!vehicle.landing->pause_descent, "reset clears the shared pause");
    vehicle.input.time_usec = 0;
    vehicle.step(0);
    expect(vehicle.output, ActiveFlightMode::Normal, "LOITER");
}

void radio_and_landing_pause()
{
    const std::array actions{0, 1, 3, 7};
    const std::array modes{ActiveFlightMode::Normal, ActiveFlightMode::ReturnHome,
                           ActiveFlightMode::Land, ActiveFlightMode::Hold};
    const std::array names{"GUIDED", "RTL", "LAND", "BRAKE"};
    for (std::size_t i = 0; i < actions.size(); ++i) {
        ApFlightSupervisorConfig config;
        config.radio_action = actions[i];
        Vehicle vehicle(config);
        vehicle.input.manual_control_available = false;
        vehicle.step(999'000);
        expect(vehicle.output, ActiveFlightMode::Normal, "GUIDED");
        vehicle.step(1'000);
        const auto reason = i == 0 ? FlightModeReason::None : FlightModeReason::ManualControlLost;
        expect(vehicle.output, modes[i], names[i], reason);
        vehicle.input.manual_control_available = true;
        vehicle.step(1'000);
        expect(vehicle.output, modes[i], names[i], reason);

        Vehicle no_position(config, RequestedFlightMode::Automatic, false);
        no_position.input.manual_control_available = false;
        no_position.step(1'000'000);
        if (i == 0) {
            expect(no_position.output, ActiveFlightMode::Normal, "GUIDED");
        } else {
            expect(no_position.output, ActiveFlightMode::Descend, "LAND", reason);
            require(no_position.landing->pause_descent, "radio Land fallback starts the pause");
        }
    }

    Vehicle ground;
    ground.input.in_air = false;
    ground.input.manual_control_available = false;
    ground.step(1'000'000);
    expect(ground.output, ActiveFlightMode::Terminate, "DISARM", FlightModeReason::ManualControlLost);
    ground.input.manual_control_available = true;
    ground.input.requested_mode = RequestedFlightMode::ManualPosition;
    ground.step();
    expect(ground.output, ActiveFlightMode::Terminate, "DISARM", FlightModeReason::ManualControlLost);
    ground.input.armed = false;
    ground.step();
    expect(ground.output, ActiveFlightMode::Normal, "LOITER");

    ApFlightSupervisorConfig config;
    config.failsafe_options = 4;
    Vehicle guided(config, RequestedFlightMode::Automatic, false);
    guided.input.manual_control_available = false;
    guided.step(1'000'000);
    expect(guided.output, ActiveFlightMode::Normal, "GUIDED", FlightModeReason::ManualControlLost, true);
    guided.input.manual_control_available = true;
    guided.step(1'000);
    expect(guided.output, ActiveFlightMode::Normal, "GUIDED");
    Vehicle loiter(config, RequestedFlightMode::ManualPosition);
    loiter.input.manual_control_available = false;
    loiter.step(1'000'000);
    expect(loiter.output, ActiveFlightMode::ReturnHome, "RTL", FlightModeReason::ManualControlLost);

    config.radio_action = 3;
    config.failsafe_options = 0;
    Vehicle landing(config);
    landing.input.manual_control_available = false;
    landing.checks(10);
    expect(landing.output, ActiveFlightMode::Land, "LAND", FlightModeReason::ManualControlLost);
    require(landing.landing->pause_descent, "radio LAND starts the pause");
    landing.status->horiz_pos_abs = false;
    landing.checks(10);
    expect(landing.output, ActiveFlightMode::Descend, "LAND", FlightModeReason::PositionInvalid);
    landing.step(2'999'999);
    require(landing.landing->pause_descent, "pause still active just before four seconds");
    landing.step(1);
    require(!landing.landing->pause_descent, "position loss did not restart the pause");
    landing.step();
    expect(landing.output, ActiveFlightMode::Descend, "LAND", FlightModeReason::PositionInvalid);

    config.failsafe_options = 8;
    config.radio_action = 7;
    Vehicle continue_landing(config);
    continue_landing.status->horiz_pos_abs = false;
    continue_landing.checks(10);
    continue_landing.status->horiz_pos_abs = true;
    continue_landing.checks(10);
    continue_landing.input.manual_control_available = false;
    continue_landing.checks(10);
    expect(continue_landing.output, ActiveFlightMode::Descend, "LAND", FlightModeReason::ManualControlLost);
    continue_landing.checks(20);
    require(!continue_landing.landing->pause_descent, "continue landing retains the original LAND entry time");
}

void ekf_actions_and_call_rates()
{
    ApFlightSupervisorConfig config;
    config.ekf_action = 2;
    Vehicle fallback(config);
    fallback.status->horiz_pos_abs = false;
    fallback.checks(10);
    expect(fallback.output, ActiveFlightMode::ManualFallback, "ALT_HOLD", FlightModeReason::PositionInvalid);
    config.failsafe_options = 4;
    Vehicle radio_failed(config);
    radio_failed.input.manual_control_available = false;
    radio_failed.status->horiz_pos_abs = false;
    radio_failed.checks(10);
    expect(radio_failed.output, ActiveFlightMode::Descend, "LAND", FlightModeReason::PositionInvalid);

    config.ekf_action = 3;
    Vehicle disarmed(config);
    disarmed.input.armed = false;
    disarmed.status->horiz_pos_abs = false;
    disarmed.checks(10);
    expect(disarmed.output, ActiveFlightMode::Normal, "GUIDED", FlightModeReason::PositionInvalid, true);
    Vehicle land(config);
    land.status->horiz_pos_abs = false;
    land.checks(10);
    expect(land.output, ActiveFlightMode::Descend, "LAND", FlightModeReason::PositionInvalid);

    config.ekf_threshold = -1.0;
    Vehicle disabled(config);
    disabled.status->horiz_pos_abs = false;
    disabled.checks(30);
    expect(disabled.output, ActiveFlightMode::Normal, "GUIDED");

    for (unsigned rate_usec : {1'000, 3'000, 4'000, 20'000}) {
        Vehicle paced;
        while (paced.input.time_usec < 1'050'000) {
            paced.step(rate_usec);
        }
        paced.status->horiz_pos_abs = false;
        while (paced.output.active_mode == ActiveFlightMode::Normal && paced.input.time_usec < 2'100'000) {
            paced.step(rate_usec);
        }
        expect(paced.output, ActiveFlightMode::Descend, "LAND", FlightModeReason::PositionInvalid);
        require(paced.input.time_usec >= 2'000'000 && paced.input.time_usec < 2'100'000,
                "call rates reach the same failure check");
    }
}

void errors_and_config(const char* config_path)
{
    Vehicle vehicle;
    vehicle.step();
    vehicle.step(0);
    --vehicle.input.time_usec;
    expect_invalid([&] { vehicle.step(0); }, "time_usec");

    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    struct BadValue {
        const char* key;
        double ApFlightSupervisorConfig::*field;
        double value;
    };
    const BadValue bad[]{
        {"FS_EKF_THRESH", &ApFlightSupervisorConfig::ekf_threshold, inf},
        {"FS_EKF_THRESH", &ApFlightSupervisorConfig::ekf_threshold, nan},
        {"FS_EKF_ACTION", &ApFlightSupervisorConfig::ekf_action, 0},
        {"FS_EKF_ACTION", &ApFlightSupervisorConfig::ekf_action, 4},
        {"FS_EKF_ACTION", &ApFlightSupervisorConfig::ekf_action, 1.5},
        {"FS_EKF_FILT", &ApFlightSupervisorConfig::ekf_filter_hz, -1},
        {"FS_EKF_FILT", &ApFlightSupervisorConfig::ekf_filter_hz, inf},
        {"FS_THR_ENABLE", &ApFlightSupervisorConfig::radio_action, 2},
        {"FS_THR_ENABLE", &ApFlightSupervisorConfig::radio_action, 4},
        {"FS_THR_ENABLE", &ApFlightSupervisorConfig::radio_action, 5},
        {"FS_THR_ENABLE", &ApFlightSupervisorConfig::radio_action, 6},
        {"FS_THR_ENABLE", &ApFlightSupervisorConfig::radio_action, -1},
        {"FS_THR_ENABLE", &ApFlightSupervisorConfig::radio_action, 1.5},
        {"FS_THR_ENABLE", &ApFlightSupervisorConfig::radio_action, 8},
        {"RC_FS_TIMEOUT", &ApFlightSupervisorConfig::radio_timeout_sec, 0.49},
        {"RC_FS_TIMEOUT", &ApFlightSupervisorConfig::radio_timeout_sec, 10.01},
        {"RC_FS_TIMEOUT", &ApFlightSupervisorConfig::radio_timeout_sec, nan},
        {"FS_OPTIONS", &ApFlightSupervisorConfig::failsafe_options, 0.5},
        {"FS_OPTIONS", &ApFlightSupervisorConfig::failsafe_options, 4'294'967'296.0},
        {"FS_OPTIONS", &ApFlightSupervisorConfig::failsafe_options, -2'147'483'649.0},
        {"FS_OPTIONS", &ApFlightSupervisorConfig::failsafe_options, nan},
    };
    for (const auto& entry : bad) {
        ApFlightSupervisorConfig config;
        config.*(entry.field) = entry.value;
        expect_invalid([&] { Vehicle invalid(config); }, entry.key);
    }

    std::ifstream file(config_path);
    const std::string text(std::istreambuf_iterator<char>{file}, {});
    const std::string parameters = "\"parameters\": {";
    const auto start = text.find(parameters);
    require(start != std::string::npos, "test config has a parameters object");
    const auto with = [&](const std::string& keys) {
        auto configured = text;
        configured.insert(start + parameters.size(), keys + ',');
        return ArdupilotControllerConfigLoader{}.load_from_text(configured).flight_supervisor;
    };
    const auto config = with(
        R"("FS_EKF_THRESH":0.9,"FS_EKF_ACTION":2,"FS_EKF_FILT":0,"FS_THR_ENABLE":7,"RC_FS_TIMEOUT":0.5,"FS_OPTIONS":12)");
    require(config.ekf_threshold == 0.9 && config.ekf_action == 2 && config.ekf_filter_hz == 0 &&
            config.radio_action == 7 && config.radio_timeout_sec == 0.5 && config.failsafe_options == 12,
            "loads all six optional supervisor parameters");
    expect_invalid([&] { with(R"("FS_EKF_THRESH":1e999)"); }, "FS_EKF_THRESH");
    expect_invalid([&] { with(R"("FS_THR_ENABLE":"7")"); }, "FS_THR_ENABLE");
    expect_invalid([&] { with(R"("RC_FS_TIMEOUT":null)"); }, "RC_FS_TIMEOUT");
}

}  // namespace

int main(int argc, char** argv)
{
    require(argc == 2, "usage: test config");
    healthy_and_lost_position();
    startup_and_filter_status();
    variance_thresholds();
    counting_and_recovery();
    radio_and_landing_pause();
    ekf_actions_and_call_rates();
    errors_and_config(argv[1]);
    std::cout << "ap_flight_supervisor_test: PASS\n";
}
