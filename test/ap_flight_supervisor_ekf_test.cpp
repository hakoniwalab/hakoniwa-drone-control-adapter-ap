// SPDX-License-Identifier: GPL-3.0-or-later

#include "hakoniwa/drone/control_adapter/ap_ekf3_backend.hpp"
#include "hakoniwa/drone/control_adapter/ap_flight_supervisor.hpp"
#include "ap_test_baro.hpp"

#include <iostream>
#include <optional>

using namespace hakoniwa::drone::control_adapter;

int main()
{
    auto status = std::make_shared<ApEkfStatus>();
    auto landing = std::make_shared<ApLandingStatus>();
    ApEkf3Backend ekf(status);
    ApFlightSupervisor supervisor({}, status, landing);
    test::configure_baro(ekf);
    ekf.set_armed_status(true);
    ekf.set_vehicle_at_rest(false);

    constexpr double dt = 0.0025;
    constexpr std::uint64_t dt_usec = 2500;
    constexpr double latitude = 35.681236;
    constexpr double longitude = 139.767125;
    constexpr double altitude = 40.0;
    constexpr double metres_per_latitude_degree = 111319.49079327358;
    constexpr std::uint64_t takeoff_step = 6000;
    constexpr std::uint64_t last_gps_step = 16000;
    constexpr std::uint64_t last_gps_usec = last_gps_step * dt_usec;
    constexpr std::uint64_t final_step = last_gps_step + 6000;

    FlightSupervisorInput input{};
    input.armed = true;
    FlightSupervisorOutput output{};
    std::optional<std::uint64_t> position_lost_usec;
    std::optional<std::uint64_t> descend_usec;
    for (std::uint64_t step = 1; step <= final_step; ++step) {
        if (step == takeoff_step + 1) {
            input.in_air = true;
            ekf.set_in_air_status(true);
        }
        const std::uint64_t time_usec = step * dt_usec;
        const double north_velocity = input.in_air ? 1.0 : 0.0;
        const double travel_time = input.in_air ? (step - takeoff_step) * dt : 0.0;

        ekf.push_imu({time_usec, 0.0, 0.0, -9.80665, 0.0, 0.0, 0.0}, dt);
        if (step % 8 == 0) {
            ekf.push_mag({time_usec, 0.22, 0.0, 0.43});
        }
        if (step % 20 == 0) {
            ekf.push_baro(test::baro_at(time_usec, 0.0));
        }
        if (step % 80 == 0 && step <= last_gps_step) {
            EkfHilGpsInput gps{};
            gps.time_usec = time_usec;
            gps.fix_type = 3;
            gps.lat_deg = latitude + north_velocity * travel_time / metres_per_latitude_degree;
            gps.lon_deg = longitude;
            gps.alt_m = altitude;
            gps.vel_mps = north_velocity;
            gps.vn_mps = north_velocity;
            gps.satellites_visible = 16;
            gps.eph_m = 0.3;
            gps.epv_m = 0.5;
            gps.sacc_mps = 0.1;
            ekf.push_gps(gps);
        }
        ekf.update();
        input.time_usec = time_usec;
        input.estimate = ekf.get_estimated_state();
        output = supervisor.update(input);

        const bool position_usable = status->usable && status->horiz_pos_abs && !status->const_pos_mode;
        if (step == last_gps_step &&
            (!status->origin_set || !position_usable || !status->variances_valid ||
             output.active_mode != ActiveFlightMode::Normal)) {
            std::cerr << "EKF was not ready before GPS loss\n";
            return 1;
        }
        if (step > last_gps_step && !position_usable && !position_lost_usec) {
            position_lost_usec = time_usec;
        }
        if (output.active_mode == ActiveFlightMode::Descend) {
            descend_usec = time_usec;
            break;
        }
        if (output.active_mode != ActiveFlightMode::Normal) {
            std::cerr << "Unexpected mode before Descend: " << output.native_mode << '\n';
            return 2;
        }
    }

    if (!position_lost_usec || !descend_usec) {
        std::cerr << "GPS loss did not produce both an unusable position and Descend\n";
        return 3;
    }
    std::cout << "GPS sample to unusable position: " << (*position_lost_usec - last_gps_usec) / 1e6 << " s\n"
              << "GPS sample to Descend: " << (*descend_usec - last_gps_usec) / 1e6 << " s\n"
              << "Unusable position to Descend: " << (*descend_usec - *position_lost_usec) / 1e6 << " s\n";
    if (output.reason != FlightModeReason::PositionInvalid || !landing->pause_descent ||
        *descend_usec < *position_lost_usec + 900'000 || *descend_usec > *position_lost_usec + 1'000'000) {
        std::cerr << "Descend should follow ten failing position checks and start the landing pause\n";
        return 4;
    }

    ekf.reset();
    if (status->origin_set || status->usable || status->horiz_pos_abs || status->variances_valid ||
        status->yaw_reset_requested) {
        std::cerr << "EKF reset left stale supervisor status\n";
        return 5;
    }
    return 0;
}
