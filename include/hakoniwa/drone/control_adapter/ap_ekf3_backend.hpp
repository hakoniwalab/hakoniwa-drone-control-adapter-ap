// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <hakoniwa/drone/control_adapter/ekf_adapter.hpp>

#include <memory>
#ifdef HAKO_ENABLE_SENSOR_MODEL_V2
#include "hakoniwa/drone/control_adapter/ardupilot_controller_config_loader.hpp"
#endif
#include <string>

namespace hakoniwa::drone::control_adapter {

struct ApEkfStatus;

/**
 * Minimal in-process ArduPilot 4.6.3 NavEKF3 backend.
 *
 * This backend deliberately uses the Replay/DAL boundary instead of real
 * sensor drivers, EEPROM, or an ArduCopter vehicle process. The first version
 * supports one IMU, one GPS, one barometer, and one magnetometer.
 */
class ApEkf3Backend final : public IEkfAdapter {
public:
    ApEkf3Backend();
    explicit ApEkf3Backend(std::shared_ptr<ApEkfStatus> supervisor_status);
    ~ApEkf3Backend() override;

    ApEkf3Backend(const ApEkf3Backend&) = delete;
    ApEkf3Backend& operator=(const ApEkf3Backend&) = delete;

    void reset() override;
    void set_config(const EkfAdapterConfig& config) override;
    void set_armed_status(bool armed) override;
    void set_in_air_status(bool in_air) override;
    void set_vehicle_at_rest(bool at_rest) override;
    // The GPS lag NavEKF3 allows for (AP_GPS::get_lag, GPS1_DELAY_MS): the vehicle's real GPS delay.
    void set_gps_lag_sec(double lag_sec);
    // Adapter-local diagnostic output; the common IEkfAdapter stays unchanged.
    void set_debug_csv_path(const std::string& path);
#ifdef HAKO_ENABLE_SENSOR_MODEL_V2
    void set_sensor_model_v2_config(const ArdupilotSensorModelV2Config& config);
    // [SEN-BAR-320] EK3_ALT_M_NSE (m; 0 keeps NavEKF3's default) and EK3_HGT_DELAY (ms) for the vehicle's barometer.
    void set_baro_expectations(double alt_noise_m, double hgt_delay_ms);
    // [SEN-BAR-326] Barometer as ArduCopter reads it: the latest pressure every 1/update_hz, the ground pressure
    // the mean of `samples` updates after `warmup_updates` updates (AP_Baro::calibrate()).
    void set_baro_processing(double update_hz, int warmup_updates, int samples);
#endif

    void push_imu(const EkfImuInput& input, double dt_sec) override;
    void push_mag(const EkfMagInput& input) override;
    void push_baro(const EkfBaroInput& input) override;
    void push_gps(const EkfHilGpsInput& input) override;

    void update() override;
    EkfEstimatedState get_estimated_state() const override;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace hakoniwa::drone::control_adapter
