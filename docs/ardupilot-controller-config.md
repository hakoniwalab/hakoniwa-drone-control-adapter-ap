# ArduPilot controller configuration

`config/ardupilot-controller-config.json` is the adapter-owned runtime input.
It uses ArduPilot parameter names and is loaded by
`ArdupilotControllerConfigLoader`; no EEPROM-backed `AP_Param` store is used.

The mapped groups are `ATC_ANG_*` (attitude), `ATC_RAT_*` (body rate),
`PSC_POSZ_*`/`PSC_VELZ_*`/`PSC_ACCZ_*` (vertical position, velocity and
acceleration stages), `PSC_POSXY_*`/`PSC_VELXY_*` (horizontal position and
filtered velocity PID stages), and `MOT_THST_HOVER`.  The upstream kinematic
limits are configured with `WPNAV_SPEED_UP`, `WPNAV_SPEED_DN`,
`WPNAV_ACCEL_Z`, `PSC_JERK_Z`, `PSC_VELXY_MAX`, `PSC_ACCXY_MAX`,
`PSC_JERK_XY`, and `ANGLE_MAX_RAD` (SI units at this adapter boundary).

The altitude backend applies ArduPilot's angle-boost (tilt compensation) before
converting throttle to collective thrust normalized by `MOT_THST_HOVER`.
Runtime stage frequencies live in the `runtime` object. `dt_sec` supplied by
the caller remains authoritative for every state update.

## Takeoff and landing phases

The AP plugin always implements the flight-phase interface. `takeoff_profile`
and `landing_profile` select the ArduCopter-style handling of the caller's
`Takeoff` and `Landing` phases. The profile reads `MOT_SPOOL_TIME`,
`TKOFF_SLEW_TIME`, `TKOFF_THR_MAX`, `LAND_SPEED`, `LAND_SPEED_HIGH`, and
`LAND_ALT_LOW`; time, throttle fraction, speed, and altitude use seconds,
0..1, m/s, and metres at the adapter boundary.

`Descend` always uses the landing speed profile. It commands level attitude,
holds the heading from entry, and accepts unavailable horizontal estimates.
Switching from profiled `Landing` to `Descend` preserves the vertical path.

`ARMING_DELAY_SEC` is an adapter-only setting (default 2.0 seconds), named
after ArduCopter's compile-time constant rather than an EEPROM-backed
ArduPilot parameter. It is therefore not written by the ArduPilot parameter
exporter. The adapter has no arm timestamp, so it holds zero thrust and does
not advance the takeoff trajectory for this interval starting when `Takeoff`
is entered, before the existing spool and throttle-slew intervals. This
matches the supported mission and Commander sequence, which requests takeoff
immediately after arming; a takeoff requested after the vehicle has already
been armed for some time consequently differs from ArduCopter.

Generated configurations set the adapter-only `takeoff_slew_loop_rate_hz` to
400 Hz. ArduCopter adds `G_Dt / TKOFF_SLEW_TIME` on each takeoff iteration;
in the reference SITL run `G_Dt` remains 2.5 ms while controller outputs arrive
about every 3 ms. Consequently the observed throttle rises at about 0.417/s,
not 0.5/s in simulation wall time. If the key is absent or zero, the adapter
uses the caller's `dt_sec`, preserving the previous behavior.

Prepared tuning configurations also contain `MOT_SPIN_ARM`, `MOT_SPIN_MIN`
and the adapter-only rotor values `motor_model_a_coef`,
`motor_model_b_coef`, `motor_nominal_voltage`, and `motor_hover_omega`.
During `ARMING_DELAY_SEC` the output is `SHUT_DOWN` (Duty 0). During the next
`MOT_SPOOL_TIME` it follows ArduPilot's `GROUND_IDLE` ramp from Duty 0 to
`MOT_SPIN_MIN`. After touchdown it settles at `MOT_SPIN_ARM`. Each Duty is
passed through the vehicle's electrical rotor model and divided by hover
thrust before it crosses the public `T/T_hover` boundary. If the rotor values
are absent, this ground-output extension is off and the historical zero output
and allocation behavior are retained. Through the generated
`spin_min_thrust_hover` ceiling, ground allocation ignores residual body-torque
requests so all motors follow the same shutdown/spool command.
is retained. Normal flight commands are not passed through this conversion.

The implementation is independent code based on the state descriptions in
ArduCopter `takeoff.cpp:141-203` (spool and throttle slew),
`AP_MotorsMulticopter.cpp:509-720` (spool state),
`AP_MotorsMatrix.cpp:143-175` (state-dependent actuator output),
`AP_Motors_Thrust_Linearization.cpp:100-129` (thrust-to-actuator curve),
`mode.cpp:640-664` (`land_run_vertical_control`), and
`land_detector.cpp:35-149` (0.2 s maybe / 1.0 s
complete timing). The common contract does not carry rangefinder, weight-on-
wheels, motor interlock, or attitude-error inputs, so those checks are not
reproduced. Ground height comes from the local position relative to the
takeoff point; contact uses height, vertical speed, acceleration, and the
adapter's lower-thrust limit. A completed landing is written to stderr as
`AP adapter landed phase_time_sec=...`; Commander retains its separate
service-side truth `landed` decision.

## Flight supervisor

The host creates the flight supervisor after the EKF in the same plugin
context. These optional keys belong in the `parameters` object.

| Parameter | Default | Accepted values and behavior |
| --- | --- | --- |
| `FS_EKF_THRESH` | `0.8` | Finite innovation test ratio threshold. A value at or below zero disables the EKF check. |
| `FS_EKF_ACTION` | `1` | `1` for LAND, `2` for ALT_HOLD (LAND during radio failsafe), `3` for LAND even in modes that can fly without position. LAND already holding position switches to positionless LAND. |
| `FS_EKF_FILT` | `5.0` Hz | Finite and nonnegative. Sets the position, velocity, and height variance filter cutoff. Zero disables filtering. |
| `FS_THR_ENABLE` | `1` | `0` disables radio failsafe, `1` selects RTL, `3` selects LAND, and `7` selects BRAKE. RTL and BRAKE fall back to LAND when the mode change is refused. `2`, `4`, `5`, and `6` are rejected because they need mission or SmartRTL support. |
| `RC_FS_TIMEOUT` | `1.0` s | `0.5` to `10` seconds without RC input. |
| `FS_OPTIONS` | `16` | 32-bit integer mask. `4` continues in GUIDED after radio loss. `8` continues an active LAND after radio loss. Other bits are ignored. |

The EKF check runs at 10 Hz. Once it has passed, ten failing checks can
trigger a failsafe. A radio timeout disarms an armed vehicle on the ground.
The supervisor reports positionless LAND as `Descend`. During a failsafe
landing pause, the position backend commands zero climb rate for four seconds
from LAND entry in both `Landing` and `Descend`, regardless of `landing_profile`.
The backend uses its existing touchdown detector to switch to idle thrust.
The host owns mode targets and the decision to end the landing phase.

## Thrust units

The public allocator boundary uses normalized rotor thrust:

```text
u_i = T_i / T_hover_per_rotor
AP motor fraction = u_i / limit.max
u_i = AP motor fraction * limit.max
```

Thus hover collective is `body_z=-1` and each rotor outputs approximately
`1`. Actuator limits, trim, and linearization point use the same `u_i` unit.
They are not PWM duty values.

## Torque units

The public RateControl/ControlAllocation boundary uses ArduPilot's normalized
motor-axis command. `AC_PID::update_all()` plus `get_ff()` is passed directly
to the allocator, and unallocated torque is reported in the same normalized
unit. Geometry is taken from every `ControlAllocationInput` run. The allocator
derives ArduPilot's hover fraction as `1 / limit.max`; configuration-file
`MOT_THST_HOVER` is used by the altitude stage, not by allocation.

## EKF3 parameters

The current common `EkfAdapterConfig` exposes magnetic declination only; the
standalone EKF3 otherwise uses ArduPilot defaults. Loading a complete EKF3
`.parm` overlay remains unimplemented.
