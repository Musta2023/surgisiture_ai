# SURGISUTURE AI — Safety Design

**Status**: Core C++ `JointSafetyGuard` implemented and unit-tested in Milestone 1. Hardware E-stop wiring and ESP32 watchdog firmware are scheduled for Milestone 4.

## Non-Negotiable Safety Principles

1. **No Clinical / In-Vivo Use**: Strictly limited to simulation and inanimate silicone models under continuous human supervision.
2. **Hardware E-Stop Mandatory**: An independent physical emergency stop switch must disconnect servo rail power to the PCA9685 / MG996R actuators. Software safety alone never guarantees safe operation.
3. **Disarmed by Default**: Follower servos never arm automatically after boot or node startup. Arming requires explicit `operator_confirmed=true` and cleared E-stop/faults.
4. **No Fake Feedback**: MG996R servos lack position encoders. Commanded or estimated positions must never be published as physically measured follower feedback.

## Implemented Software Guards (Milestone 1)

`surgisuture::control::JointSafetyGuard` (`surgisuture_control`) enforces:
- Initial `armed_ = false` state.
- Rejection of non-finite (`NaN`/`Inf`) targets, invalid timesteps (`dt <= 0`), and wrong joint vector dimensions.
- Clamping of every joint to configured `[min_position_rad, max_position_rad]`.
- Per-step velocity limiting (`|delta| <= max_velocity_rad_s * dt`).
- Latched software E-stop (`engage_estop`) that immediately disarms and blocks re-arming until explicitly reset (`reset_estop`).
