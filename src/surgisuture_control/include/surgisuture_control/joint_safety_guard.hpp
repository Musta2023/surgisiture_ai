#pragma once

#include <string>
#include <vector>

namespace surgisuture::control
{

struct JointLimitConfig
{
  std::string name;
  double min_position_rad{0.0};
  double max_position_rad{0.0};
  double max_velocity_rad_s{0.0};
};

struct ValidationResult
{
  bool accepted{false};
  std::vector<double> safe_positions;
  std::string reason;
};

/// Deterministic safety gate for joint command validation.
/// Guarantees:
///  - Servos start DISARMED and never auto-arm.
///  - NaN/Inf and wrong-dimension commands are rejected.
///  - Software E-stop latches until explicitly cleared while disarmed.
///  - Position bounds and per-step velocity limits are strictly enforced.
class JointSafetyGuard
{
public:
  explicit JointSafetyGuard(std::vector<JointLimitConfig> limits);

  bool arm(bool operator_confirmed);
  void disarm();
  bool is_armed() const;

  void engage_estop(const std::string & reason);
  bool reset_estop();
  bool is_estop_active() const;

  ValidationResult filter_command(
    const std::vector<double> & target_positions,
    const std::vector<double> & current_positions,
    double dt_sec) const;

private:
  std::vector<JointLimitConfig> limits_;
  bool armed_{false};
  bool estop_active_{false};
  std::string estop_reason_;
};

}  // namespace surgisuture::control
