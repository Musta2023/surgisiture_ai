#include "surgisuture_control/joint_safety_guard.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace surgisuture::control
{

JointSafetyGuard::JointSafetyGuard(std::vector<JointLimitConfig> limits)
: limits_(std::move(limits))
{
}

bool JointSafetyGuard::arm(bool operator_confirmed)
{
  if (!operator_confirmed || estop_active_ || limits_.empty()) {
    return false;
  }
  armed_ = true;
  return true;
}

void JointSafetyGuard::disarm()
{
  armed_ = false;
}

bool JointSafetyGuard::is_armed() const
{
  return armed_;
}

void JointSafetyGuard::engage_estop(const std::string & reason)
{
  estop_active_ = true;
  armed_ = false;
  estop_reason_ = reason;
}

bool JointSafetyGuard::reset_estop()
{
  if (armed_) {
    return false;
  }
  estop_active_ = false;
  estop_reason_.clear();
  return true;
}

bool JointSafetyGuard::is_estop_active() const
{
  return estop_active_;
}

ValidationResult JointSafetyGuard::filter_command(
  const std::vector<double> & target_positions,
  const std::vector<double> & current_positions,
  double dt_sec) const
{
  ValidationResult result;

  if (estop_active_) {
    result.reason = "E-stop active: " + estop_reason_;
    return result;
  }
  if (!armed_) {
    result.reason = "System is disarmed";
    return result;
  }
  if (!std::isfinite(dt_sec) || dt_sec <= 0.0) {
    result.reason = "Invalid timestep dt_sec";
    return result;
  }
  if (target_positions.size() != limits_.size() || current_positions.size() != limits_.size()) {
    result.reason = "Joint vector size mismatch";
    return result;
  }

  result.safe_positions.resize(limits_.size(), 0.0);
  for (std::size_t i = 0; i < limits_.size(); ++i) {
    const double target = target_positions[i];
    const double current = current_positions[i];
    const auto & lim = limits_[i];

    if (!std::isfinite(target) || !std::isfinite(current)) {
      result.safe_positions.clear();
      result.reason = "Non-finite joint value on " + lim.name;
      return result;
    }
    if (lim.min_position_rad > lim.max_position_rad || lim.max_velocity_rad_s <= 0.0) {
      result.safe_positions.clear();
      result.reason = "Invalid joint limit configuration on " + lim.name;
      return result;
    }

    const double clamped_target = std::clamp(target, lim.min_position_rad, lim.max_position_rad);
    const double max_delta = lim.max_velocity_rad_s * dt_sec;
    const double delta = std::clamp(clamped_target - current, -max_delta, max_delta);
    result.safe_positions[i] = std::clamp(
      current + delta, lim.min_position_rad, lim.max_position_rad);
  }

  result.accepted = true;
  result.reason = "OK";
  return result;
}

}  // namespace surgisuture::control
