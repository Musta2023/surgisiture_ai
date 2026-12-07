// SURGISUTURE AI — 1 kHz Bidirectional FEM-Coupled Silicone Tissue Support System Plugin
//
// Runs synchronously inside Gazebo Harmonic DART (1000 Hz PreUpdate) to apply physically
// consistent elastoplastic Kelvin-Voigt tissue-channel retention forces & torques onto
// surgical_needle::needle_link ONLY when the needle is physically embedded inside the
// deformable silicone pad as confirmed by the 3D Tetrahedral FEM co-simulation node.
//
// Physics integrity:
//   - Gravity (-9.81 m/s^2) and all rigid-body collisions remain 100% enabled.
//   - Needle is NEVER frozen (<static> stays false) and NEVER teleported.
//   - In free space (embedded arc < 2 samples or FEM inactive), applied wrench is strictly 0.
//   - When released mid-bite inside silicone, gravity pulls the needle downward (~0.4-0.9 mm
//     elastic sag) until silicone channel elasticity balances m*g = 0.049 N in true equilibrium.

#include <algorithm>
#include <array>
#include <cmath>
#include <mutex>
#include <sstream>
#include <string>

#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

namespace surgisuture
{

class SiliconeTissueSupportSystem
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
public:
  SiliconeTissueSupportSystem()
  {
    // 9 exact arc samples along the R = 16 mm, 150 deg curved surgical needle (phi in [-75, +75] deg)
    constexpr double kR = 0.016;
    for (int i = 0; i < 9; ++i) {
      const double phi_deg = -75.0 + 150.0 * (static_cast<double>(i) / 8.0);
      const double phi = phi_deg * M_PI / 180.0;
      arc_local_[i] = gz::math::Vector3d(0.0, kR * std::sin(phi), -kR * std::cos(phi));
    }
  }

  void Configure(
    const gz::sim::Entity & /*_entity*/,
    const std::shared_ptr<const sdf::Element> & _sdf,
    gz::sim::EntityComponentManager & /*_ecm*/,
    gz::sim::EventManager & /*_eventMgr*/) override
  {
    if (_sdf) {
      if (_sdf->HasElement("needle_model")) {
        needle_model_name_ = _sdf->Get<std::string>("needle_model");
      }
      if (_sdf->HasElement("needle_link")) {
        needle_link_name_ = _sdf->Get<std::string>("needle_link");
      }
      if (_sdf->HasElement("topic")) {
        state_topic_ = _sdf->Get<std::string>("topic");
      }
    }
    gz_node_.Subscribe(state_topic_, &SiliconeTissueSupportSystem::OnFemState, this);
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & _info,
    gz::sim::EntityComponentManager & _ecm) override
  {
    if (_info.paused) {
      return;
    }

    // Resolve surgical_needle::needle_link once spawned dynamically
    if (needle_link_entity_ == gz::sim::kNullEntity) {
      auto model_ent = _ecm.EntityByComponents(
        gz::sim::components::Model(),
        gz::sim::components::Name(needle_model_name_));
      if (model_ent == gz::sim::kNullEntity) {
        return;
      }
      gz::sim::Model model(model_ent);
      auto link_ent = model.LinkByName(_ecm, needle_link_name_);
      if (link_ent == gz::sim::kNullEntity) {
        return;
      }
      needle_link_entity_ = link_ent;
      gz::sim::Link link(needle_link_entity_);
      link.EnableVelocityChecks(_ecm, true);
    }

    gz::sim::Link link(needle_link_entity_);
    auto pose_opt = link.WorldPose(_ecm);
    if (!pose_opt.has_value()) {
      return;
    }
    const gz::math::Pose3d & pose = pose_opt.value();
    const gz::math::Vector3d p_world = pose.Pos();
    const gz::math::Quaterniond q_world = pose.Rot();

    const gz::math::Vector3d v_world = link.WorldLinearVelocity(_ecm).value_or(
      gz::math::Vector3d::Zero);
    const gz::math::Vector3d w_world = link.WorldAngularVelocity(_ecm).value_or(
      gz::math::Vector3d::Zero);

    // Snapshot latest FEM parameters
    bool fem_active = false;
    double z_surf = 0.080;
    double k_trans = 110.0;
    double c_trans = 1.60;
    double k_rot = 0.024;
    double c_rot = 0.00034;
    double f_slide = 0.45;
    double tau_slide = 0.006;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      fem_active = fem_active_;
      z_surf = z_surf_deformed_;
      k_trans = k_trans_;
      c_trans = c_trans_;
      k_rot = k_rot_;
      c_rot = c_rot_;
      f_slide = f_slide_;
      tau_slide = tau_slide_;
    }

    // Count how many curved needle arc points are physically inside the silicone volume
    int embedded_count = 0;
    for (const auto & pt_loc : arc_local_) {
      const gz::math::Vector3d pt_w = p_world + q_world.RotateVector(pt_loc);
      if (std::abs(pt_w.X() - pad_cx_) <= pad_hx_ &&
          std::abs(pt_w.Y() - pad_cy_) <= pad_hy_ &&
          pt_w.Z() >= (pad_z_bot_ - 0.001) &&
          pt_w.Z() <= (z_surf + 0.001))
      {
        ++embedded_count;
      }
    }

    // Free space or FEM inactive -> ZERO wrench applied (gravity acts unimpeded)
    if (!fem_active || embedded_count < 2) {
      anchor_initialized_ = false;
      return;
    }

    // Fraction of curved needle currently held by silicone tissue [0.22, 1.0]
    const double alpha = std::clamp(static_cast<double>(embedded_count) / 9.0, 0.22, 1.0);
    // Track actual needle CoM (matches Link::AddWorldWrench application point!)
    const gz::math::Vector3d p_com = p_world + q_world.RotateVector(com_local_);

    if (!anchor_initialized_) {
      p_anchor_ = p_com;
      q_anchor_ = q_world;
      anchor_initialized_ = true;
    }

    // 1. Elastoplastic translational tissue-channel restoring force + Coulomb slip
    const gz::math::Vector3d dp = p_com - p_anchor_;
    const double k_eff_t = alpha * k_trans;
    gz::math::Vector3d f_el = -k_eff_t * dp;
    const double f_yield = std::max(0.085, alpha * f_slide);  // always > mg (0.049 N) so gravity never slips
    const double f_el_mag = f_el.Length();
    if (f_el_mag > f_yield && f_el_mag > 1e-9) {
      // Plastic channel slip: anchor advances along needle trajectory with zero stored spring-back kick
      f_el = f_el * (f_yield / f_el_mag);
      p_anchor_ = p_com + f_el / std::max(1.0, k_eff_t);
    }
    gz::math::Vector3d f_damp = -(alpha * c_trans) * v_world;
    gz::math::Vector3d f_total = f_el + f_damp;
    const double f_clamp = std::max(0.60, 3.0 * f_yield);
    if (f_total.Length() > f_clamp) {
      f_total = f_total.Normalized() * f_clamp;
    }

    // 2. Elastoplastic rotational tissue-channel centering torque + viscous damping
    gz::math::Quaterniond q_err = q_anchor_ * q_world.Inverse();
    q_err.Normalize();
    if (q_err.W() < 0.0) {
      q_err = gz::math::Quaterniond(-q_err.W(), -q_err.X(), -q_err.Y(), -q_err.Z());
    }
    const double sin_half = std::sqrt(
      q_err.X() * q_err.X() + q_err.Y() * q_err.Y() + q_err.Z() * q_err.Z());
    gz::math::Vector3d rot_vec = gz::math::Vector3d::Zero;
    if (sin_half > 1e-9) {
      const double angle = 2.0 * std::atan2(sin_half, q_err.W());
      rot_vec = gz::math::Vector3d(q_err.X(), q_err.Y(), q_err.Z()) * (angle / sin_half);
    }
    const double k_eff_r = alpha * k_rot;
    gz::math::Vector3d t_el = k_eff_r * rot_vec;
    const double t_yield = std::max(0.0005, alpha * tau_slide);
    const double t_el_mag = t_el.Length();
    if (t_el_mag > t_yield && t_el_mag > 1e-9) {
      t_el = t_el * (t_yield / t_el_mag);
      // Slew rotational anchor smoothly when gripper rotates needle along curvature
      q_anchor_ = gz::math::Quaterniond::Slerp(0.35, q_anchor_, q_world, true);
    }
    gz::math::Vector3d t_damp = -(alpha * c_rot) * w_world;
    gz::math::Vector3d t_total = t_el + t_damp;
    const double t_clamp = std::max(0.008, 4.0 * t_yield);
    if (t_total.Length() > t_clamp) {
      t_total = t_total.Normalized() * t_clamp;
    }

    // Apply physical world-frame tissue-channel wrench onto needle_link at 1000 Hz
    link.AddWorldWrench(_ecm, f_total, t_total);
  }

private:
  void OnFemState(const gz::msgs::StringMsg & _msg)
  {
    // Format: "active,z_surf,k_trans,c_trans,k_rot,c_rot,f_slide,tau_slide"
    std::stringstream ss(_msg.data());
    std::string item;
    double vals[8] = {0.0, 0.080, 110.0, 1.60, 0.024, 0.00034, 0.45, 0.006};
    int idx = 0;
    while (std::getline(ss, item, ',') && idx < 8) {
      try {
        vals[idx] = std::stod(item);
      } catch (...) {
      }
      ++idx;
    }
    if (idx >= 2) {
      std::lock_guard<std::mutex> lk(mutex_);
      fem_active_ = (vals[0] >= 0.5);
      z_surf_deformed_ = std::clamp(vals[1], 0.072, 0.088);
      if (idx >= 7) {
        k_trans_ = std::clamp(vals[2], 20.0, 400.0);
        c_trans_ = std::clamp(vals[3], 0.2, 5.0);
        k_rot_ = std::clamp(vals[4], 0.002, 0.10);
        c_rot_ = std::clamp(vals[5], 0.00005, 0.002);
        f_slide_ = std::clamp(vals[6], 0.10, 2.0);
      }
      if (idx >= 8) {
        tau_slide_ = std::clamp(vals[7], 0.001, 0.03);
      }
    }
  }

  std::string needle_model_name_{"surgical_needle"};
  std::string needle_link_name_{"needle_link"};
  std::string state_topic_{"/cosim/gz/tissue_support_state"};

  // Silicone pad footprint (matches deformable_silicone_fem.yaml)
  double pad_cx_{0.350};
  double pad_cy_{-0.030};
  double pad_hx_{0.08278};
  double pad_hy_{0.058375};
  double pad_z_bot_{0.070};

  std::array<gz::math::Vector3d, 9> arc_local_;
  gz::math::Vector3d com_local_{0.0, -0.002638, -0.012394};
  gz::sim::Entity needle_link_entity_{gz::sim::kNullEntity};
  gz::transport::Node gz_node_;

  std::mutex mutex_;
  bool fem_active_{false};
  double z_surf_deformed_{0.080};
  double k_trans_{110.0};
  double c_trans_{1.60};
  double k_rot_{0.024};
  double c_rot_{0.00034};
  double f_slide_{0.45};
  double tau_slide_{0.006};

  bool anchor_initialized_{false};
  gz::math::Vector3d p_anchor_{gz::math::Vector3d::Zero};
  gz::math::Quaterniond q_anchor_{gz::math::Quaterniond::Identity};
};

}  // namespace surgisuture

GZ_ADD_PLUGIN(
  surgisuture::SiliconeTissueSupportSystem,
  gz::sim::System,
  surgisuture::SiliconeTissueSupportSystem::ISystemConfigure,
  surgisuture::SiliconeTissueSupportSystem::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
  surgisuture::SiliconeTissueSupportSystem,
  "surgisuture::SiliconeTissueSupportSystem")
