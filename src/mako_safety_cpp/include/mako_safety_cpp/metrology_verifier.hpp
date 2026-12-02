#pragma once

#include <optional>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include "mako_safety_cpp/ols_contract.hpp"

namespace mako_safety_cpp
{

struct MetrologyPolicy
{
  double max_translation_err_mm{2.0};
  double max_rotation_err_deg{2.0};
  std::optional<double> max_step_pos_mm{25.0};
  std::optional<double> max_step_rot_deg{15.0};
};

enum class MetrologyVerdict
{
  PASS,
  FAIL,
  INVALID
};

struct MetrologyResult
{
  MetrologyVerdict verdict{MetrologyVerdict::INVALID};
  InvalidReason reason{InvalidReason::NONE};
  double translation_err_mm{0.0};
  double rotation_err_deg{0.0};
  double temporal_skew_ms{0.0};
  Eigen::Vector3d est_tip_mm{Eigen::Vector3d::Zero()};
  Eigen::Vector3d ref_tip_mm{Eigen::Vector3d::Zero()};
};

double rotation_delta_deg(const Eigen::Matrix3d & r1, const Eigen::Matrix3d & r2);

MetrologyResult verifyMetrology(
  const CoherentPosePair & pair,
  const MetrologyPolicy & policy = MetrologyPolicy{},
  const Eigen::Isometry3d * prev_est_T_A_T = nullptr);

const char * metrology_verdict_to_string(MetrologyVerdict verdict);

}  // namespace mako_safety_cpp
