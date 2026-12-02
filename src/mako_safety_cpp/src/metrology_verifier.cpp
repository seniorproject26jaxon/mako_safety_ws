#include "mako_safety_cpp/metrology_verifier.hpp"
#include <algorithm>
#include <cmath>

namespace mako_safety_cpp
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
}  // namespace

double rotation_delta_deg(const Eigen::Matrix3d & r1, const Eigen::Matrix3d & r2)
{
  const Eigen::Matrix3d r_rel = r1.transpose() * r2;
  const double cos_theta = std::clamp(0.5 * (r_rel.trace() - 1.0), -1.0, 1.0);
  return std::acos(cos_theta) * (180.0 / kPi);
}

MetrologyResult verifyMetrology(
  const CoherentPosePair & pair,
  const MetrologyPolicy & policy,
  const Eigen::Isometry3d * prev_est_T_A_T)
{
  MetrologyResult out;
  out.temporal_skew_ms = pair.temporal_skew_ms;
  out.est_tip_mm = pair.estimate.T_A_T.translation();
  out.ref_tip_mm = pair.reference.T_A_T.translation();

  if (!out.est_tip_mm.allFinite() || !out.ref_tip_mm.allFinite()) {
    out.verdict = MetrologyVerdict::INVALID;
    out.reason = InvalidReason::NONFINITE_TRANSLATION;
    return out;
  }

  const Eigen::Matrix3d r_est = pair.estimate.T_A_T.linear();
  const Eigen::Matrix3d r_ref = pair.reference.T_A_T.linear();
  if (!is_valid_rotation_matrix(r_est) || !is_valid_rotation_matrix(r_ref)) {
    out.verdict = MetrologyVerdict::INVALID;
    out.reason = InvalidReason::INVALID_ROTATION;
    return out;
  }

  out.translation_err_mm = (out.est_tip_mm - out.ref_tip_mm).norm();
  out.rotation_err_deg = rotation_delta_deg(r_est, r_ref);

  if (!std::isfinite(out.translation_err_mm) || !std::isfinite(out.rotation_err_deg)) {
    out.verdict = MetrologyVerdict::INVALID;
    out.reason = InvalidReason::NONFINITE_TRANSLATION;
    return out;
  }

  if (prev_est_T_A_T != nullptr) {
    if (policy.max_step_pos_mm.has_value()) {
      const double step_pos = (out.est_tip_mm - prev_est_T_A_T->translation()).norm();
      if (!std::isfinite(step_pos) || step_pos > *policy.max_step_pos_mm) {
        out.verdict = MetrologyVerdict::FAIL;
        out.reason = InvalidReason::NONE;
        return out;
      }
    }
    if (policy.max_step_rot_deg.has_value()) {
      const double step_rot = rotation_delta_deg(prev_est_T_A_T->linear(), r_est);
      if (!std::isfinite(step_rot) || step_rot > *policy.max_step_rot_deg) {
        out.verdict = MetrologyVerdict::FAIL;
        out.reason = InvalidReason::NONE;
        return out;
      }
    }
  }

  if (out.translation_err_mm > policy.max_translation_err_mm ||
      out.rotation_err_deg > policy.max_rotation_err_deg) {
    out.verdict = MetrologyVerdict::FAIL;
    out.reason = InvalidReason::NONE;
    return out;
  }

  out.verdict = MetrologyVerdict::PASS;
  out.reason = InvalidReason::NONE;
  return out;
}

const char * metrology_verdict_to_string(MetrologyVerdict verdict)
{
  switch (verdict) {
    case MetrologyVerdict::PASS: return "PASS";
    case MetrologyVerdict::FAIL: return "FAIL";
    case MetrologyVerdict::INVALID: return "INVALID";
  }
  return "UNKNOWN";
}

}  // namespace mako_safety_cpp
