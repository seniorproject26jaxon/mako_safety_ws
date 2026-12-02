#include "mako_safety_cpp/ols_contract.hpp"
#include <cmath>

namespace mako_safety_cpp
{

bool is_valid_rotation_matrix(const Eigen::Matrix3d & rot_3x3, double tol)
{
  if (!rot_3x3.allFinite()) {
    return false;
  }
  const Eigen::Matrix3d diff = (rot_3x3.transpose() * rot_3x3) - Eigen::Matrix3d::Identity();
  const double orth_err = diff.norm();
  const double det_val = rot_3x3.determinant();
  return (orth_err <= tol) && (std::fabs(det_val - 1.0) <= tol);
}

Eigen::Isometry3d compute_tool_in_anatomy(
  const OlsRigidBodySample & femur,
  const OlsRigidBodySample & blunt,
  const ReferenceCalibration & calibration)
{
  const Eigen::Isometry3d T_W_A = femur.T_W_R * calibration.T_F_A;
  const Eigen::Isometry3d T_W_T = blunt.T_W_R * calibration.T_P_T;
  return T_W_A.inverse() * T_W_T;
}

EvidenceValidationResult validateEvidence(
  const PoseEvidence & evidence,
  const rclcpp::Time & now,
  const ValidityPolicy & policy)
{
  if (evidence.capture_time.nanoseconds() == 0) {
    return EvidenceValidationResult{false, InvalidReason::ZERO_TIMESTAMP, 0.0};
  }
  if (!evidence.transform_valid) {
    return EvidenceValidationResult{false, InvalidReason::TRANSFORM_UNAVAILABLE, 0.0};
  }
  if (!evidence.tracking_valid) {
    return EvidenceValidationResult{false, InvalidReason::TRACKING_LOST, 0.0};
  }
  if (!std::isfinite(evidence.quality) || evidence.quality < policy.minimum_quality) {
    return EvidenceValidationResult{false, InvalidReason::LOW_QUALITY, 0.0};
  }
  const Eigen::Vector3d t = evidence.T_A_T.translation();
  if (!t.allFinite()) {
    return EvidenceValidationResult{false, InvalidReason::NONFINITE_TRANSLATION, 0.0};
  }
  const Eigen::Matrix3d r = evidence.T_A_T.linear();
  if (!is_valid_rotation_matrix(r)) {
    return EvidenceValidationResult{false, InvalidReason::INVALID_ROTATION, 0.0};
  }
  if (evidence.anatomy_frame_id.empty() || evidence.tool_frame_id.empty()) {
    return EvidenceValidationResult{false, InvalidReason::FRAME_MISMATCH, 0.0};
  }
  const double age_ms = (now - evidence.capture_time).nanoseconds() * 1e-6;
  if (!std::isfinite(age_ms)) {
    return EvidenceValidationResult{false, InvalidReason::ZERO_TIMESTAMP, 0.0};
  }
  if (age_ms < -policy.future_timestamp_tolerance_ms) {
    return EvidenceValidationResult{false, InvalidReason::FUTURE_TIMESTAMP, age_ms};
  }
  if (age_ms > policy.max_measurement_age_ms) {
    return EvidenceValidationResult{false, InvalidReason::STALE_MEASUREMENT, age_ms};
  }
  return EvidenceValidationResult{true, InvalidReason::NONE, age_ms};
}

PairingResult buildCoherentPair(
  const PoseEvidence & estimate,
  const PoseEvidence & reference,
  const ValidityPolicy & policy)
{
  const rclcpp::Time now = (estimate.receive_time.nanoseconds() >= reference.receive_time.nanoseconds())
    ? estimate.receive_time : reference.receive_time;
  const auto est_val = validateEvidence(estimate, now, policy);
  if (!est_val.valid) {
    return PairingResult{false, est_val.reason, std::nullopt};
  }
  const auto ref_val = validateEvidence(reference, now, policy);
  if (!ref_val.valid) {
    return PairingResult{false, ref_val.reason, std::nullopt};
  }
  if (estimate.anatomy_frame_id != reference.anatomy_frame_id ||
      estimate.tool_frame_id != reference.tool_frame_id) {
    return PairingResult{false, InvalidReason::FRAME_MISMATCH, std::nullopt};
  }
  if (policy.require_matching_registration &&
      estimate.registration_id != reference.registration_id) {
    return PairingResult{false, InvalidReason::REGISTRATION_MISMATCH, std::nullopt};
  }
  if (policy.require_matching_tool_calibration &&
      estimate.tool_calibration_id != reference.tool_calibration_id) {
    return PairingResult{false, InvalidReason::TOOL_CALIBRATION_MISMATCH, std::nullopt};
  }
  const double skew_ms = std::fabs((estimate.capture_time - reference.capture_time).nanoseconds() * 1e-6);
  if (!std::isfinite(skew_ms) || skew_ms > policy.max_pairing_skew_ms) {
    return PairingResult{false, InvalidReason::TEMPORAL_SKEW_EXCEEDED, std::nullopt};
  }
  CoherentPosePair pair{estimate, reference, skew_ms};
  return PairingResult{true, InvalidReason::NONE, pair};
}

const char * invalid_reason_to_string(InvalidReason reason)
{
  switch (reason) {
    case InvalidReason::NONE: return "NONE";
    case InvalidReason::MISSING_MEASUREMENT: return "MISSING_MEASUREMENT";
    case InvalidReason::ZERO_TIMESTAMP: return "ZERO_TIMESTAMP";
    case InvalidReason::STALE_MEASUREMENT: return "STALE_MEASUREMENT";
    case InvalidReason::FUTURE_TIMESTAMP: return "FUTURE_TIMESTAMP";
    case InvalidReason::TRACKING_LOST: return "TRACKING_LOST";
    case InvalidReason::LOW_QUALITY: return "LOW_QUALITY";
    case InvalidReason::NONFINITE_TRANSLATION: return "NONFINITE_TRANSLATION";
    case InvalidReason::INVALID_ROTATION: return "INVALID_ROTATION";
    case InvalidReason::FRAME_MISMATCH: return "FRAME_MISMATCH";
    case InvalidReason::REGISTRATION_MISMATCH: return "REGISTRATION_MISMATCH";
    case InvalidReason::TOOL_CALIBRATION_MISMATCH: return "TOOL_CALIBRATION_MISMATCH";
    case InvalidReason::TEMPORAL_SKEW_EXCEEDED: return "TEMPORAL_SKEW_EXCEEDED";
    case InvalidReason::TRANSFORM_UNAVAILABLE: return "TRANSFORM_UNAVAILABLE";
  }
  return "UNKNOWN";
}

}  // namespace mako_safety_cpp
