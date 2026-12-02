#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include "rclcpp/time.hpp"

namespace mako_safety_cpp
{

struct OlsToolSpec
{
  std::int64_t unique_id{0};
  const char * model_number{""};
  const char * name{""};
  std::int32_t tool_type_id{0};
  std::int32_t expected_fiducials{0};
  std::int32_t min_visible_fiducials{0};
  Eigen::Vector3d tip_offset_mm{Eigen::Vector3d::Zero()};
};

struct OlsLocalizationSettings
{
  static constexpr double kToolVisibilityThreshold = 0.8;
  static constexpr double kSampleRateHz = 500.0;
  static constexpr double kNominalPeriodSec = 0.002;
};

inline const OlsToolSpec kBluntProbeSpec{
  8110800LL,
  "110800",
  "MakoBluntProbe",
  3,
  3,
  3,
  Eigen::Vector3d(-13.26, 0.0, -170.10)
};

inline const OlsToolSpec kFemurTrackerSpec{
  8112210LL,
  "112210",
  "MakoFemurTracker",
  3,
  4,
  4,
  Eigen::Vector3d(0.0, 0.0, 0.0)
};

struct OlsRigidBodySample
{
  uint64_t sequence_id{0};
  uint32_t unique_tool_id{0};
  std::string rigid_body_frame;

  rclcpp::Time capture_time{0, 0, RCL_ROS_TIME};
  rclcpp::Time receive_time{0, 0, RCL_ROS_TIME};

  Eigen::Isometry3d T_W_R{Eigen::Isometry3d::Identity()};

  bool tracking_valid{false};
  double quality{0.0};
  uint32_t visible_fiducials{0};

  double source_latency_ms{0.0};
  uint32_t status_flags{0};
};

struct ReferenceCalibration
{
  Eigen::Isometry3d T_F_A{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d T_P_T{Eigen::Isometry3d::Identity()};

  std::string anatomy_registration_id;
  std::string tool_calibration_id;

  bool registration_valid{false};
  bool tip_calibration_valid{false};
};

enum class EvidenceSource
{
  INDEPENDENT_PERCEPTION,
  FP8000_REFERENCE
};

struct PoseEvidence
{
  uint64_t sequence_id{0};
  EvidenceSource source{EvidenceSource::INDEPENDENT_PERCEPTION};

  Eigen::Isometry3d T_A_T{Eigen::Isometry3d::Identity()};

  rclcpp::Time capture_time{0, 0, RCL_ROS_TIME};
  rclcpp::Time receive_time{0, 0, RCL_ROS_TIME};

  std::string anatomy_frame_id;
  std::string tool_frame_id;

  std::string registration_id;
  std::string tool_calibration_id;

  bool tracking_valid{false};
  bool transform_valid{false};
  double quality{0.0};

  Eigen::Matrix<double, 6, 6> covariance{Eigen::Matrix<double, 6, 6>::Zero()};

  uint32_t status_flags{0};
};

struct ValidityPolicy
{
  double max_measurement_age_ms{250.0};
  double max_pairing_skew_ms{25.0};
  double future_timestamp_tolerance_ms{50.0};

  double minimum_quality{OlsLocalizationSettings::kToolVisibilityThreshold};

  bool require_matching_registration{false};
  bool require_matching_tool_calibration{false};
};

enum class InvalidReason
{
  NONE,

  MISSING_MEASUREMENT,
  ZERO_TIMESTAMP,
  STALE_MEASUREMENT,
  FUTURE_TIMESTAMP,

  TRACKING_LOST,
  LOW_QUALITY,

  NONFINITE_TRANSLATION,
  INVALID_ROTATION,

  FRAME_MISMATCH,
  REGISTRATION_MISMATCH,
  TOOL_CALIBRATION_MISMATCH,

  TEMPORAL_SKEW_EXCEEDED,
  TRANSFORM_UNAVAILABLE
};

struct EvidenceValidationResult
{
  bool valid{false};
  InvalidReason reason{InvalidReason::NONE};
  double age_ms{0.0};
};

struct CoherentPosePair
{
  PoseEvidence estimate;
  PoseEvidence reference;
  double temporal_skew_ms{0.0};
};

struct PairingResult
{
  bool coherent{false};
  InvalidReason reason{InvalidReason::NONE};
  std::optional<CoherentPosePair> pair;
};

Eigen::Isometry3d compute_tool_in_anatomy(
  const OlsRigidBodySample & femur,
  const OlsRigidBodySample & blunt,
  const ReferenceCalibration & calibration);

bool is_valid_rotation_matrix(const Eigen::Matrix3d & rot_3x3, double tol = 1e-3);

EvidenceValidationResult validateEvidence(
  const PoseEvidence & evidence,
  const rclcpp::Time & now,
  const ValidityPolicy & policy = ValidityPolicy{});

PairingResult buildCoherentPair(
  const PoseEvidence & estimate,
  const PoseEvidence & reference,
  const ValidityPolicy & policy = ValidityPolicy{});

const char * invalid_reason_to_string(InvalidReason reason);

}  // namespace mako_safety_cpp
