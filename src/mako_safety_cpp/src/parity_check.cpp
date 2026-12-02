#include <iomanip>
#include <iostream>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include "rclcpp/time.hpp"
#include "mako_safety_cpp/metrology_verifier.hpp"
#include "mako_safety_cpp/ols_contract.hpp"

int main()
{
  using namespace mako_safety_cpp;
  const rclcpp::Time now(1700000000LL, 0, RCL_ROS_TIME);

  OlsRigidBodySample femur;
  femur.sequence_id = 1;
  femur.unique_tool_id = static_cast<uint32_t>(kFemurTrackerSpec.unique_id);
  femur.capture_time = now;
  femur.receive_time = now;
  femur.T_W_R.setIdentity();
  femur.T_W_R.translation() = Eigen::Vector3d(250.0, -40.0, -1100.0);
  femur.tracking_valid = true; femur.quality = 1.0; femur.visible_fiducials = 4;

  OlsRigidBodySample blunt;
  blunt.sequence_id = 1;
  blunt.unique_tool_id = static_cast<uint32_t>(kBluntProbeSpec.unique_id);
  blunt.capture_time = now;
  blunt.receive_time = now;
  blunt.T_W_R.setIdentity();
  blunt.T_W_R.translation() = Eigen::Vector3d(300.0, -50.0, -1200.0);
  blunt.tracking_valid = true; blunt.quality = 1.0; blunt.visible_fiducials = 3;

  ReferenceCalibration cal;
  cal.T_F_A.setIdentity(); cal.T_P_T.setIdentity();
  cal.T_P_T.translation() = kBluntProbeSpec.tip_offset_mm;
  cal.registration_valid = true; cal.tip_calibration_valid = true;

  PoseEvidence ref;
  ref.sequence_id = 1; ref.source = EvidenceSource::FP8000_REFERENCE;
  ref.T_A_T = compute_tool_in_anatomy(femur, blunt, cal);
  ref.capture_time = now; ref.receive_time = now;
  ref.anatomy_frame_id = "femur"; ref.tool_frame_id = "blunt_tip";
  ref.tracking_valid = true; ref.transform_valid = true; ref.quality = 1.0;

  PoseEvidence est = ref;
  est.source = EvidenceSource::INDEPENDENT_PERCEPTION;
  est.T_A_T.translation() += Eigen::Vector3d(0.5, 0.0, 0.0);

  const PairingResult ok_pair = buildCoherentPair(est, ref, ValidityPolicy{});
  const MetrologyResult ok_res = verifyMetrology(*ok_pair.pair, MetrologyPolicy{});
  std::cout << std::fixed << std::setprecision(4);
  std::cout << "coherent_ok: " << ok_pair.coherent << " reason=" << invalid_reason_to_string(ok_pair.reason) << "\n";
  std::cout << "verdict_ok:  " << metrology_verdict_to_string(ok_res.verdict)
            << " d_pos=" << ok_res.translation_err_mm << " d_rot=" << ok_res.rotation_err_deg << "\n";

  PoseEvidence stale_est = est;
  stale_est.capture_time = rclcpp::Time(now.nanoseconds() - 500000000LL, RCL_ROS_TIME);
  const PairingResult stale_pair = buildCoherentPair(stale_est, ref, ValidityPolicy{});
  std::cout << "coherent_stale: " << stale_pair.coherent << " reason=" << invalid_reason_to_string(stale_pair.reason) << "\n";

  return (ok_pair.coherent && ok_res.verdict == MetrologyVerdict::PASS &&
          !stale_pair.coherent && stale_pair.reason == InvalidReason::STALE_MEASUREMENT) ? 0 : 1;
}
