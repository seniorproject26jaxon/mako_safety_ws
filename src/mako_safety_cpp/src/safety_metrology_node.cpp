#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "mako_safety_cpp/metrology_verifier.hpp"
#include "mako_safety_cpp/ols_contract.hpp"

namespace mako_safety_cpp
{

class SafetyMetrologyNode : public rclcpp::Node
{
public:
  SafetyMetrologyNode()
  : rclcpp::Node("safety_metrology_node")
  {
    estimate_topic_ = declare_parameter<std::string>("estimate_topic", "/estimate_pose");
    reference_topic_ = declare_parameter<std::string>("reference_topic", "/reference_pose");
    anatomy_frame_ = declare_parameter<std::string>("anatomy_frame", "femur");
    tool_frame_ = declare_parameter<std::string>("tool_frame", "blunt_tip");
    min_quality_ = declare_parameter<double>("min_quality", OlsLocalizationSettings::kToolVisibilityThreshold);
    max_age_ms_ = declare_parameter<double>("max_age_ms", 250.0);
    max_skew_ms_ = declare_parameter<double>("max_skew_ms", 25.0);
    max_future_skew_ms_ = declare_parameter<double>("max_future_skew_ms", 50.0);
    max_translation_err_mm_ = declare_parameter<double>("max_translation_err_mm", 2.0);
    max_rotation_err_deg_ = declare_parameter<double>("max_rotation_err_deg", 2.0);
    eval_period_ms_ = declare_parameter<int>("eval_period_ms", 100);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort().durability_volatile();

    est_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      estimate_topic_, qos,
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        latest_est_ = to_evidence(*msg, EvidenceSource::INDEPENDENT_PERCEPTION, this->now());
      });

    ref_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      reference_topic_, qos,
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        latest_ref_ = to_evidence(*msg, EvidenceSource::FP8000_REFERENCE, this->now());
      });

    timer_ = create_wall_timer(
      std::chrono::milliseconds(eval_period_ms_),
      std::bind(&SafetyMetrologyNode::on_timer, this));

    RCLCPP_INFO(
      get_logger(),
      "safety_metrology_node started (est=%s, ref=%s, anatomy=%s, tool=%s)",
      estimate_topic_.c_str(), reference_topic_.c_str(), anatomy_frame_.c_str(), tool_frame_.c_str());
  }

private:
  PoseEvidence to_evidence(
    const geometry_msgs::msg::PoseStamped & msg,
    EvidenceSource src,
    const rclcpp::Time & recv_time) const
  {
    PoseEvidence ev;
    ev.sequence_id = ++seq_counter_;
    ev.source = src;
    ev.capture_time = rclcpp::Time(msg.header.stamp, this->get_clock()->get_clock_type());
    ev.receive_time = recv_time;
    ev.anatomy_frame_id = anatomy_frame_;
    ev.tool_frame_id = tool_frame_;
    ev.tracking_valid = true;
    ev.quality = 1.0;

    Eigen::Quaterniond q(
      msg.pose.orientation.w,
      msg.pose.orientation.x,
      msg.pose.orientation.y,
      msg.pose.orientation.z);
    const double norm = q.norm();
    const bool finite_xyz =
      std::isfinite(msg.pose.position.x) &&
      std::isfinite(msg.pose.position.y) &&
      std::isfinite(msg.pose.position.z);
    const bool finite_q =
      std::isfinite(q.w()) && std::isfinite(q.x()) &&
      std::isfinite(q.y()) && std::isfinite(q.z()) && norm > 1e-9;

    ev.T_A_T = Eigen::Isometry3d::Identity();
    ev.T_A_T.translation() = Eigen::Vector3d(
      msg.pose.position.x * 1000.0,
      msg.pose.position.y * 1000.0,
      msg.pose.position.z * 1000.0);
    if (finite_q) {
      q.normalize();
      ev.T_A_T.linear() = q.toRotationMatrix();
    } else {
      ev.T_A_T.linear() = Eigen::Matrix3d::Zero();
    }
    ev.transform_valid = finite_xyz && finite_q;
    return ev;
  }

  void on_timer()
  {
    const rclcpp::Time now = this->now();
    ValidityPolicy vpol;
    vpol.max_measurement_age_ms = max_age_ms_;
    vpol.max_pairing_skew_ms = max_skew_ms_;
    vpol.future_timestamp_tolerance_ms = max_future_skew_ms_;
    vpol.minimum_quality = min_quality_;

    if (!latest_est_.has_value() || !latest_ref_.has_value()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Waiting for streams (est=%d, ref=%d) reason=%s",
        latest_est_.has_value() ? 1 : 0,
        latest_ref_.has_value() ? 1 : 0,
        invalid_reason_to_string(InvalidReason::MISSING_MEASUREMENT));
      return;
    }

    const PairingResult paired = buildCoherentPair(*latest_est_, *latest_ref_, vpol);
    if (!paired.coherent || !paired.pair.has_value()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Pair INVALID: reason=%s",
        invalid_reason_to_string(paired.reason));
      return;
    }

    MetrologyPolicy mpol;
    mpol.max_translation_err_mm = max_translation_err_mm_;
    mpol.max_rotation_err_deg = max_rotation_err_deg_;

    const MetrologyResult mres = verifyMetrology(
      *paired.pair, mpol, prev_est_pose_.has_value() ? &(*prev_est_pose_) : nullptr);
    prev_est_pose_ = paired.pair->estimate.T_A_T;

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Metrology verdict=%s reason=%s d_pos=%.3fmm d_rot=%.3fdeg skew=%.2fms",
      metrology_verdict_to_string(mres.verdict),
      invalid_reason_to_string(mres.reason),
      mres.translation_err_mm,
      mres.rotation_err_deg,
      mres.temporal_skew_ms);
  }

  std::string estimate_topic_;
  std::string reference_topic_;
  std::string anatomy_frame_;
  std::string tool_frame_;
  double min_quality_{0.8};
  double max_age_ms_{250.0};
  double max_skew_ms_{25.0};
  double max_future_skew_ms_{50.0};
  double max_translation_err_mm_{2.0};
  double max_rotation_err_deg_{2.0};
  int eval_period_ms_{100};
  mutable uint64_t seq_counter_{0};

  std::optional<PoseEvidence> latest_est_;
  std::optional<PoseEvidence> latest_ref_;
  std::optional<Eigen::Isometry3d> prev_est_pose_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr est_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr ref_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace mako_safety_cpp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mako_safety_cpp::SafetyMetrologyNode>());
  rclcpp::shutdown();
  return 0;
}
