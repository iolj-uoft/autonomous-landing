#include "autonomous_landing/pad_tracker.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace autonomous_landing
{

namespace
{
/// NED -> level frame (x fwd, y right, z down): rotate by -yaw about the vertical
Eigen::Vector3f ned_to_level(const Eigen::Vector3f & v, float yaw)
{
	return Eigen::AngleAxisf(-yaw, Eigen::Vector3f::UnitZ()) * v;
}
}  // namespace

PadTracker::PadTracker(rclcpp::Node & node, const Px4Interface & px4, const PadTrackerConfig & cfg)
: node_(node), px4_(px4), cfg_(cfg), kf_(cfg.kf), tilt_(cfg.tilt_kf),
  deck_level_(cfg.deck_mean_tau_s, cfg.deck_peak_tau_s)
{
	tf_sub_ = node_.create_subscription<tf2_msgs::msg::TFMessage>(
		"/tf", rclcpp::QoS(100),
		[this](const tf2_msgs::msg::TFMessage::UniquePtr msg) { on_tf(*msg); });

	raw_level_pub_ = node_.create_publisher<geometry_msgs::msg::PointStamped>("~/pad_level", 10);
	raw_ned_rel_pub_ = node_.create_publisher<geometry_msgs::msg::PointStamped>("~/pad_ned_rel", 10);
	est_ned_rel_pub_ = node_.create_publisher<geometry_msgs::msg::PointStamped>("~/pad_estimate", 10);
	est_level_pub_ = node_.create_publisher<geometry_msgs::msg::PointStamped>("~/pad_estimate_level", 10);
	deck_tilt_pub_ = node_.create_publisher<geometry_msgs::msg::PointStamped>("~/deck_tilt", 10);
	deck_level_pub_ = node_.create_publisher<geometry_msgs::msg::PointStamped>("~/deck_level", 10);
}

uint64_t PadTracker::now_us() const
{
	return node_.now().nanoseconds() / 1000;
}

std::optional<Eigen::Vector3d> PadTracker::drone_pos(uint64_t t_us) const
{
	const PositionBuffer & pos = px4_.position_history();
	if (pos.empty()) {
		return std::nullopt;
	}
	const auto p = pos.at(std::min(t_us, pos.newest_us()));
	return p ? std::optional<Eigen::Vector3d>(p->cast<double>()) : std::nullopt;
}

void PadTracker::on_tf(const tf2_msgs::msg::TFMessage & msg)
{
	const AttitudeBuffer & attitude = px4_.attitude_history();

	for (const auto & tf : msg.transforms) {
		if (tf.child_frame_id != cfg_.tag_frame || tf.header.frame_id != cfg_.camera_frame) {
			continue;
		}

		const int64_t stamp_us = static_cast<int64_t>(tf.header.stamp.sec) * 1'000'000 +
			tf.header.stamp.nanosec / 1000;
		const int64_t t_exp = stamp_us - cfg_.camera_delay_us;  // exposure time
		const auto q_att = t_exp > 0 ? attitude.at(static_cast<uint64_t>(t_exp)) : std::nullopt;

		if (!q_att) {
			// Never fall back to the latest attitude: that is exactly the error we want to avoid
			++dropped_detections_;
			if (attitude.empty()) {
				RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
					"Tag detection dropped: no attitude received yet");
			} else {
				const double ahead_ms = (static_cast<double>(t_exp) - static_cast<double>(attitude.newest_us())) * 1e-3;
				const double behind_ms = (static_cast<double>(attitude.oldest_us()) - static_cast<double>(t_exp)) * 1e-3;
				RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
					"Tag detection outside attitude buffer (%d dropped): image is %.1f ms %s. "
					"Check camera_delay_us (scripts/check_time_sync.py) and that images are re-stamped.",
					dropped_detections_, ahead_ms > 0 ? ahead_ms : behind_ms,
					ahead_ms > 0 ? "newer than the newest attitude" : "older than the oldest attitude");
			}
			continue;
		}

		const auto & tr = tf.transform.translation;
		const auto & rq = tf.transform.rotation;
		const PadMeasurement m = derotate(
			Eigen::Vector3f(tr.x, tr.y, tr.z), Eigen::Quaternionf(rq.w, rq.x, rq.y, rq.z), *q_att);

		publish_point(*raw_level_pub_, tf.header.stamp, "level_body", m.p_level);
		publish_point(*raw_ned_rel_pub_, tf.header.stamp, "ned_rel", m.p_ned_rel);

		const uint64_t t_now = now_us();
		const auto p_now = drone_pos(t_now);
		const auto p_exp = drone_pos(static_cast<uint64_t>(t_exp));
		if (!p_now || !p_exp) {
			RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
				"Tag detection not fused: no local position at the image time");
			continue;
		}

		using R = PadKalmanFilter::UpdateResult;
		const R result = kf_.update(t_now, static_cast<uint64_t>(t_exp), m.p_ned_rel.cast<double>(), *p_now, *p_exp);
		switch (result) {
			case R::Initialized:
				RCLCPP_INFO(node_.get_logger(), "Pad filter initialised at fwd %.2f right %.2f below %.2f m",
					m.p_level.x(), m.p_level.y(), m.p_level.z());
				break;
			case R::Reinitialized:
				RCLCPP_WARN(node_.get_logger(), "Pad filter re-initialised (stale or repeated outliers)");
				break;
			case R::Rejected:
				RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000,
					"Tag detection rejected as outlier (NIS %.1f)", kf_.last_nis());
				break;
			case R::Accepted:
				break;
		}
		if (result != R::Rejected) {
			// Deck tilt at the exposure time; the tilt filter has its own outlier gate (PnP flips)
			tilt_.update(static_cast<uint64_t>(t_exp), m.deck_tilt.cast<double>());
		}

		RCLCPP_DEBUG_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000,
			"pad raw level=(%.2f, %.2f, %.2f) m, pad tilt=%.1f deg",
			m.p_level.x(), m.p_level.y(), m.p_level.z(), m.pad_tilt_rad * 180.0f / static_cast<float>(M_PI));
	}
}

std::optional<PadEstimate> PadTracker::estimate(float max_coast_s)
{
	const uint64_t t = now_us();
	if (kf_.since_update_s(t) > max_coast_s) {
		return std::nullopt;
	}
	if (const auto p = drone_pos(t)) {
		kf_.predict(t, *p);
	}

	PadEstimate e;
	e.p_rel_ned = kf_.p_rel().cast<float>();
	e.p_level = ned_to_level(e.p_rel_ned, px4_.state().yaw);
	e.v_pad_ned = kf_.v_pad().cast<float>();
	e.sigma_xy = static_cast<float>(kf_.sigma_xy());
	e.since_update_s = static_cast<float>(kf_.since_update_s(t));

	e.deck_z_ned = px4_.state().pos.z() + e.p_rel_ned.z();
	e.deck_vz_ned = e.v_pad_ned.z();
	deck_level_.update(t, e.deck_z_ned);
	e.deck_mean_z = deck_level_.mean_z();
	e.deck_peak_rise = deck_level_.peak_rise();
	tilt_.predict(t);
	e.tilt_valid = tilt_.initialized() && tilt_.since_update_s(t) < max_coast_s;
	e.deck_tilt = tilt_.angle().cast<float>();
	e.deck_tilt_rate = tilt_.rate().cast<float>();

	const auto stamp = node_.now();
	publish_point(*est_ned_rel_pub_, stamp, "ned_rel", e.p_rel_ned);
	publish_point(*est_level_pub_, stamp, "level_body", e.p_level);
	constexpr float kDeg = 180.0f / static_cast<float>(M_PI);
	publish_point(*deck_tilt_pub_, stamp, "deck_tilt_deg",
		Eigen::Vector3f(e.deck_tilt.x() * kDeg, e.deck_tilt.y() * kDeg, e.deck_tilt.norm() * kDeg));
	publish_point(*deck_level_pub_, stamp, "deck_level",
		Eigen::Vector3f(e.deck_z_ned, e.deck_mean_z, e.deck_vz_ned));
	return e;
}

void PadTracker::publish_point(rclcpp::Publisher<geometry_msgs::msg::PointStamped> & pub,
			       const builtin_interfaces::msg::Time & stamp, const char * frame, const Eigen::Vector3f & p)
{
	geometry_msgs::msg::PointStamped msg;
	msg.header.stamp = stamp;
	msg.header.frame_id = frame;
	msg.point.x = p.x();
	msg.point.y = p.y();
	msg.point.z = p.z();
	pub.publish(msg);
}

}  // namespace autonomous_landing
