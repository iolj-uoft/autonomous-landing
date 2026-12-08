#pragma once

#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <Eigen/Core>

#include <cstdint>
#include <optional>
#include <string>

#include "autonomous_landing/deck_motion.hpp"
#include "autonomous_landing/pad_kalman_filter.hpp"
#include "autonomous_landing/px4_interface.hpp"

namespace autonomous_landing
{

struct PadTrackerConfig
{
	std::string camera_frame{"camera"};
	std::string tag_frame{"landing_pad"};
	int64_t camera_delay_us{0};  ///< exposure happens this long before the image stamp
	PadKfConfig kf;
	TiltKfConfig tilt_kf;
	float deck_mean_tau_s{5.f};   ///< low-pass time constant of the deck's mean level [s]
	float deck_peak_tau_s{20.f};  ///< decay of the deck's peak rise above its mean [s]
};

/// Filtered pad position relative to the drone
struct PadEstimate
{
	Eigen::Vector3f p_rel_ned;   ///< pad - drone, NED [m]; z = height of the camera above the pad
	Eigen::Vector3f p_level;     ///< same, in the level frame (x fwd, y right, z down) [m]
	Eigen::Vector3f v_pad_ned;   ///< pad velocity, NED [m/s]
	float sigma_xy;              ///< horizontal 1-sigma [m]
	float since_update_s;        ///< time since the last accepted detection [s]

	// Deck motion (moving platform)
	float deck_z_ned;            ///< deck (tag) height in the local frame, NED [m]
	float deck_vz_ned;           ///< deck vertical velocity, NED (positive = moving down) [m/s]
	float deck_mean_z;           ///< deck mean level, NED [m]
	float deck_peak_rise;        ///< largest recent rise of the deck above its mean [m]
	bool tilt_valid;             ///< tilt filter initialised and recently updated
	Eigen::Vector2f deck_tilt;   ///< roll about north, pitch about east [rad]
	Eigen::Vector2f deck_tilt_rate;  ///< [rad/s]
};

/**
 * @brief AprilTag detections in, filtered relative pad position out.
 *
 * Each camera->tag transform from apriltag_ros is matched with the attitude at the exposure
 * time (image stamp - camera_delay_us), derotated into NED (time_sync.hpp) and fused into a
 * Kalman filter that is propagated with the drone's displacement between detections.
 *
 * Publishes (for plotting / debugging):
 *   ~/pad_level          raw detection, level frame
 *   ~/pad_ned_rel        raw detection, NED relative
 *   ~/pad_estimate       filtered, NED relative (on every estimate() call)
 *   ~/pad_estimate_level filtered, level frame
 *   ~/deck_tilt          filtered deck roll, pitch, |tilt| [deg] (x, y, z)
 *   ~/deck_level         deck height, its mean level (NED) [m], deck vertical velocity [m/s] (x, y, z)
 */
class PadTracker
{
public:
	PadTracker(rclcpp::Node & node, const Px4Interface & px4, const PadTrackerConfig & cfg);

	/// Filter state predicted to now; nullopt if never initialised or not updated for max_coast_s
	std::optional<PadEstimate> estimate(float max_coast_s);

	void reset() { kf_.reset(); tilt_.reset(); deck_level_.reset(); }

private:
	void on_tf(const tf2_msgs::msg::TFMessage & msg);
	void publish_point(rclcpp::Publisher<geometry_msgs::msg::PointStamped> & pub,
			   const builtin_interfaces::msg::Time & stamp, const char * frame, const Eigen::Vector3f & p);
	uint64_t now_us() const;
	/// Drone position at t_us from the position history; times after the newest sample hold
	/// the newest (local position arrives at ~50 Hz). nullopt if not available.
	std::optional<Eigen::Vector3d> drone_pos(uint64_t t_us) const;

	rclcpp::Node & node_;
	const Px4Interface & px4_;
	PadTrackerConfig cfg_;
	PadKalmanFilter kf_;
	TiltEstimator tilt_;
	DeckLevelMonitor deck_level_;
	int dropped_detections_{0};

	rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
	rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr raw_level_pub_;
	rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr raw_ned_rel_pub_;
	rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr est_ned_rel_pub_;
	rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr est_level_pub_;
	rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr deck_tilt_pub_;
	rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr deck_level_pub_;
};

}  // namespace autonomous_landing
