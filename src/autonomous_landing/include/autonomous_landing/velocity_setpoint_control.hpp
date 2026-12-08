#pragma once

#include <rclcpp/rclcpp.hpp>

#include <Eigen/Core>

#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>

#include "autonomous_landing/deck_motion.hpp"
#include "autonomous_landing/landing_reference.hpp"
#include "autonomous_landing/mission_phase.hpp"
#include "autonomous_landing/robust_controller.hpp"
#include "autonomous_landing/pad_landing_controller.hpp"
#include "autonomous_landing/patrol.hpp"
#include "autonomous_landing/pad_tracker.hpp"
#include "autonomous_landing/px4_interface.hpp"
#include "autonomous_landing/velocity_pid.hpp"

namespace autonomous_landing
{

struct MissionConfig
{
	std::vector<Eigen::Vector3f> waypoints;  ///< NED [m]
	float acceptance_radius{0.3f};           ///< [m]
	int hold_ticks{10};                      ///< ticks inside the radius before advancing (~1 s)
	int prestream_ticks{10};                 ///< setpoints sent before switching to Offboard
	bool precision_land{true};               ///< false: plain NAV_LAND after the waypoints
	float search_timeout_s{120.f};           ///< no pad while patrolling (after patrol_laps) this long -> NAV_LAND in place
	float patrol_laps{0.f};                  ///< laps to fly before landing on the pad is allowed (0: land as soon as seen)
	float max_coast_s{1.0f};                 ///< fly on the filter prediction this long without detections
	float lost_climb_s{2.f};                 ///< pad lost this long -> climb to reacquire
	float lost_abort_s{15.f};                ///< pad lost this long -> NAV_LAND in place
	float climb_rate{0.3f};                  ///< reacquire climb speed [m/s]
	float search_alt{5.0f};                  ///< max reacquire altitude above the origin [m]
};

/// Landing on a moving platform (Xia et al. 2022): approach -> hold -> descend in a window
struct RobustLandingConfig
{
	bool enabled{true};              ///< false: the static-pad PadLanding controller instead
	float hold_height{2.0f};         ///< h: hold height above the deck's mean level [m]
	float approach_time{5.0f};       ///< t_a: quartic approach duration [s]
	float descent_time{4.0f};        ///< t_l: blend from the hold height to handover_height above the deck [s]
	int blend_order{2};              ///< n in l(t), >= 2
	float heave_bound{0.3f};         ///< largest deck rise above its mean [m]; hold_height must exceed it (eq. 7)
	float min_hold_s{1.0f};          ///< hold at least this long before descending (estimates settle) [s]
	float handover_height{0.5f};     ///< descent ends here above the deck, following its heave; then PX4 land mode [m]
	float abort_error{0.4f};         ///< horizontal error while descending -> back to approach [m]
	bool velocity_from_position{true};  ///< drone velocity from position (ROS clock; Isaac Sim) or PX4's (hardware)
	LandingWindowConfig window;
	RobustControllerConfig controller;

	/// Throws std::invalid_argument on inconsistent settings
	void validate() const;
};

/**
 * @brief Offboard mission node: waypoints, then precision landing on the AprilTag pad.
 *
 * Waits for a valid local position, streams setpoints, switches to Offboard and arms, flies
 * the waypoint list with a PID velocity controller, then patrols a circle around the last
 * waypoint until it sees the pad, centres over
 * it and descends on the filtered pad position (PadTracker), and hands over to PX4's land
 * mode just above it. Parameters: config/landing.yaml.
 *
 * With robust_landing.enabled the landing follows Xia et al. 2022 for a moving (heaving,
 * swaying) platform instead: PadApproach (quartic to the hold height) -> PadHold (track the pad
 * horizontally, hold above the deck's mean level) -> PadDescend (when the landing window
 * opens, blend the reference onto the deck) -> PX4 land mode, using the saturated
 * acceleration controller with a dynamics estimator (robust_controller.hpp).
 *
 * Pieces: Px4Interface (PX4 I/O), PadTracker (detections -> Kalman filter),
 * compute_pad_landing (velocity command), VelocityPid (waypoints).
 */
class VelocitySetpointControl : public rclcpp::Node
{
public:
	VelocitySetpointControl();

private:
	// Parameters
	void load_parameters(PadTrackerConfig & tracker_cfg);

	// State machine (on_timer runs at 10 Hz)
	void on_timer();
	void transition_to(Phase next);
	void step_waypoints();
	void step_patrol();
	void step_pad_landing();
	void step_robust_landing();
	/// No pad estimate: hover, climb after lost_climb_s, land in place after lost_abort_s
	void handle_pad_lost();
	std::optional<Eigen::Vector3f> drone_velocity() const;

	/// PID velocity setpoint towards wp, facing the direction of travel
	void fly_to(const Eigen::Vector3f & wp);
	bool reached(const Eigen::Vector3f & wp) const;
	float seconds_since(uint64_t t_us) const;
	uint64_t now_us() const;

	MissionConfig mission_;
	PadLandingConfig landing_;
	PatrolConfig patrol_;
	RobustLandingConfig robust_cfg_;
	double control_rate_hz_{50.0};
	float max_speed_{6.0f};          ///< cap on every velocity setpoint [m/s]

	std::unique_ptr<Px4Interface> px4_;
	std::unique_ptr<PadTracker> pad_tracker_;

	Phase phase_{Phase::WaitForEstimate};
	uint64_t phase_start_us_{0};

	// Waypoints
	VelocityPid pid_;
	uint64_t last_pid_us_{0};
	size_t wp_index_{0};
	int hold_ticks_{0};
	int prestream_count_{0};
	float yaw_sp_{NAN};

	// Patrol
	float patrol_yaw_{0.f};  ///< heading held while patrolling (camera looks down; turning only blurs)
	float patrol_travelled_rad_{0.f};  ///< angle flown along the circle so far
	float patrol_last_angle_{NAN};
	uint64_t search_start_us_{0};      ///< when the required laps were done and the pad search began

	// Pad landing
	uint64_t pad_last_seen_us_{0};  ///< last tick with a valid pad estimate
	bool pad_lost_{false};

	// Moving-platform landing
	std::unique_ptr<RobustPositionController> robust_;
	QuarticApproach approach_;
	bool approach_planned_{false};
	float descent_z_hold_{0.f};     ///< hold level the descent blends away from (NED) [m]
	uint64_t last_robust_us_{0};
	rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr reference_pub_;
	rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr accel_pub_;
	rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr u_hat_pub_;

	rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace autonomous_landing
