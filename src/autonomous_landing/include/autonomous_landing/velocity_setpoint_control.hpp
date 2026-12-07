#pragma once

#include <rclcpp/rclcpp.hpp>

#include <Eigen/Core>

#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include "autonomous_landing/mission_phase.hpp"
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
	float search_timeout_s{120.f};           ///< no pad while patrolling this long -> NAV_LAND in place
	float max_coast_s{1.0f};                 ///< fly on the filter prediction this long without detections
	float lost_climb_s{2.f};                 ///< pad lost this long -> climb to reacquire
	float lost_abort_s{15.f};                ///< pad lost this long -> NAV_LAND in place
	float climb_rate{0.3f};                  ///< reacquire climb speed [m/s]
	float search_alt{5.0f};                  ///< max reacquire altitude above the origin [m]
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

	/// PID velocity setpoint towards wp, facing the direction of travel
	void fly_to(const Eigen::Vector3f & wp);
	bool reached(const Eigen::Vector3f & wp) const;
	float seconds_since(uint64_t t_us) const;
	uint64_t now_us() const;

	MissionConfig mission_;
	PadLandingConfig landing_;
	PatrolConfig patrol_;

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

	// Pad landing
	uint64_t pad_last_seen_us_{0};  ///< last tick with a valid pad estimate

	rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace autonomous_landing
