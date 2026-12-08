#pragma once

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>

#include <Eigen/Core>

#include <cstdint>
#include <optional>

#include "autonomous_landing/time_sync.hpp"

namespace autonomous_landing
{

/// Latest vehicle state from PX4
struct VehicleState
{
	Eigen::Vector3f pos{Eigen::Vector3f::Zero()};  ///< local position NED [m]
	Eigen::Vector3f vel{Eigen::Vector3f::Zero()};  ///< velocity NED [m/s]
	float yaw{0.0f};                               ///< heading [rad]
	bool position_valid{false};
	uint8_t arming_state{px4_msgs::msg::VehicleStatus::ARMING_STATE_INIT};

	bool disarmed() const { return arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_STANDBY; }
};

/**
 * @brief All PX4 I/O over the uXRCE-DDS bridge: vehicle state in, offboard setpoints and
 * commands out.
 *
 * Attitude and position samples are kept in short histories keyed by their ROS arrival time,
 * so tag detections can be matched with the attitude/position at the camera exposure time.
 * The position history is made continuous across PX4 estimator resets (delta_xy / delta_z). PX4's own
 * timestamps are not used: with the sim in lockstep, PX4 counts sim time and the bridge
 * re-syncs it to ROS time once per PX4 second, so the converted timestamps jump.
 */
class Px4Interface
{
public:
	explicit Px4Interface(rclcpp::Node & node);

	const VehicleState & state() const { return state_; }
	const AttitudeBuffer & attitude_history() const { return attitude_buf_; }
	/// Local position NED without estimator reset jumps (for displacements only, not absolute positions)
	const PositionBuffer & position_history() const { return position_buf_; }

	/**
	 * @brief Drone velocity (NED) from the position history over the last window_us, i.e. on the
	 * ROS clock like the pad filter. PX4's own velocity is per sim-second, and Isaac Sim runs
	 * slower than real time. nullopt until the history covers the window.
	 */
	std::optional<Eigen::Vector3f> velocity_from_position(uint64_t window_us = 50'000) const;

	/// Each setpoint also sends the offboard heartbeat with the matching control mode; one of
	/// them must be streamed (>2 Hz) while in Offboard.
	/// Velocity setpoints are scaled down to at most max_speed (see set_max_speed)
	void send_velocity_setpoint(const Eigen::Vector3f & v_ned, float yaw);
	/// Upper bound on the magnitude of every velocity setpoint [m/s]
	void set_max_speed(float v) { max_speed_ = v; }
	/// Acceleration setpoint (NED, without gravity: PX4 adds the hover thrust)
	void send_acceleration_setpoint(const Eigen::Vector3f & a_ned, float yaw);

	void set_offboard_mode();
	void arm();
	void disarm();
	void land();

private:
	void send_offboard_heartbeat(bool velocity, bool acceleration);
	void send_command(uint16_t command, float param1 = 0.0f, float param2 = 0.0f);
	uint64_t now_us() const;

	rclcpp::Node & node_;
	VehicleState state_;
	AttitudeBuffer attitude_buf_;
	PositionBuffer position_buf_;
	float max_speed_{6.0f};
	Eigen::Vector3f reset_offset_{Eigen::Vector3f::Zero()};  ///< sum of PX4 position reset deltas
	int xy_reset_counter_{-1};
	int z_reset_counter_{-1};

	rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_position_sub_;
	rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
	rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr attitude_sub_;
	rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_mode_pub_;
	rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr setpoint_pub_;
	rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_pub_;
};

}  // namespace autonomous_landing
