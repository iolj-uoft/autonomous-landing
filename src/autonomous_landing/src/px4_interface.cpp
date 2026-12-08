#include "autonomous_landing/px4_interface.hpp"

#include <limits>

using namespace px4_msgs::msg;

namespace autonomous_landing
{

Px4Interface::Px4Interface(rclcpp::Node & node) : node_(node)
{
	const rmw_qos_profile_t profile = rmw_qos_profile_sensor_data;
	const auto qos = rclcpp::QoS(rclcpp::QoSInitialization(profile.history, 5), profile);

	local_position_sub_ = node_.create_subscription<VehicleLocalPosition>(
		"/fmu/out/vehicle_local_position", qos,
		[this](const VehicleLocalPosition::UniquePtr msg) {
			state_.pos = {msg->x, msg->y, msg->z};
			state_.vel = {msg->vx, msg->vy, msg->vz};
			state_.yaw = msg->heading;
			state_.position_valid = msg->xy_valid && msg->z_valid;

			// A reset moves the position by delta; undo it so displacements stay continuous
			if (xy_reset_counter_ >= 0 && msg->xy_reset_counter != xy_reset_counter_) {
				reset_offset_.x() += msg->delta_xy[0];
				reset_offset_.y() += msg->delta_xy[1];
			}
			if (z_reset_counter_ >= 0 && msg->z_reset_counter != z_reset_counter_) {
				reset_offset_.z() += msg->delta_z;
			}
			xy_reset_counter_ = msg->xy_reset_counter;
			z_reset_counter_ = msg->z_reset_counter;
			position_buf_.add(now_us(), state_.pos - reset_offset_);
		});

	// PX4 v1.14 doesn't bridge vehicle_land_detected; it auto-disarms after touchdown
	// (COM_DISARM_LAND), so a disarm while landing means we're on the ground.
	status_sub_ = node_.create_subscription<VehicleStatus>(
		"/fmu/out/vehicle_status", qos,
		[this](const VehicleStatus::UniquePtr msg) { state_.arming_state = msg->arming_state; });

	attitude_sub_ = node_.create_subscription<VehicleAttitude>(
		"/fmu/out/vehicle_attitude", qos,
		[this](const VehicleAttitude::UniquePtr msg) {
			// PX4 q is [w, x, y, z], body FRD -> NED
			attitude_buf_.add(now_us(), Eigen::Quaternionf(msg->q[0], msg->q[1], msg->q[2], msg->q[3]));
		});

	offboard_mode_pub_ = node_.create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
	setpoint_pub_ = node_.create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", 10);
	command_pub_ = node_.create_publisher<VehicleCommand>("/fmu/in/vehicle_command", 10);
}

uint64_t Px4Interface::now_us() const
{
	return node_.now().nanoseconds() / 1000;
}

std::optional<Eigen::Vector3f> Px4Interface::velocity_from_position(uint64_t window_us) const
{
	if (position_buf_.size() < 2 || window_us == 0) {
		return std::nullopt;
	}
	const uint64_t t1 = position_buf_.newest_us();
	if (t1 < position_buf_.oldest_us() + window_us) {
		return std::nullopt;
	}
	const auto p1 = position_buf_.at(t1);
	const auto p0 = position_buf_.at(t1 - window_us);
	if (!p1 || !p0) {
		return std::nullopt;
	}
	return Eigen::Vector3f((*p1 - *p0) / (static_cast<float>(window_us) * 1e-6f));
}

void Px4Interface::send_offboard_heartbeat(bool velocity, bool acceleration)
{
	OffboardControlMode msg{};
	msg.velocity = velocity;
	msg.acceleration = acceleration;
	msg.timestamp = now_us();
	offboard_mode_pub_->publish(msg);
}

void Px4Interface::send_velocity_setpoint(const Eigen::Vector3f & v_ned, float yaw)
{
	send_offboard_heartbeat(true, false);
	Eigen::Vector3f v = v_ned;
	const float speed = v.norm();
	if (speed > max_speed_) {
		v *= max_speed_ / speed;
	}
	const float nan = std::numeric_limits<float>::quiet_NaN();
	TrajectorySetpoint msg{};
	msg.position = {nan, nan, nan};
	msg.velocity = {v.x(), v.y(), v.z()};
	msg.yaw = yaw;
	msg.timestamp = now_us();
	setpoint_pub_->publish(msg);
}

void Px4Interface::send_acceleration_setpoint(const Eigen::Vector3f & a_ned, float yaw)
{
	send_offboard_heartbeat(false, true);
	const float nan = std::numeric_limits<float>::quiet_NaN();
	TrajectorySetpoint msg{};
	msg.position = {nan, nan, nan};
	msg.velocity = {nan, nan, nan};
	msg.acceleration = {a_ned.x(), a_ned.y(), a_ned.z()};
	msg.jerk = {nan, nan, nan};
	msg.yaw = yaw;
	msg.yawspeed = nan;
	msg.timestamp = now_us();
	setpoint_pub_->publish(msg);
}

void Px4Interface::set_offboard_mode()
{
	send_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);  // custom mode, PX4 main mode 6 = Offboard
}

void Px4Interface::arm()
{
	send_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f);
	RCLCPP_INFO(node_.get_logger(), "Arm command sent");
}

void Px4Interface::disarm()
{
	send_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0f);
	RCLCPP_INFO(node_.get_logger(), "Disarm command sent");
}

void Px4Interface::land()
{
	send_command(VehicleCommand::VEHICLE_CMD_NAV_LAND);
}

void Px4Interface::send_command(uint16_t command, float param1, float param2)
{
	VehicleCommand msg{};
	msg.param1 = param1;
	msg.param2 = param2;
	msg.command = command;
	msg.target_system = 1;
	msg.target_component = 1;
	msg.source_system = 1;
	msg.source_component = 1;
	msg.from_external = true;
	msg.timestamp = now_us();
	command_pub_->publish(msg);
}

}  // namespace autonomous_landing
