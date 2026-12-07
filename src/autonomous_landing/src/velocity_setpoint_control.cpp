#include "autonomous_landing/velocity_setpoint_control.hpp"

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <string>

using namespace std::chrono_literals;

namespace autonomous_landing
{

VelocitySetpointControl::VelocitySetpointControl() : Node("velocity_setpoint_control")
{
	PadTrackerConfig tracker_cfg;
	load_parameters(tracker_cfg);

	px4_ = std::make_unique<Px4Interface>(*this);
	pad_tracker_ = std::make_unique<PadTracker>(*this, *px4_, tracker_cfg);

	timer_ = create_wall_timer(100ms, [this]() { on_timer(); });
}

// ------------------------------------------------------------------------------------------
// Parameters (defaults = the config structs' defaults; see config/landing.yaml)
// ------------------------------------------------------------------------------------------

void VelocitySetpointControl::load_parameters(PadTrackerConfig & tracker_cfg)
{
	auto param = [this](const std::string & name, auto default_value) {
		return declare_parameter(name, default_value);
	};
	auto paramf = [&](const std::string & name, float default_value) {
		return static_cast<float>(param(name, static_cast<double>(default_value)));
	};

	// Mission
	const std::vector<double> wp_flat = param("mission.waypoints", std::vector<double>{
		0.0, 0.0, -5.0,
		5.0, 0.0, -5.0,
		5.0, 5.0, -5.0,
		0.0, 5.0, -5.0,
		0.0, 0.0, -5.0});
	if (wp_flat.empty() || wp_flat.size() % 3 != 0) {
		throw std::invalid_argument("mission.waypoints must be a non-empty flat list of x, y, z (NED)");
	}
	for (size_t i = 0; i < wp_flat.size(); i += 3) {
		mission_.waypoints.emplace_back(wp_flat[i], wp_flat[i + 1], wp_flat[i + 2]);
	}
	mission_.acceptance_radius = paramf("mission.acceptance_radius", mission_.acceptance_radius);
	mission_.precision_land = param("mission.precision_land", mission_.precision_land);
	mission_.search_timeout_s = paramf("mission.search_timeout_s", mission_.search_timeout_s);
	mission_.max_coast_s = paramf("mission.max_coast_s", mission_.max_coast_s);
	mission_.lost_climb_s = paramf("mission.lost_climb_s", mission_.lost_climb_s);
	mission_.lost_abort_s = paramf("mission.lost_abort_s", mission_.lost_abort_s);
	mission_.climb_rate = paramf("mission.climb_rate", mission_.climb_rate);
	mission_.search_alt = paramf("mission.search_alt", mission_.search_alt);

	// Patrol around the last waypoint
	patrol_.radius = paramf("patrol.radius", patrol_.radius);
	patrol_.speed = paramf("patrol.speed", patrol_.speed);
	patrol_.clockwise = param("patrol.clockwise", patrol_.clockwise);
	if (patrol_.radius < 0.f || patrol_.speed <= 0.f) {
		throw std::invalid_argument("patrol.radius must be >= 0 and patrol.speed > 0");
	}

	// Landing controller
	landing_.kp_xy = paramf("pad_landing.kp_xy", landing_.kp_xy);
	landing_.v_xy_max = paramf("pad_landing.v_xy_max", landing_.v_xy_max);
	landing_.descend_gain = paramf("pad_landing.descend_gain", landing_.descend_gain);
	landing_.descend_min = paramf("pad_landing.descend_min", landing_.descend_min);
	landing_.descend_max = paramf("pad_landing.descend_max", landing_.descend_max);
	landing_.align_min = paramf("pad_landing.align_min", landing_.align_min);
	landing_.align_ratio = paramf("pad_landing.align_ratio", landing_.align_ratio);
	landing_.commit_height = paramf("pad_landing.commit_height", landing_.commit_height);
	landing_.commit_error = paramf("pad_landing.commit_error", landing_.commit_error);
	landing_.commit_sigma = paramf("pad_landing.commit_sigma", landing_.commit_sigma);

	// Detection input
	tracker_cfg.camera_frame = param("camera_frame", tracker_cfg.camera_frame);
	tracker_cfg.tag_frame = param("tag_frame", tracker_cfg.tag_frame);
	tracker_cfg.camera_delay_us = param("camera_delay_us", tracker_cfg.camera_delay_us);

	// Kalman filter
	auto & kf = tracker_cfg.kf;
	kf.sigma_drone_vel = param("pad_kf.sigma_drone_vel", kf.sigma_drone_vel);
	kf.sigma_pad_acc = param("pad_kf.sigma_pad_acc", kf.sigma_pad_acc);
	kf.sigma_meas_xy0 = param("pad_kf.sigma_meas_xy0", kf.sigma_meas_xy0);
	kf.sigma_meas_xy_per_m = param("pad_kf.sigma_meas_xy_per_m", kf.sigma_meas_xy_per_m);
	kf.sigma_meas_z0 = param("pad_kf.sigma_meas_z0", kf.sigma_meas_z0);
	kf.sigma_meas_z_per_m = param("pad_kf.sigma_meas_z_per_m", kf.sigma_meas_z_per_m);
	kf.init_sigma_pad_vel = param("pad_kf.init_sigma_pad_vel", kf.init_sigma_pad_vel);
	kf.gate_chi2 = param("pad_kf.gate_chi2", kf.gate_chi2);
	kf.max_consecutive_rejects = static_cast<int>(param("pad_kf.max_consecutive_rejects",
		static_cast<int64_t>(kf.max_consecutive_rejects)));
	kf.reset_after_s = param("pad_kf.reset_after_s", kf.reset_after_s);

	RCLCPP_INFO(get_logger(), "%zu waypoints, precision_land=%s, camera_delay_us=%ld",
		mission_.waypoints.size(), mission_.precision_land ? "true" : "false",
		static_cast<long>(tracker_cfg.camera_delay_us));
}

// ------------------------------------------------------------------------------------------
// State machine
// ------------------------------------------------------------------------------------------

void VelocitySetpointControl::on_timer()
{
	// PX4 needs offboard_control_mode + trajectory_setpoint streamed continuously while in Offboard
	const bool offboard = phase_ != Phase::Landing && phase_ != Phase::Done && phase_ != Phase::Abort;
	if (offboard) {
		px4_->send_offboard_heartbeat();
	}

	switch (phase_) {
		case Phase::WaitForEstimate:
			fly_to(mission_.waypoints[wp_index_]);
			if (px4_->state().position_valid) {
				transition_to(Phase::Prestream);
			}
			break;

		case Phase::Prestream:
			fly_to(mission_.waypoints[wp_index_]);
			if (++prestream_count_ >= mission_.prestream_ticks) {
				transition_to(Phase::Arming);
			}
			break;

		case Phase::Arming:
			fly_to(mission_.waypoints[wp_index_]);
			transition_to(Phase::Waypoints);
			break;

		case Phase::Waypoints:
			step_waypoints();
			break;

		case Phase::Patrol:
			step_patrol();
			break;

		case Phase::PadLanding:
			step_pad_landing();
			break;

		case Phase::Landing:
			if (px4_->state().disarmed()) {
				transition_to(Phase::Done);
			}
			break;

		case Phase::Done:
		case Phase::Abort:
			break;
	}
}

void VelocitySetpointControl::transition_to(Phase next)
{
	RCLCPP_INFO(get_logger(), "Phase: %s -> %s", to_str(phase_), to_str(next));
	phase_ = next;
	phase_start_us_ = now_us();

	// One-shot actions on entering a phase
	switch (next) {
		case Phase::Arming:
			px4_->set_offboard_mode();
			px4_->arm();
			break;

		case Phase::Waypoints:
			pid_.reset_integral_error();  // discard the integral built up while sitting on the ground
			hold_ticks_ = 0;
			break;

		case Phase::Patrol:
			patrol_yaw_ = px4_->state().yaw;
			break;

		case Phase::PadLanding:
			yaw_sp_ = px4_->state().yaw;  // hold the heading: turning would swing the tag around the image
			pad_last_seen_us_ = now_us();
			break;

		case Phase::Landing:
			px4_->land();
			break;

		case Phase::Done:
			RCLCPP_INFO(get_logger(), "Mission complete!");
			break;

		default:
			break;
	}
}

void VelocitySetpointControl::step_waypoints()
{
	fly_to(mission_.waypoints[wp_index_]);

	if (!px4_->state().position_valid || !reached(mission_.waypoints[wp_index_])) {
		hold_ticks_ = 0;
		return;
	}
	if (++hold_ticks_ < mission_.hold_ticks) {
		return;
	}
	hold_ticks_ = 0;

	if (wp_index_ + 1 < mission_.waypoints.size()) {
		wp_index_++;
		pid_.reset_integral_error();  // prevent windup carrying over to the next leg
		RCLCPP_INFO(get_logger(), "Waypoint reached -> going to %zu", wp_index_);
	} else if (mission_.precision_land) {
		RCLCPP_INFO(get_logger(), "Waypoints done, patrolling a %.1f m circle around the last one "
			"to find the landing pad", patrol_.radius);
		transition_to(Phase::Patrol);
	} else {
		RCLCPP_INFO(get_logger(), "Mission complete, landing!");
		transition_to(Phase::Landing);
	}
}

void VelocitySetpointControl::step_patrol()
{
	// Checked first: if the pad is already in view at the last waypoint, land straight away
	if (const auto est = pad_tracker_->estimate(mission_.max_coast_s)) {
		RCLCPP_INFO(get_logger(), "Pad found %.1f m ahead, %.1f m right, %.1f m below",
			est->p_level.x(), est->p_level.y(), est->p_level.z());
		transition_to(Phase::PadLanding);
		return;
	}
	if (seconds_since(phase_start_us_) > mission_.search_timeout_s) {
		RCLCPP_WARN(get_logger(), "No pad seen for %.0f s, landing in place", mission_.search_timeout_s);
		transition_to(Phase::Landing);
		return;
	}

	const PatrolCommand cmd = compute_patrol(px4_->state().pos, mission_.waypoints.back(), patrol_yaw_, patrol_);
	px4_->send_velocity_setpoint(cmd.v_ned, patrol_yaw_);
	RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
		"Patrolling: at %.0f deg on the circle, %.2f m off the radius, %.0f s searched",
		cmd.angle * 180.0f / static_cast<float>(M_PI), cmd.radius_error, seconds_since(phase_start_us_));
}

void VelocitySetpointControl::step_pad_landing()
{
	const auto est = pad_tracker_->estimate(mission_.max_coast_s);

	if (est) {
		pad_last_seen_us_ = now_us();
		const PadLandingCommand cmd = compute_pad_landing(est->p_rel_ned, est->sigma_xy, landing_);

		if (cmd.commit) {
			RCLCPP_INFO(get_logger(), "Over the pad (%.2f m off, %.2f m up): handing over to land mode",
				cmd.horizontal_error, cmd.height);
			transition_to(Phase::Landing);
			return;
		}
		px4_->send_velocity_setpoint(cmd.v_ned, yaw_sp_);

		RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
			"pad: fwd %.2f right %.2f below %.2f m (sigma %.2f, %.1f s since detection) | "
			"err %.2f (tol %.2f) %s | v_ned (%.2f, %.2f, %.2f)",
			est->p_level.x(), est->p_level.y(), est->p_level.z(), est->sigma_xy, est->since_update_s,
			cmd.horizontal_error, cmd.align_tolerance, cmd.descending ? "descending" : "centring",
			cmd.v_ned.x(), cmd.v_ned.y(), cmd.v_ned.z());
		return;
	}

	// Pad lost (no detection for longer than max_coast_s): hover, then climb for a wider view,
	// then give up and land in place
	const float lost_s = seconds_since(pad_last_seen_us_);
	if (lost_s > mission_.lost_abort_s) {
		RCLCPP_WARN(get_logger(), "Pad lost for %.0f s, landing in place", lost_s);
		transition_to(Phase::Landing);
		return;
	}
	Eigen::Vector3f v_ned = Eigen::Vector3f::Zero();
	if (lost_s > mission_.lost_climb_s && px4_->state().pos.z() > -mission_.search_alt) {
		v_ned.z() = -mission_.climb_rate;  // NED: negative z is up
	}
	px4_->send_velocity_setpoint(v_ned, yaw_sp_);
	RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Pad lost for %.1f s%s", lost_s,
		v_ned.z() < 0.0f ? ", climbing to reacquire" : ", hovering");
}

// ------------------------------------------------------------------------------------------
// Helpers
// ------------------------------------------------------------------------------------------

void VelocitySetpointControl::fly_to(const Eigen::Vector3f & wp)
{
	const VehicleState & s = px4_->state();
	const uint64_t t_us = now_us();
	const float dt = std::clamp(last_pid_us_ == 0 ? 0.1f : (t_us - last_pid_us_) * 1e-6f, 0.001f, 0.5f);
	last_pid_us_ = t_us;

	const Eigen::Vector3f err = wp - s.pos;
	const PidOutput out = pid_.update(err, s.vel, dt);
	if (out.saturated) {
		RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 1000, "v_sp saturated, scaled to |v|=%.2f",
			out.velocity.norm());
	}

	// Face the direction of travel; hold the last heading when close to the waypoint
	if (std::hypot(err.x(), err.y()) > 0.5f || std::isnan(yaw_sp_)) {
		yaw_sp_ = std::atan2(err.y(), err.x());
	}
	px4_->send_velocity_setpoint(out.velocity, yaw_sp_);
}

bool VelocitySetpointControl::reached(const Eigen::Vector3f & wp) const
{
	return (wp - px4_->state().pos).norm() < mission_.acceptance_radius;
}

float VelocitySetpointControl::seconds_since(uint64_t t_us) const
{
	const uint64_t t = now_us();
	return t > t_us ? (t - t_us) * 1e-6f : 0.0f;
}

uint64_t VelocitySetpointControl::now_us() const
{
	return now().nanoseconds() / 1000;
}

}  // namespace autonomous_landing
