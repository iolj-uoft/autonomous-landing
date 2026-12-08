#include "autonomous_landing/velocity_setpoint_control.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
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
	px4_->set_max_speed(max_speed_);
	pad_tracker_ = std::make_unique<PadTracker>(*this, *px4_, tracker_cfg);
	robust_ = std::make_unique<RobustPositionController>(robust_cfg_.controller);

	reference_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("~/robust_reference", 10);
	accel_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("~/accel_setpoint", 10);
	u_hat_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("~/u_hat", 10);

	const auto period = std::chrono::duration<double>(1.0 / control_rate_hz_);
	timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period), [this]() { on_timer(); });
}

void RobustLandingConfig::validate() const
{
	controller.validate();
	if (hold_height <= heave_bound) {
		throw std::invalid_argument("robust_landing: hold_height must exceed heave_bound (paper eq. 7: h > sup p_sz)");
	}
	if (handover_height <= 0.f || handover_height >= hold_height) {
		throw std::invalid_argument("robust_landing: need 0 < handover_height < hold_height");
	}
	if (approach_time <= 0.f || descent_time <= 0.f || blend_order < 2) {
		throw std::invalid_argument("robust_landing: approach_time, descent_time > 0 and blend_order >= 2");
	}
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
	auto param_vec3 = [&](const std::string & name, const Eigen::Vector3f & default_value) {
		const auto v = param(name, std::vector<double>{default_value.x(), default_value.y(), default_value.z()});
		if (v.size() != 3) {
			throw std::invalid_argument(name + " must have 3 elements (x, y, z)");
		}
		return Eigen::Vector3f(static_cast<float>(v[0]), static_cast<float>(v[1]), static_cast<float>(v[2]));
	};

	// Control loop: tick counts below are derived from it
	control_rate_hz_ = param("control_rate_hz", control_rate_hz_);
	if (control_rate_hz_ < 5.0 || control_rate_hz_ > 200.0) {
		throw std::invalid_argument("control_rate_hz must be within [5, 200]");
	}
	mission_.hold_ticks = std::max(1, static_cast<int>(std::lround(control_rate_hz_ * 1.0)));      // 1 s
	mission_.prestream_ticks = std::max(1, static_cast<int>(std::lround(control_rate_hz_ * 1.0)));  // 1 s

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
	mission_.patrol_laps = paramf("patrol.laps", mission_.patrol_laps);
	// The patrol may use up to max_speed: circling speed plus the pull back onto the circle
	max_speed_ = paramf("max_speed", max_speed_);
	if (max_speed_ <= 0.f) {
		throw std::invalid_argument("max_speed must be > 0");
	}
	if (patrol_.speed > max_speed_) {
		throw std::invalid_argument("patrol.speed must not exceed max_speed");
	}
	patrol_.v_xy_max = max_speed_;
	if (patrol_.radius < 0.f || patrol_.speed <= 0.f || mission_.patrol_laps < 0.f) {
		throw std::invalid_argument("patrol.radius and patrol.laps must be >= 0 and patrol.speed > 0");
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

	// Moving-platform landing (Xia et al. 2022)
	auto & r = robust_cfg_;
	r.enabled = param("robust_landing.enabled", r.enabled);
	r.hold_height = paramf("robust_landing.hold_height", r.hold_height);
	r.approach_time = paramf("robust_landing.approach_time", r.approach_time);
	r.descent_time = paramf("robust_landing.descent_time", r.descent_time);
	r.blend_order = static_cast<int>(param("robust_landing.blend_order", static_cast<int64_t>(r.blend_order)));
	r.heave_bound = paramf("robust_landing.heave_bound", r.heave_bound);
	r.min_hold_s = paramf("robust_landing.min_hold_s", r.min_hold_s);
	r.handover_height = paramf("robust_landing.handover_height", r.handover_height);
	r.abort_error = paramf("robust_landing.abort_error", r.abort_error);
	r.velocity_from_position = param("robust_landing.velocity_from_position", r.velocity_from_position);
	r.window.tilt_min = paramf("robust_landing.window.tilt_min", r.window.tilt_min);
	r.window.tilt_max = paramf("robust_landing.window.tilt_max", r.window.tilt_max);
	r.window.tilt_settled = paramf("robust_landing.window.tilt_settled", r.window.tilt_settled);
	r.window.max_rise_rate = paramf("robust_landing.window.max_rise_rate", r.window.max_rise_rate);
	r.window.align_error = paramf("robust_landing.window.align_error", r.window.align_error);
	r.window.align_sigma = paramf("robust_landing.window.align_sigma", r.window.align_sigma);
	r.controller.gamma1 = param_vec3("robust_landing.controller.gamma1", r.controller.gamma1);
	r.controller.gamma2 = param_vec3("robust_landing.controller.gamma2", r.controller.gamma2);
	r.controller.epsilon = paramf("robust_landing.controller.epsilon", r.controller.epsilon);
	r.controller.u_bar = paramf("robust_landing.controller.u_bar", r.controller.u_bar);
	r.controller.max_pos_error_xy = paramf("robust_landing.controller.max_pos_error_xy", r.controller.max_pos_error_xy);
	r.controller.max_pos_error_z = paramf("robust_landing.controller.max_pos_error_z", r.controller.max_pos_error_z);
	r.validate();

	// Deck motion estimation
	tracker_cfg.tilt_kf.sigma_meas = param("deck.tilt_sigma_meas", tracker_cfg.tilt_kf.sigma_meas);
	tracker_cfg.tilt_kf.sigma_acc = param("deck.tilt_sigma_acc", tracker_cfg.tilt_kf.sigma_acc);
	tracker_cfg.deck_mean_tau_s = paramf("deck.mean_tau_s", tracker_cfg.deck_mean_tau_s);
	tracker_cfg.deck_peak_tau_s = paramf("deck.peak_tau_s", tracker_cfg.deck_peak_tau_s);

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

	RCLCPP_INFO(get_logger(), "%zu waypoints, precision_land=%s (%s), camera_delay_us=%ld, %.0f Hz",
		mission_.waypoints.size(), mission_.precision_land ? "true" : "false",
		r.enabled ? "moving platform" : "static pad",
		static_cast<long>(tracker_cfg.camera_delay_us), control_rate_hz_);
}

// ------------------------------------------------------------------------------------------
// State machine
// ------------------------------------------------------------------------------------------

void VelocitySetpointControl::on_timer()
{
	// PX4 needs offboard_control_mode + trajectory_setpoint streamed continuously while in
	// Offboard: every offboard phase sends a setpoint each tick, and each setpoint carries the
	// heartbeat with its control mode (velocity or acceleration).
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

		case Phase::PadApproach:
		case Phase::PadHold:
		case Phase::PadDescend:
			step_robust_landing();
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
	const Phase prev = phase_;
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
			patrol_travelled_rad_ = 0.f;
			patrol_last_angle_ = NAN;
			search_start_us_ = mission_.patrol_laps > 0.f ? 0 : now_us();
			break;

		case Phase::PadLanding:
			yaw_sp_ = px4_->state().yaw;  // hold the heading: turning would swing the tag around the image
			pad_last_seen_us_ = now_us();
			break;

		case Phase::PadApproach:
			if (prev == Phase::Patrol) {
				yaw_sp_ = px4_->state().yaw;
			}
			if (prev != Phase::PadDescend) {
				robust_->reset();  // estimator state is only valid while the acceleration loop ran
			}
			approach_planned_ = false;  // planned on the next tick from the current state
			last_robust_us_ = 0;
			pad_last_seen_us_ = now_us();
			pad_lost_ = false;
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
	const bool laps_done = search_start_us_ != 0;

	// Once the required laps are flown (immediately with patrol.laps = 0): land as soon as the pad
	// is in view, or in place if it isn't found within search_timeout_s.
	// The estimate is requested every tick either way so the filter stays predicted.
	const auto est = pad_tracker_->estimate(mission_.max_coast_s);
	if (laps_done && est) {
		RCLCPP_INFO(get_logger(), "Pad found %.1f m ahead, %.1f m right, %.1f m below",
			est->p_level.x(), est->p_level.y(), est->p_level.z());
		transition_to(robust_cfg_.enabled ? Phase::PadApproach : Phase::PadLanding);
		return;
	}
	if (laps_done && seconds_since(search_start_us_) > mission_.search_timeout_s) {
		RCLCPP_WARN(get_logger(), "No pad seen for %.0f s, landing in place", mission_.search_timeout_s);
		transition_to(Phase::Landing);
		return;
	}

	const PatrolCommand cmd = compute_patrol(px4_->state().pos, mission_.waypoints.back(), patrol_yaw_, patrol_);
	px4_->send_velocity_setpoint(cmd.v_ned, patrol_yaw_);

	// Count laps by the angle flown while on the circle (not while spiralling out to it)
	if (std::abs(cmd.radius_error) < 0.5f) {
		if (!std::isnan(patrol_last_angle_)) {
			const float d = std::remainder(cmd.angle - patrol_last_angle_, 2.f * static_cast<float>(M_PI));
			patrol_travelled_rad_ += std::abs(d);
		}
		patrol_last_angle_ = cmd.angle;
	} else {
		patrol_last_angle_ = NAN;
	}
	const float laps = patrol_travelled_rad_ / (2.f * static_cast<float>(M_PI));
	if (!laps_done && laps >= mission_.patrol_laps) {
		RCLCPP_INFO(get_logger(), "%.1f patrol laps done, landing on the pad when it is in view", laps);
		search_start_us_ = now_us();
	}

	RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
		"Patrolling: at %.0f deg on the circle, %.2f m off the radius, lap %.2f / %.0f%s",
		cmd.angle * 180.0f / static_cast<float>(M_PI), cmd.radius_error, laps, mission_.patrol_laps,
		est ? ", pad in view" : "");
}

void VelocitySetpointControl::step_pad_landing()
{
	const auto est = pad_tracker_->estimate(mission_.max_coast_s);

	if (est) {
		pad_last_seen_us_ = now_us();
		pad_lost_ = false;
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

	handle_pad_lost();
}

void VelocitySetpointControl::handle_pad_lost()
{
	// Pad lost (no detection for longer than max_coast_s): hover, then climb for a wider view,
	// then give up and land in place
	pad_lost_ = true;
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
// Moving-platform landing (Xia et al. 2022): PadApproach -> PadHold -> PadDescend
// ------------------------------------------------------------------------------------------

std::optional<Eigen::Vector3f> VelocitySetpointControl::drone_velocity() const
{
	if (robust_cfg_.velocity_from_position) {
		return px4_->velocity_from_position();
	}
	return px4_->state().vel;
}

void VelocitySetpointControl::step_robust_landing()
{
	const auto est = pad_tracker_->estimate(mission_.max_coast_s);
	if (!est) {
		handle_pad_lost();  // velocity mode: hover / climb / land in place
		return;
	}
	if (pad_lost_) {
		RCLCPP_INFO(get_logger(), "Pad reacquired, re-planning the approach");
		transition_to(Phase::PadApproach);
	}
	pad_last_seen_us_ = now_us();

	const auto v = drone_velocity();
	if (!v) {
		px4_->send_velocity_setpoint(Eigen::Vector3f::Zero(), yaw_sp_);
		return;
	}

	const VehicleState & s = px4_->state();
	const RobustLandingConfig & cfg = robust_cfg_;
	const float z_hold = est->deck_mean_z - cfg.hold_height;  // NED: up is -z
	const float horizontal_error = est->p_rel_ned.head<2>().norm();
	const float height = est->p_rel_ned.z();  // camera above the deck

	// Horizontal reference: the pad itself (p_d = pad position, v_d = pad velocity from the filter)
	Eigen::Vector3f p_err, v_err;
	p_err.head<2>() = -est->p_rel_ned.head<2>();
	v_err.head<2>() = v->head<2>() - est->v_pad_ned.head<2>();

	// Vertical reference by phase
	RefSample z_ref;
	switch (phase_) {
		case Phase::PadApproach: {
			if (!approach_planned_) {
				approach_ = QuarticApproach(s.pos.z() - z_hold, v->z(), cfg.approach_time);
				approach_planned_ = true;
				phase_start_us_ = now_us();
				RCLCPP_INFO(get_logger(), "Approach: %.2f m above the deck -> %.2f m in %.1f s, pad %.2f m off",
					height, cfg.hold_height, cfg.approach_time, horizontal_error);
			}
			const float t = seconds_since(phase_start_us_);
			const RefSample e = approach_.at(t);
			z_ref.pos = z_hold + e.pos;
			z_ref.vel = e.vel;
			if (t >= approach_.duration()) {
				transition_to(Phase::PadHold);
			}
			break;
		}

		case Phase::PadHold: {
			z_ref.pos = z_hold;
			if (est->deck_peak_rise > cfg.heave_bound) {
				RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
					"Deck rises %.2f m above its mean, more than heave_bound %.2f m: raise heave_bound "
					"and hold_height (eq. 7)", est->deck_peak_rise, cfg.heave_bound);
			}
			const LandingWindow w = check_landing_window(est->deck_tilt, est->deck_tilt_rate, est->deck_vz_ned,
				horizontal_error, est->sigma_xy, cfg.window);
			const bool settled = seconds_since(phase_start_us_) >= cfg.min_hold_s;
			constexpr float kDeg = 180.0f / static_cast<float>(M_PI);
			RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
				"Hold %.2f m above the deck: err %.2f m (sigma %.2f)%s | tilt %.1f deg%s%s | deck %s %.2f m/s%s%s",
				height, horizontal_error, est->sigma_xy, w.aligned ? "" : " [not aligned]",
				est->deck_tilt.norm() * kDeg, w.tilt_in_range ? "" : " [too tilted]",
				w.tilt_decreasing ? "" : " [tilting away]",
				est->deck_vz_ned > 0.f ? "falling" : "rising", std::abs(est->deck_vz_ned),
				w.deck_not_rising ? "" : " [rising]", est->tilt_valid ? "" : " [no tilt estimate]");
			if (w.open && est->tilt_valid && settled) {
				RCLCPP_INFO(get_logger(), "Landing window open (tilt %.1f deg, deck vz %.2f m/s): descending",
					est->deck_tilt.norm() * kDeg, est->deck_vz_ned);
				descent_z_hold_ = z_hold;
				transition_to(Phase::PadDescend);
			}
			break;
		}

		case Phase::PadDescend: {
			// The blend ends at handover_height above the deck (the camera loses the tag below
			// ~0.4 m), matching the deck's heave there; PX4 land mode does the last bit.
			const float t = seconds_since(phase_start_us_);
			if (t >= cfg.descent_time || height < cfg.handover_height) {
				RCLCPP_INFO(get_logger(), "%.2f m above the deck, %.2f m off: handing over to land mode",
					height, horizontal_error);
				transition_to(Phase::Landing);
				return;
			}
			if (horizontal_error > cfg.abort_error) {
				RCLCPP_WARN(get_logger(), "Descent aborted: %.2f m off the pad (> %.2f), back to approach",
					horizontal_error, cfg.abort_error);
				transition_to(Phase::PadApproach);
				z_ref.pos = z_hold;  // this tick; the approach is planned on the next one
				break;
			}
			const Blend b = landing_blend(t, cfg.descent_time, cfg.blend_order);
			z_ref = descent_reference(b, descent_z_hold_, est->deck_z_ned - cfg.handover_height, est->deck_vz_ned);
			RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
				"Descending: l=%.2f, %.2f m above the deck, err %.2f m, deck vz %.2f m/s",
				b.l, height, horizontal_error, est->deck_vz_ned);
			break;
		}

		default:
			return;
	}

	p_err.z() = s.pos.z() - z_ref.pos;
	v_err.z() = v->z() - z_ref.vel;

	const uint64_t t_us = now_us();
	const float nominal_dt = static_cast<float>(1.0 / control_rate_hz_);
	float dt = last_robust_us_ == 0 ? nominal_dt : static_cast<float>(t_us - last_robust_us_) * 1e-6f;
	if (dt <= 0.f || dt > 5.f * nominal_dt) {
		dt = nominal_dt;
	}
	last_robust_us_ = t_us;

	const Eigen::Vector3f a = robust_->update(p_err, v_err, dt);
	px4_->send_acceleration_setpoint(a, yaw_sp_);

	// Debug: reference position (local NED), acceleration setpoint, estimated disturbance
	auto publish = [this](rclcpp::Publisher<geometry_msgs::msg::PointStamped> & pub, const char * frame,
			      const Eigen::Vector3f & p) {
		geometry_msgs::msg::PointStamped msg;
		msg.header.stamp = now();
		msg.header.frame_id = frame;
		msg.point.x = p.x();
		msg.point.y = p.y();
		msg.point.z = p.z();
		pub.publish(msg);
	};
	const Eigen::Vector2f pad_xy = s.pos.head<2>() + est->p_rel_ned.head<2>();
	publish(*reference_pub_, "local_ned", Eigen::Vector3f(pad_xy.x(), pad_xy.y(), z_ref.pos));
	publish(*accel_pub_, "local_ned", a);
	publish(*u_hat_pub_, "local_ned", robust_->u_hat());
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
