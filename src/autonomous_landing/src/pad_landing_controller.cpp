#include "autonomous_landing/pad_landing_controller.hpp"

#include <algorithm>

namespace autonomous_landing
{

PadLandingCommand compute_pad_landing(const Eigen::Vector3f & p_rel_ned, float sigma_xy,
				      const PadLandingConfig & cfg)
{
	PadLandingCommand cmd;
	const Eigen::Vector2f err_xy = p_rel_ned.head<2>();
	cmd.horizontal_error = err_xy.norm();
	cmd.height = p_rel_ned.z();
	cmd.align_tolerance = std::max(cfg.align_min, cfg.align_ratio * cmd.height);

	if (cmd.height < cfg.commit_height && cmd.horizontal_error < cfg.commit_error && sigma_xy < cfg.commit_sigma) {
		cmd.commit = true;
		return cmd;  // zero velocity: hold while land mode takes over
	}

	// Horizontal: P control towards the pad, clamped (direction kept).
	// Same in NED or in the level frame: the two differ only by a rotation about the vertical.
	Eigen::Vector2f v_xy = cfg.kp_xy * err_xy;
	const float n = v_xy.norm();
	if (n > cfg.v_xy_max) {
		v_xy *= cfg.v_xy_max / n;
	}

	// Vertical: descend only while centred (tolerance shrinks with height), slower when low
	cmd.descending = cmd.horizontal_error < cmd.align_tolerance;
	const float vz = cmd.descending
		? std::clamp(cfg.descend_gain * cmd.height, cfg.descend_min, cfg.descend_max)
		: 0.0f;

	cmd.v_ned = {v_xy.x(), v_xy.y(), vz};
	return cmd;
}

}  // namespace autonomous_landing
