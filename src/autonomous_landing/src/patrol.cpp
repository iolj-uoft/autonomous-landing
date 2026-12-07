#include "autonomous_landing/patrol.hpp"

#include <algorithm>
#include <cmath>

namespace autonomous_landing
{

PatrolCommand compute_patrol(const Eigen::Vector3f & pos, const Eigen::Vector3f & center,
			     float heading_hint, const PatrolConfig & cfg)
{
	const Eigen::Vector2f d = (pos - center).head<2>();
	const float r = d.norm();
	// Unit vector from the centre outwards; undefined on the centre, so use the hint there
	const Eigen::Vector2f u_r = r > 0.05f ? Eigen::Vector2f(d / r)
		: Eigen::Vector2f(std::cos(heading_hint), std::sin(heading_hint));
	// NED, z down: clockwise from above is north -> east -> south, i.e. tangent = (-u_r.y, u_r.x)
	const Eigen::Vector2f u_t = cfg.clockwise ? Eigen::Vector2f(-u_r.y(), u_r.x())
		: Eigen::Vector2f(u_r.y(), -u_r.x());

	PatrolCommand cmd;
	cmd.radius_error = r - cfg.radius;
	cmd.angle = std::atan2(u_r.y(), u_r.x());

	Eigen::Vector2f v_xy = cfg.speed * u_t - cfg.k_radial * cmd.radius_error * u_r;
	if (v_xy.norm() > cfg.v_xy_max) {
		v_xy *= cfg.v_xy_max / v_xy.norm();
	}
	cmd.v_ned.head<2>() = v_xy;
	cmd.v_ned.z() = std::clamp(cfg.k_z * (center.z() - pos.z()), -cfg.v_z_max, cfg.v_z_max);
	return cmd;
}

}  // namespace autonomous_landing
