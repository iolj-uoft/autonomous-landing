#pragma once

// Velocity command for patrolling a circle around a point (searching for the pad).
// Pure math, no ROS.

#include <Eigen/Core>

namespace autonomous_landing
{

struct PatrolConfig
{
	float radius{5.0f};      ///< circle radius around the centre [m]
	float speed{1.0f};       ///< speed along the circle [m/s]
	bool clockwise{true};    ///< direction seen from above
	float k_radial{0.8f};    ///< pull towards the circle per metre off it [1/s]
	float k_z{0.8f};         ///< altitude hold gain [1/s]
	float v_xy_max{2.0f};    ///< [m/s]
	float v_z_max{1.0f};     ///< [m/s]
};

struct PatrolCommand
{
	Eigen::Vector3f v_ned{Eigen::Vector3f::Zero()};  ///< velocity setpoint (NED) [m/s]
	float radius_error{0.f};  ///< current distance from the centre minus the radius [m]
	float angle{0.f};         ///< position on the circle, atan2(east, north) from the centre [rad]
};

/**
 * @brief Vector field that converges onto the circle and then flies along it.
 *
 * v = speed * tangent + k_radial * (radius - r) * radial, plus altitude hold at center.z().
 * From the centre (or anywhere inside/outside) the drone spirals smoothly onto the circle;
 * no separate "fly to the start point" step is needed.
 *
 * @param pos            drone local position NED [m]
 * @param center         circle centre NED [m]; its z is the patrol altitude
 * @param heading_hint   direction [rad] to leave the centre in when the drone is right on it
 */
PatrolCommand compute_patrol(const Eigen::Vector3f & pos, const Eigen::Vector3f & center,
			     float heading_hint, const PatrolConfig & cfg);

}  // namespace autonomous_landing
