#pragma once

// Velocity command for landing on the pad, from the filtered relative pad position.
// Pure math, no ROS.

#include <Eigen/Core>

namespace autonomous_landing
{

struct PadLandingConfig
{
	float kp_xy{0.8f};            ///< horizontal gain [1/s]
	float v_xy_max{1.0f};         ///< [m/s]
	float descend_gain{0.25f};    ///< descent speed = gain * height, clamped [1/s]
	float descend_min{0.2f};      ///< [m/s]
	float descend_max{0.8f};      ///< [m/s]
	float align_min{0.10f};       ///< descend only if horizontal error < max(align_min, align_ratio * height) [m]
	float align_ratio{0.15f};
	float commit_height{0.8f};    ///< camera height at which PX4 land mode takes over [m]
	float commit_error{0.10f};    ///< ...if the horizontal error is below this [m]
	float commit_sigma{0.05f};    ///< ...and the estimate's horizontal 1-sigma is below this [m]
};

struct PadLandingCommand
{
	Eigen::Vector3f v_ned{Eigen::Vector3f::Zero()};  ///< velocity setpoint (NED) [m/s]
	bool commit{false};          ///< close and centred enough: hand over to land mode
	float horizontal_error{0.f}; ///< [m]
	float height{0.f};           ///< camera height above the pad [m]
	float align_tolerance{0.f};  ///< [m]
	bool descending{false};
};

/**
 * @param p_rel_ned  pad position relative to the drone (NED): x,y horizontal offset, z = height
 *                   (positive: pad below). Rotating it by the heading gives pad_level.
 * @param sigma_xy   horizontal 1-sigma uncertainty of p_rel [m]
 */
PadLandingCommand compute_pad_landing(const Eigen::Vector3f & p_rel_ned, float sigma_xy,
				      const PadLandingConfig & cfg);

}  // namespace autonomous_landing
