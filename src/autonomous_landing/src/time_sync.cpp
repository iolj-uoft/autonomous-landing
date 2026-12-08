#include "autonomous_landing/time_sync.hpp"

#include <algorithm>
#include <cmath>

namespace autonomous_landing
{

Eigen::Matrix3f R_body_cam()
{
	Eigen::Matrix3f R;
	// columns: camera x, y, z expressed in body FRD
	R << 0.f, -1.f, 0.f,
	     1.f,  0.f, 0.f,
	     0.f,  0.f, 1.f;
	return R;
}

PadMeasurement derotate(const Eigen::Vector3f & p_cam, const Eigen::Quaternionf & q_cam_tag,
			const Eigen::Quaternionf & q_ned_frd)
{
	const Eigen::Matrix3f R_ned_body = q_ned_frd.toRotationMatrix();
	const float yaw = std::atan2(R_ned_body(1, 0), R_ned_body(0, 0));
	const Eigen::Matrix3f R_level_ned = Eigen::AngleAxisf(-yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();

	PadMeasurement m;
	m.p_body = R_body_cam() * p_cam;
	m.p_ned_rel = R_ned_body * m.p_body;
	m.p_level = R_level_ned * m.p_ned_rel;

	// The tag's z axis points out of the pad face (up for a level pad, i.e. -z in NED)
	const Eigen::Vector3f n_ned = R_ned_body * R_body_cam() * (q_cam_tag * Eigen::Vector3f::UnitZ());
	m.pad_tilt_rad = std::acos(std::clamp(-n_ned.z(), -1.0f, 1.0f));
	m.normal_ned = n_ned.normalized();
	m.deck_tilt = Eigen::Vector2f(std::atan2(m.normal_ned.y(), -m.normal_ned.z()),
				      std::atan2(-m.normal_ned.x(), -m.normal_ned.z()));
	return m;
}

}  // namespace autonomous_landing
