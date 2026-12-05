#pragma once

// Time alignment of tag detections with PX4 attitude / position, and derotation of the detection
// into gravity-aligned frames. Pure math, no ROS dependency.

#include <Eigen/Geometry>

#include <algorithm>
#include <cstdint>
#include <deque>
#include <iterator>
#include <optional>

namespace autonomous_landing
{

namespace detail
{
inline Eigen::Quaternionf prepare(const Eigen::Quaternionf & q) { return q.normalized(); }
inline Eigen::Vector3f prepare(const Eigen::Vector3f & p) { return p; }
inline Eigen::Quaternionf interpolate(const Eigen::Quaternionf & a, const Eigen::Quaternionf & b, float s)
{
	return a.slerp(s, b);
}
inline Eigen::Vector3f interpolate(const Eigen::Vector3f & a, const Eigen::Vector3f & b, float s)
{
	return a + s * (b - a);
}
}  // namespace detail

/**
 * @brief Short history of samples keyed by time [us], with interpolation at any time inside
 * the history (slerp for attitude, linear for position). The controller keys samples by
 * their ROS arrival time.
 */
template <typename T>
class TimedBuffer
{
public:
	explicit TimedBuffer(uint64_t span_us = 2'000'000) : span_us_(span_us) {}

	/// Add a sample. Out-of-order samples are dropped; a large backwards jump (PX4/sim restart) clears the buffer.
	void add(uint64_t t_us, const T & value)
	{
		if (!buf_.empty()) {
			if (t_us + 1'000'000 < buf_.back().t_us) {
				buf_.clear();  // clock jumped back by > 1 s: PX4 or the sim restarted
			} else if (t_us <= buf_.back().t_us) {
				return;  // duplicate or out of order
			}
		}
		buf_.push_back({t_us, detail::prepare(value)});
		while (buf_.size() > 2 && buf_.back().t_us - buf_.front().t_us > span_us_) {
			buf_.pop_front();
		}
	}

	/// Value at t_us, interpolated between the two samples around it; nullopt if t_us is outside the buffer.
	std::optional<T> at(uint64_t t_us) const
	{
		if (buf_.empty() || t_us < buf_.front().t_us || t_us > buf_.back().t_us) {
			return std::nullopt;
		}
		// First sample with time >= t_us
		const auto hi = std::lower_bound(buf_.begin(), buf_.end(), t_us,
			[](const Sample & s, uint64_t t) { return s.t_us < t; });
		if (hi->t_us == t_us || hi == buf_.begin()) {
			return hi->value;
		}
		const auto lo = std::prev(hi);
		const float a = static_cast<float>(t_us - lo->t_us) / static_cast<float>(hi->t_us - lo->t_us);
		return detail::interpolate(lo->value, hi->value, a);
	}

	bool empty() const { return buf_.empty(); }
	uint64_t oldest_us() const { return buf_.empty() ? 0 : buf_.front().t_us; }
	uint64_t newest_us() const { return buf_.empty() ? 0 : buf_.back().t_us; }

private:
	struct Sample
	{
		uint64_t t_us;
		T value;
	};
	std::deque<Sample> buf_;
	uint64_t span_us_;
};

using AttitudeBuffer = TimedBuffer<Eigen::Quaternionf>;  ///< VehicleAttitude::q (body FRD -> NED)
using PositionBuffer = TimedBuffer<Eigen::Vector3f>;     ///< local position NED [m]

/// Tag detection rotated into the frames the controller needs.
struct PadMeasurement
{
	Eigen::Vector3f p_body;     ///< pad position in body FRD [m]
	Eigen::Vector3f p_level;    ///< pad position in the level (yaw-only) frame: x fwd, y right, z down [m]
	Eigen::Vector3f p_ned_rel;  ///< pad position relative to the drone, in NED [m]
	float pad_tilt_rad;         ///< angle between the pad normal and vertical (0 for a level pad)
};

/// Fixed camera mount: optical (x right, y down, z out of lens) -> body FRD.
/// Pegasus mounts the camera pitched 90 deg down with the image top towards the nose,
/// so body = [-y_cam, x_cam, z_cam]. Change this if the camera is mounted differently.
Eigen::Matrix3f R_body_cam();

/**
 * @brief Derotate a tag detection.
 * @param p_cam      tag position in the camera optical frame (apriltag_ros translation)
 * @param q_cam_tag  tag orientation in the camera optical frame (apriltag_ros rotation)
 * @param q_ned_frd  vehicle attitude at the image time (VehicleAttitude::q)
 */
PadMeasurement derotate(const Eigen::Vector3f & p_cam, const Eigen::Quaternionf & q_cam_tag,
			const Eigen::Quaternionf & q_ned_frd);

}  // namespace autonomous_landing
