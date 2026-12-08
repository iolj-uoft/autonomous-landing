#pragma once

// Time alignment of tag detections with PX4 attitude / position, and derotation of the detection
// into gravity-aligned frames. Pure math, no ROS dependency.

#include <Eigen/Geometry>

#include <array>
#include <cstddef>
#include <cstdint>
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
 *
 * Fixed-capacity ring buffer: no allocation after construction. Samples older than span_us
 * are dropped; if more than N samples arrive within the span, the oldest is overwritten.
 * Size N for at least span * rate (e.g. 2 s * 210 Hz attitude = 420 -> 512).
 */
template <typename T, std::size_t N>
class TimedBuffer
{
	static_assert(N >= 2, "TimedBuffer needs room for at least two samples to interpolate");

public:
	explicit TimedBuffer(uint64_t span_us = 2'000'000) : span_us_(span_us) {}

	/// Add a sample. Out-of-order samples are dropped; a large backwards jump (PX4/sim restart) clears the buffer.
	void add(uint64_t t_us, const T & value)
	{
		if (size_ > 0) {
			if (t_us + 1'000'000 < newest().t_us) {
				clear();  // clock jumped back by > 1 s: PX4 or the sim restarted
			} else if (t_us <= newest().t_us) {
				return;  // duplicate or out of order
			}
		}
		if (size_ == N) {
			pop_oldest();  // full: overwrite the oldest
		}
		buf_[(head_ + size_) % N] = {t_us, detail::prepare(value)};
		++size_;
		while (size_ > 2 && newest().t_us - oldest().t_us > span_us_) {
			pop_oldest();
		}
	}

	/// Value at t_us, interpolated between the two samples around it; nullopt if t_us is outside the buffer.
	std::optional<T> at(uint64_t t_us) const
	{
		if (size_ == 0 || t_us < oldest().t_us || t_us > newest().t_us) {
			return std::nullopt;
		}
		// Binary search over logical indices (0 = oldest) for the first sample with time >= t_us
		std::size_t lo = 0, hi = size_ - 1;
		while (lo < hi) {
			const std::size_t mid = (lo + hi) / 2;
			if (sample(mid).t_us < t_us) {
				lo = mid + 1;
			} else {
				hi = mid;
			}
		}
		const Sample & after = sample(lo);
		if (after.t_us == t_us || lo == 0) {
			return after.value;
		}
		const Sample & before = sample(lo - 1);
		const float a = static_cast<float>(t_us - before.t_us) / static_cast<float>(after.t_us - before.t_us);
		return detail::interpolate(before.value, after.value, a);
	}

	void clear() { head_ = 0; size_ = 0; }
	bool empty() const { return size_ == 0; }
	std::size_t size() const { return size_; }
	static constexpr std::size_t capacity() { return N; }
	uint64_t oldest_us() const { return size_ == 0 ? 0 : oldest().t_us; }
	uint64_t newest_us() const { return size_ == 0 ? 0 : newest().t_us; }

private:
	struct Sample
	{
		uint64_t t_us{0};
		T value{};
	};

	/// i-th sample counted from the oldest (i < size_)
	const Sample & sample(std::size_t i) const { return buf_[(head_ + i) % N]; }
	const Sample & oldest() const { return buf_[head_]; }
	const Sample & newest() const { return sample(size_ - 1); }
	void pop_oldest() { head_ = (head_ + 1) % N; --size_; }

	std::array<Sample, N> buf_{};
	std::size_t head_{0};  ///< index of the oldest sample
	std::size_t size_{0};
	uint64_t span_us_;
};

/// VehicleAttitude::q (body FRD -> NED); ~210 Hz in sim -> 2 s fits in 512
using AttitudeBuffer = TimedBuffer<Eigen::Quaternionf, 512>;
/// Local position NED [m]; ~105 Hz in sim, 512 leaves room for faster rates on hardware
using PositionBuffer = TimedBuffer<Eigen::Vector3f, 512>;

/// Tag detection rotated into the frames the controller needs.
struct PadMeasurement
{
	Eigen::Vector3f p_body;     ///< pad position in body FRD [m]
	Eigen::Vector3f p_level;    ///< pad position in the level (yaw-only) frame: x fwd, y right, z down [m]
	Eigen::Vector3f p_ned_rel;  ///< pad position relative to the drone, in NED [m]
	float pad_tilt_rad;         ///< angle between the pad normal and vertical (0 for a level pad)
	Eigen::Vector3f normal_ned; ///< unit normal of the pad face (out of the tag), NED; (0, 0, -1) when level
	/// Deck tilt as rotations about the NED axes [rad]: x = roll about north, y = pitch about east.
	/// From the normal: roll = atan2(n_y, -n_z), pitch = atan2(-n_x, -n_z).
	Eigen::Vector2f deck_tilt;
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
