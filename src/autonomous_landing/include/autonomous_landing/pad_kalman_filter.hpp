#pragma once

// Kalman filter on the landing pad's position relative to the drone. Pure math, no ROS.

#include <Eigen/Dense>

#include <cmath>
#include <cstdint>

namespace autonomous_landing
{

struct PadKfConfig
{
	double sigma_drone_vel{0.1};       ///< p_rel random walk from drone position (odometry) error [m/sqrt(s)]
	double sigma_pad_acc{0.05};        ///< pad acceleration noise (static pad: small) [m/s^2]
	double sigma_meas_xy0{0.02};       ///< horizontal measurement noise at 0 m [m]
	double sigma_meas_xy_per_m{0.01};  ///< ...growing this much per metre of range [m/m]
	double sigma_meas_z0{0.03};        ///< vertical measurement noise at 0 m [m]
	double sigma_meas_z_per_m{0.03};   ///< ...growing this much per metre of range [m/m]
	double init_sigma_pad_vel{0.3};    ///< initial pad velocity uncertainty [m/s]
	double gate_chi2{11.34};           ///< Mahalanobis gate, chi2 3 DoF (11.34 = 99 %)
	int max_consecutive_rejects{5};    ///< then the filter re-initialises on the measurement
	double reset_after_s{3.0};         ///< no update for this long -> next measurement re-initialises
};

/**
 * @brief Tracks p_rel = p_pad - p_drone (NED) and the pad velocity v_pad (NED).
 *
 * State x = [p_rel, v_pad]. Prediction uses the drone's own displacement (PX4 local
 * position) as a known input:
 *     p_rel' = p_rel + dt * v_pad - (p_drone' - p_drone),     v_pad' = v_pad + noise
 * so the estimate keeps following the drone's own motion while the tag is not seen.
 * Displacement, not velocity * dt: PX4 velocity is per sim-second while the filter runs on
 * ROS (wall) time, and in Isaac Sim the two differ (~0.6x real time). Positions are
 * independent of the time base.
 *
 * Measurements are the derotated tag position (PadMeasurement::p_ned_rel) taken at the
 * camera exposure time, which is in the past. With lag L = t_now - t_meas the measurement
 * model is  z = p_rel(t_now) - L * v_pad + (p_drone(t_now) - p_drone(t_meas)),
 * i.e. H = [I, -L*I] plus a known offset.
 */
class PadKalmanFilter
{
public:
	using Vec3 = Eigen::Vector3d;
	using Vec6 = Eigen::Matrix<double, 6, 1>;
	using Mat6 = Eigen::Matrix<double, 6, 6>;

	enum class UpdateResult { Initialized, Accepted, Rejected, Reinitialized };

	explicit PadKalmanFilter(const PadKfConfig & cfg = {}) : cfg_(cfg) {}

	/// Advance the state to t_us, where the drone is at p_drone_ned (local position). No-op if t_us is not newer.
	void predict(uint64_t t_us, const Vec3 & p_drone_ned);

	/**
	 * @brief Fuse a measurement of p_rel taken at t_meas_us (exposure time, <= t_now_us).
	 * Predicts to t_now_us first. Initialises the filter if needed.
	 * @param p_drone_now   drone local position at t_now_us
	 * @param p_drone_meas  drone local position at t_meas_us
	 */
	UpdateResult update(uint64_t t_now_us, uint64_t t_meas_us, const Vec3 & z_ned_rel,
			    const Vec3 & p_drone_now, const Vec3 & p_drone_meas);

	void reset() { initialized_ = false; rejects_ = 0; }

	bool initialized() const { return initialized_; }
	/// Seconds since the last accepted measurement (infinity if never)
	double since_update_s(uint64_t t_now_us) const;

	Vec3 p_rel() const { return x_.head<3>(); }
	Vec3 v_pad() const { return x_.tail<3>(); }
	Eigen::Matrix3d p_cov() const { return P_.topLeftCorner<3, 3>(); }
	/// 1-sigma horizontal position uncertainty [m]
	double sigma_xy() const { return std::sqrt(P_(0, 0) + P_(1, 1)); }
	/// Mahalanobis distance^2 of the last measurement (for logging)
	double last_nis() const { return last_nis_; }

private:
	Eigen::Matrix3d measurement_cov(const Vec3 & z) const;
	void initialize(uint64_t t_now_us, const Vec3 & z, const Vec3 & p_drone_now, const Vec3 & p_drone_meas);

	PadKfConfig cfg_;
	bool initialized_{false};
	uint64_t t_us_{0};           ///< time of the state
	Vec3 p_drone_{Vec3::Zero()};  ///< drone local position at t_us_
	uint64_t last_update_us_{0};
	int rejects_{0};
	double last_nis_{0.0};
	Vec6 x_{Vec6::Zero()};
	Mat6 P_{Mat6::Identity()};
};

}  // namespace autonomous_landing
