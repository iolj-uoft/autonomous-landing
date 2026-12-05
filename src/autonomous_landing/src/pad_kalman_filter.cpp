#include "autonomous_landing/pad_kalman_filter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace autonomous_landing
{

namespace
{
double seconds(uint64_t later_us, uint64_t earlier_us)
{
	return later_us > earlier_us ? static_cast<double>(later_us - earlier_us) * 1e-6 : 0.0;
}
}  // namespace

void PadKalmanFilter::predict(uint64_t t_us, const Vec3 & p_drone_ned)
{
	if (!initialized_ || t_us <= t_us_) {
		return;
	}
	const double dt = seconds(t_us, t_us_);
	t_us_ = t_us;

	// x' = F x + B u,  F = [I dt*I; 0 I],  u = drone displacement,  B = [-I; 0]
	x_.head<3>() += dt * x_.tail<3>() - (p_drone_ned - p_drone_);
	p_drone_ = p_drone_ned;

	Mat6 F = Mat6::Identity();
	F.topRightCorner<3, 3>() = dt * Eigen::Matrix3d::Identity();

	// Pad: white-noise acceleration. Drone velocity error makes p_rel a random walk (grows ~ dt).
	const double qa = cfg_.sigma_pad_acc * cfg_.sigma_pad_acc;
	const double qv = cfg_.sigma_drone_vel * cfg_.sigma_drone_vel;
	Mat6 Q = Mat6::Zero();
	Q.topLeftCorner<3, 3>().diagonal().setConstant(qa * dt * dt * dt * dt / 4.0 + qv * dt);
	Q.topRightCorner<3, 3>().diagonal().setConstant(qa * dt * dt * dt / 2.0);
	Q.bottomLeftCorner<3, 3>().diagonal().setConstant(qa * dt * dt * dt / 2.0);
	Q.bottomRightCorner<3, 3>().diagonal().setConstant(qa * dt * dt);

	P_ = F * P_ * F.transpose() + Q;
}

Eigen::Matrix3d PadKalmanFilter::measurement_cov(const Vec3 & z) const
{
	const double range = z.norm();
	const double sxy = cfg_.sigma_meas_xy0 + cfg_.sigma_meas_xy_per_m * range;
	const double sz = cfg_.sigma_meas_z0 + cfg_.sigma_meas_z_per_m * range;
	return Vec3(sxy * sxy, sxy * sxy, sz * sz).asDiagonal();
}

void PadKalmanFilter::initialize(uint64_t t_now_us, const Vec3 & z, const Vec3 & p_drone_now,
				 const Vec3 & p_drone_meas)
{
	// Static pad assumed at start: p_rel(now) = z - drone displacement since the exposure
	x_.head<3>() = z - (p_drone_now - p_drone_meas);
	p_drone_ = p_drone_now;
	x_.tail<3>().setZero();
	P_.setZero();
	P_.topLeftCorner<3, 3>() = measurement_cov(z);
	P_.bottomRightCorner<3, 3>().diagonal().setConstant(cfg_.init_sigma_pad_vel * cfg_.init_sigma_pad_vel);
	t_us_ = t_now_us;
	last_update_us_ = t_now_us;
	rejects_ = 0;
	last_nis_ = 0.0;
	initialized_ = true;
}

PadKalmanFilter::UpdateResult PadKalmanFilter::update(
	uint64_t t_now_us, uint64_t t_meas_us, const Vec3 & z, const Vec3 & p_drone_now, const Vec3 & p_drone_meas)
{
	if (!initialized_) {
		initialize(t_now_us, z, p_drone_now, p_drone_meas);
		return UpdateResult::Initialized;
	}
	if (since_update_s(t_now_us) > cfg_.reset_after_s) {
		initialize(t_now_us, z, p_drone_now, p_drone_meas);
		return UpdateResult::Reinitialized;
	}

	predict(t_now_us, p_drone_now);

	// Delayed measurement: z = p_rel(now) - lag * v_pad + (p_drone(now) - p_drone(meas))
	const double lag = seconds(t_us_, t_meas_us);
	Eigen::Matrix<double, 3, 6> H;
	H << Eigen::Matrix3d::Identity(), -lag * Eigen::Matrix3d::Identity();
	const Vec3 z_pred = H * x_ + (p_drone_now - p_drone_meas);

	const Vec3 y = z - z_pred;
	const Eigen::Matrix3d S = H * P_ * H.transpose() + measurement_cov(z);
	const Eigen::LDLT<Eigen::Matrix3d> S_ldlt(S);
	last_nis_ = y.dot(S_ldlt.solve(y));

	if (last_nis_ > cfg_.gate_chi2) {
		if (++rejects_ >= cfg_.max_consecutive_rejects) {
			// Consistently disagreeing: the estimate is what is wrong (e.g. after a long coast)
			initialize(t_now_us, z, p_drone_now, p_drone_meas);
			return UpdateResult::Reinitialized;
		}
		return UpdateResult::Rejected;
	}
	rejects_ = 0;

	const Eigen::Matrix<double, 6, 3> K = P_ * H.transpose() * S_ldlt.solve(Eigen::Matrix3d::Identity());
	x_ += K * y;
	// Joseph form keeps P symmetric and positive definite
	const Mat6 I_KH = Mat6::Identity() - K * H;
	P_ = I_KH * P_ * I_KH.transpose() + K * measurement_cov(z) * K.transpose();
	last_update_us_ = t_now_us;
	return UpdateResult::Accepted;
}

double PadKalmanFilter::since_update_s(uint64_t t_now_us) const
{
	if (!initialized_) {
		return std::numeric_limits<double>::infinity();
	}
	return seconds(t_now_us, last_update_us_);
}

}  // namespace autonomous_landing
