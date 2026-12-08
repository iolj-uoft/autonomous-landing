#include "autonomous_landing/deck_motion.hpp"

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

void TiltEstimator::initialize(uint64_t t_us, const Eigen::Vector2d & tilt)
{
	for (int i = 0; i < 2; ++i) {
		x_[i] = Eigen::Vector2d(tilt(i), 0.0);
		P_[i] = Eigen::Vector2d(cfg_.sigma_meas * cfg_.sigma_meas, 0.3 * 0.3).asDiagonal();
	}
	t_us_ = last_update_us_ = t_us;
	rejects_ = 0;
	initialized_ = true;
}

void TiltEstimator::predict(uint64_t t_us)
{
	if (!initialized_ || t_us <= t_us_) {
		return;
	}
	const double dt = seconds(t_us, t_us_);
	t_us_ = t_us;
	Eigen::Matrix2d F;
	F << 1.0, dt, 0.0, 1.0;
	const double q = cfg_.sigma_acc * cfg_.sigma_acc;
	Eigen::Matrix2d Q;
	Q << q * dt * dt * dt * dt / 4, q * dt * dt * dt / 2, q * dt * dt * dt / 2, q * dt * dt;
	for (int i = 0; i < 2; ++i) {
		x_[i] = F * x_[i];
		P_[i] = F * P_[i] * F.transpose() + Q;
	}
}

bool TiltEstimator::update(uint64_t t_us, const Eigen::Vector2d & tilt)
{
	if (!initialized_ || since_update_s(t_us) > cfg_.reset_after_s) {
		initialize(t_us, tilt);
		return true;
	}
	predict(t_us);

	// Gate on both axes together: a flipped PnP solution moves both
	const double r = cfg_.sigma_meas * cfg_.sigma_meas;
	double nis = 0.0;
	for (int i = 0; i < 2; ++i) {
		const double y = tilt(i) - x_[i](0);
		nis += y * y / (P_[i](0, 0) + r);
	}
	if (nis > cfg_.gate_chi2) {
		if (++rejects_ >= cfg_.max_consecutive_rejects) {
			initialize(t_us, tilt);
			return true;
		}
		return false;
	}
	rejects_ = 0;

	for (int i = 0; i < 2; ++i) {
		const double s = P_[i](0, 0) + r;
		const Eigen::Vector2d K = P_[i].col(0) / s;
		x_[i] += K * (tilt(i) - x_[i](0));
		const Eigen::Matrix2d I_KH = Eigen::Matrix2d::Identity() - K * Eigen::RowVector2d(1.0, 0.0);
		P_[i] = I_KH * P_[i] * I_KH.transpose() + K * r * K.transpose();
	}
	last_update_us_ = t_us;
	return true;
}

double TiltEstimator::since_update_s(uint64_t t_us) const
{
	return initialized_ ? seconds(t_us, last_update_us_) : std::numeric_limits<double>::infinity();
}

void DeckLevelMonitor::update(uint64_t t_us, float deck_z_ned)
{
	if (!initialized_ || t_us + 1'000'000 < t_us_) {
		mean_ = deck_z_ned;
		peak_ = 0.f;
		t_us_ = t_us;
		initialized_ = true;
		return;
	}
	const float dt = static_cast<float>(seconds(t_us, t_us_));
	t_us_ = std::max(t_us, t_us_);
	mean_ += (1.f - std::exp(-dt / mean_tau_)) * (deck_z_ned - mean_);
	const float rise = mean_ - deck_z_ned;  // NED: up is -z
	peak_ = std::max(rise, peak_ * std::exp(-dt / peak_tau_));
	peak_ = std::max(peak_, 0.f);
}

LandingWindow check_landing_window(const Eigen::Vector2f & tilt, const Eigen::Vector2f & tilt_rate,
				   float deck_vz_ned, float horizontal_error, float sigma_xy,
				   const LandingWindowConfig & cfg)
{
	LandingWindow w;
	const float t = tilt.norm();
	w.tilt_in_range = t >= cfg.tilt_min && t <= cfg.tilt_max;
	w.tilt_decreasing = tilt.dot(tilt_rate) < 0.f || t < cfg.tilt_settled;
	w.deck_not_rising = -deck_vz_ned <= cfg.max_rise_rate;
	w.aligned = horizontal_error < cfg.align_error && sigma_xy < cfg.align_sigma;
	w.open = w.tilt_in_range && w.tilt_decreasing && w.deck_not_rising && w.aligned;
	return w;
}

}  // namespace autonomous_landing
