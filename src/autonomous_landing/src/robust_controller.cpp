#include "autonomous_landing/robust_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace autonomous_landing
{

void RobustControllerConfig::validate() const
{
	if ((gamma1.array() <= 0.f).any() || (gamma2.array() <= 0.f).any()) {
		throw std::invalid_argument("robust_landing: gamma1 and gamma2 must be positive");
	}
	if (epsilon <= 0.f || u_bar < 0.f || max_pos_error_xy <= 0.f || max_pos_error_z <= 0.f) {
		throw std::invalid_argument("robust_landing: epsilon, max_pos_error_* must be > 0 and u_bar >= 0");
	}
	if (u_bar >= kGravity || gamma2.z() >= (kGravity - u_bar) / 2.f) {
		throw std::invalid_argument("robust_landing: need gamma2.z < (g - u_bar) / 2 = " +
			std::to_string((kGravity - u_bar) / 2.f) + " so the thrust always points up (paper, Prop. 1)");
	}
}

const Eigen::Vector3f & DynamicsEstimator::update(const Eigen::Vector3f & v_err, const Eigen::Vector3f & a_cmd, float dt)
{
	// Exact discretisation of the first-order filters with inputs held over dt
	const float k = 1.f - std::exp(-eps_ * std::max(dt, 0.f));
	s_v_ += k * (v_err - s_v_);
	s_u_ += k * (-a_cmd - s_u_);
	u_hat_ = eps_ * (v_err - s_v_) + s_u_;
	return u_hat_;
}

RobustPositionController::RobustPositionController(const RobustControllerConfig & cfg)
: cfg_(cfg), estimator_(cfg.epsilon)
{
	cfg_.validate();
}

void RobustPositionController::reset()
{
	estimator_.reset();
	last_cmd_.setZero();
}

Eigen::Vector3f RobustPositionController::update(const Eigen::Vector3f & p_err, const Eigen::Vector3f & v_err, float dt)
{
	// Clip the position error: rho's equilibrium v_err = -Gamma_1 p_err then bounds the approach speed
	Eigen::Vector3f p = p_err;
	const float xy = p.head<2>().norm();
	if (xy > cfg_.max_pos_error_xy) {
		p.head<2>() *= cfg_.max_pos_error_xy / xy;
	}
	p.z() = std::clamp(p.z(), -cfg_.max_pos_error_z, cfg_.max_pos_error_z);

	const Eigen::Vector3f u_hat = estimator_.update(v_err, last_cmd_, dt);
	const Eigen::Vector3f rho = v_err + cfg_.gamma1.cwiseProduct(p);
	const Eigen::Vector3f sat_u = u_hat.cwiseMax(-cfg_.u_bar).cwiseMin(cfg_.u_bar);

	const Eigen::Vector3f a = -cfg_.gamma2.cwiseProduct(
		Eigen::Vector3f(rho.array().tanh().matrix() + v_err.array().tanh().matrix())) - sat_u;
	last_cmd_ = a;
	return a;
}

}  // namespace autonomous_landing
