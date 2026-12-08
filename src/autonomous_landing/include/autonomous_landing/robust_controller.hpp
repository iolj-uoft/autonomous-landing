#pragma once

// Dynamics-estimator-based saturated position controller (Xia et al. 2022, Sec. 3.3.1,
// eqs. 26-31). Pure math, no ROS.
//
// The paper's force controller u (thrust / mass, including gravity) maps onto a PX4 acceleration
// setpoint a_sp = u - g e3 (PX4 adds the hover thrust itself). Written in NED.

#include <Eigen/Core>

namespace autonomous_landing
{

constexpr float kGravity = 9.81f;

struct RobustControllerConfig
{
	Eigen::Vector3f gamma1{1.0f, 1.0f, 1.0f};  ///< Gamma_1: position error weight in rho [1/s]
	Eigen::Vector3f gamma2{1.5f, 1.5f, 2.0f};  ///< Gamma_2: acceleration per tanh term [m/s^2]
	float epsilon{2.0f};       ///< estimator filter bandwidth [1/s] (time constant 1/epsilon)
	float u_bar{2.0f};         ///< bound on the estimated lumped disturbance [m/s^2]
	float max_pos_error_xy{1.0f};  ///< position error is clipped to this, bounding the approach speed [m]
	float max_pos_error_z{1.0f};   ///< [m]

	/// Throws std::invalid_argument unless gamma2.z < (g - u_bar) / 2 (thrust always points up) etc.
	void validate() const;

	/// Largest acceleration the controller can command per axis: 2 * gamma2 + u_bar [m/s^2]
	Eigen::Vector3f max_accel() const { return 2.f * gamma2.array() + u_bar; }
};

/**
 * @brief Estimates the lumped unknown acceleration u_a = d_a - p_d'' (disturbances such as wind
 * and the platform's own acceleration) with two first-order filters (eqs. 26-29):
 *   s_v' = -eps (s_v - v_err),   s_u' = -eps (s_u + a_cmd),   u_hat = eps (v_err - s_v) + s_u
 * which equals u_a filtered by eps / (s + eps). One tuning parameter, eps.
 */
class DynamicsEstimator
{
public:
	explicit DynamicsEstimator(float epsilon = 2.0f) : eps_(epsilon) {}

	void reset() { s_v_.setZero(); s_u_.setZero(); u_hat_.setZero(); }

	/**
	 * @param v_err  velocity error v - v_d now (NED) [m/s]
	 * @param a_cmd  acceleration command applied over the last dt (NED, without gravity) [m/s^2]
	 * @return u_hat
	 */
	const Eigen::Vector3f & update(const Eigen::Vector3f & v_err, const Eigen::Vector3f & a_cmd, float dt);

	const Eigen::Vector3f & u_hat() const { return u_hat_; }

private:
	float eps_;
	Eigen::Vector3f s_v_{Eigen::Vector3f::Zero()};
	Eigen::Vector3f s_u_{Eigen::Vector3f::Zero()};
	Eigen::Vector3f u_hat_{Eigen::Vector3f::Zero()};
};

/**
 * @brief Saturated force controller (eqs. 30-31) with the dynamics estimator as feedforward:
 *   rho  = v_err + Gamma_1 p_err
 *   a_sp = -Gamma_2 (tanh(rho) + tanh(v_err)) - sat_ubar(u_hat)
 * |a_sp| <= 2 Gamma_2 + u_bar per axis by construction; with gamma2.z < (g - u_bar) / 2 the
 * vertical command never exceeds g, so the thrust always points up (Proposition 1).
 */
class RobustPositionController
{
public:
	explicit RobustPositionController(const RobustControllerConfig & cfg = {});

	void reset();

	/**
	 * @param p_err  p - p_d (NED) [m]; clipped to max_pos_error_*
	 * @param v_err  v - v_d (NED) [m/s]
	 * @param dt     time since the last call [s]
	 * @return acceleration setpoint (NED, without gravity) [m/s^2]
	 */
	Eigen::Vector3f update(const Eigen::Vector3f & p_err, const Eigen::Vector3f & v_err, float dt);

	const Eigen::Vector3f & u_hat() const { return estimator_.u_hat(); }
	const RobustControllerConfig & config() const { return cfg_; }

private:
	RobustControllerConfig cfg_;
	DynamicsEstimator estimator_;
	Eigen::Vector3f last_cmd_{Eigen::Vector3f::Zero()};
};

}  // namespace autonomous_landing
