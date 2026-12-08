#pragma once

// Deck (landing platform) motion from AprilTag detections, standing in for the vessel IMU /
// GPS of Xia et al. 2022, and the landing window of their Condition 1 (eqs. 9-10).
// Pure math, no ROS.

#include <Eigen/Core>

#include <cstdint>

namespace autonomous_landing
{

struct TiltKfConfig
{
	double sigma_meas{0.03};     ///< tilt noise per detection [rad] (PnP normal, ~1-2 deg)
	double sigma_acc{0.5};       ///< angular acceleration noise [rad/s^2]; sway of ~10 deg at 5 s period ~ 0.3
	double gate_chi2{9.0};       ///< per-axis outlier gate (chi2, 2 DoF of both axes, ~99 %)
	int max_consecutive_rejects{5};
	double reset_after_s{1.0};   ///< no detection this long -> next one re-initialises
};

/**
 * @brief Deck roll / pitch (about NED north / east) and their rates: one constant-velocity
 * Kalman filter per axis, fed with the tilt from each tag detection (PadMeasurement::deck_tilt).
 * Outliers (e.g. PnP's planar pose ambiguity flipping the normal) are gated.
 */
class TiltEstimator
{
public:
	explicit TiltEstimator(const TiltKfConfig & cfg = {}) : cfg_(cfg) {}

	/// Returns false if the measurement was rejected as an outlier
	bool update(uint64_t t_us, const Eigen::Vector2d & tilt);
	/// Predict to t_us (no-op if not newer)
	void predict(uint64_t t_us);
	void reset() { initialized_ = false; rejects_ = 0; }

	bool initialized() const { return initialized_; }
	Eigen::Vector2d angle() const { return Eigen::Vector2d(x_[0](0), x_[1](0)); }
	Eigen::Vector2d rate() const { return Eigen::Vector2d(x_[0](1), x_[1](1)); }
	double since_update_s(uint64_t t_us) const;

private:
	void initialize(uint64_t t_us, const Eigen::Vector2d & tilt);

	TiltKfConfig cfg_;
	bool initialized_{false};
	uint64_t t_us_{0};
	uint64_t last_update_us_{0};
	int rejects_{0};
	Eigen::Vector2d x_[2];   ///< per axis: [angle, rate]
	Eigen::Matrix2d P_[2];
};

/**
 * @brief Mean deck level (low-pass) and how far the deck rises above it (decaying peak), from
 * the deck height estimate. The hold height must clear the highest deck point (eq. 7).
 */
class DeckLevelMonitor
{
public:
	DeckLevelMonitor(float mean_tau_s = 5.f, float peak_tau_s = 20.f) : mean_tau_(mean_tau_s), peak_tau_(peak_tau_s) {}

	/// deck_z_ned: deck height in the local frame (NED, z down) [m]
	void update(uint64_t t_us, float deck_z_ned);
	void reset() { initialized_ = false; }

	bool initialized() const { return initialized_; }
	float mean_z() const { return mean_; }
	/// Largest recent rise of the deck above its mean level [m] (>= 0)
	float peak_rise() const { return peak_; }

private:
	float mean_tau_, peak_tau_;
	bool initialized_{false};
	uint64_t t_us_{0};
	float mean_{0.f};
	float peak_{0.f};
};

struct LandingWindowConfig
{
	float tilt_min{0.0f};      ///< b1: lower tilt bound [rad] (paper; 0 = none)
	float tilt_max{0.21f};     ///< b2: upper tilt bound [rad] (paper's experiment: pi/15 = 12 deg)
	float tilt_settled{0.035f};///< below this the deck counts as level, whichever way it is rotating [rad]
	float max_rise_rate{0.05f};///< deck must not rise faster than this [m/s] (paper: falling, i.e. < 0)
	float align_error{0.15f};  ///< horizontal error to the pad centre [m]
	float align_sigma{0.08f};  ///< horizontal 1-sigma of the pad estimate [m]
};

struct LandingWindow
{
	bool open{false};
	bool tilt_in_range{false};   ///< b1 <= |tilt| <= b2
	bool tilt_decreasing{false}; ///< tilt . tilt_rate < 0 (paper: phi * phi_dot < 0), or deck level
	bool deck_not_rising{false}; ///< heave condition (eq. 10)
	bool aligned{false};         ///< over the pad and sure of it (camera-based addition)
};

/**
 * @brief Condition 1 (eqs. 9-10), adapted to camera sensing:
 *   b1 <= |tilt| <= b2  and  (tilt . tilt_rate < 0  or  |tilt| < tilt_settled)
 *   and the deck is not rising faster than max_rise_rate
 *   and the drone is over the pad with a confident estimate.
 * @param deck_vz_ned  deck vertical velocity, NED (positive = moving down) [m/s]
 */
LandingWindow check_landing_window(const Eigen::Vector2f & tilt, const Eigen::Vector2f & tilt_rate,
				   float deck_vz_ned, float horizontal_error, float sigma_xy,
				   const LandingWindowConfig & cfg);

}  // namespace autonomous_landing
