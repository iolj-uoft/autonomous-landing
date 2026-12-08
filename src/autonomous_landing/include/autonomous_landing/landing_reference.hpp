#pragma once

// Reference altitude for landing on a moving deck (Xia et al. 2022, "Landing a quadrotor UAV on
// a moving platform with sway motion using robust control", Sec. 3.1). Pure math, no ROS.
//
//   approach (eqs. 7-8): quartic from the current height/velocity to the hold height h, reached
//                        at t_a with zero velocity and acceleration
//   hold:                stay at h above the deck's mean level, tracking it horizontally
//   descent (eqs. 11-14): once the landing window opens (Condition 1), blend the reference
//                        from the hold height onto the instantaneous deck height with l(t)

#include <array>

namespace autonomous_landing
{

struct RefSample
{
	float pos{0.f};
	float vel{0.f};
	float acc{0.f};
};

/**
 * @brief Quartic e(t) = sum_k a_k t^k with e(0) = e0, e'(0) = v0 and e(T) = e'(T) = e''(T) = 0.
 *
 * Eq. 8 of the paper, written for the offset from the hold height (e = z - z_hold) so that the
 * target may drift slowly (the deck's mean level is re-estimated while approaching).
 * After T the offset stays 0.
 */
class QuarticApproach
{
public:
	QuarticApproach() = default;
	QuarticApproach(float e0, float v0, float duration);

	RefSample at(float t) const;
	float duration() const { return duration_; }

private:
	std::array<float, 5> a_{};
	float duration_{0.f};
};

/// Switching function l(t) and its derivative (eq. 11)
struct Blend
{
	float l{0.f};
	float l_dot{0.f};  ///< [1/s]
};

/**
 * @brief l = 1 - cos^n(pi/2 * sin^n(pi/2 * s)),  s = t / t_l clamped to [0, 1].
 * Smooth: l and dl/dt are 0 at s = 0 and l = 1, dl/dt = 0 at s = 1 (for n >= 2).
 * @param t    time since the descent started [s]
 * @param t_l  descent duration [s]
 * @param n    order, >= 2
 */
Blend landing_blend(float t, float t_l, int n);

/**
 * @brief Descent reference (eqs. 12, 14), all NED (z down):
 *   z_d  = (1 - l) z_hold + l z_deck
 *   dz_d = l_dot (z_deck - z_hold) + l vz_deck
 */
RefSample descent_reference(const Blend & b, float z_hold, float z_deck, float vz_deck);

}  // namespace autonomous_landing
