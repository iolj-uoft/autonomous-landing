#include "autonomous_landing/landing_reference.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>

namespace autonomous_landing
{

QuarticApproach::QuarticApproach(float e0, float v0, float duration) : duration_(std::max(duration, 1e-3f))
{
	const double T = duration_;
	// a0, a1 from the initial state; a2..a4 from e(T) = e'(T) = e''(T) = 0
	Eigen::Matrix3d A;
	A << T * T, T * T * T, T * T * T * T,
	     2 * T, 3 * T * T, 4 * T * T * T,
	     2, 6 * T, 12 * T * T;
	const Eigen::Vector3d b(-e0 - v0 * T, -v0, 0.0);
	const Eigen::Vector3d x = A.colPivHouseholderQr().solve(b);
	a_ = {e0, v0, static_cast<float>(x(0)), static_cast<float>(x(1)), static_cast<float>(x(2))};
}

RefSample QuarticApproach::at(float t) const
{
	if (t >= duration_) {
		return {};
	}
	t = std::max(t, 0.f);
	RefSample r;
	r.pos = a_[0] + t * (a_[1] + t * (a_[2] + t * (a_[3] + t * a_[4])));
	r.vel = a_[1] + t * (2 * a_[2] + t * (3 * a_[3] + t * 4 * a_[4]));
	r.acc = 2 * a_[2] + t * (6 * a_[3] + t * 12 * a_[4]);
	return r;
}

Blend landing_blend(float t, float t_l, int n)
{
	n = std::max(n, 2);
	if (t_l <= 0.f || t >= t_l) {
		return {1.f, 0.f};
	}
	if (t <= 0.f) {
		return {0.f, 0.f};
	}
	const float half_pi = static_cast<float>(M_PI) / 2.f;
	const float s = t / t_l;
	const float inner = half_pi * s;
	const float g = half_pi * std::pow(std::sin(inner), n);
	const float dg_ds = half_pi * n * std::pow(std::sin(inner), n - 1) * std::cos(inner) * half_pi;

	Blend b;
	b.l = 1.f - std::pow(std::cos(g), n);
	b.l_dot = n * std::pow(std::cos(g), n - 1) * std::sin(g) * dg_ds / t_l;
	return b;
}

RefSample descent_reference(const Blend & b, float z_hold, float z_deck, float vz_deck)
{
	RefSample r;
	r.pos = (1.f - b.l) * z_hold + b.l * z_deck;
	r.vel = b.l_dot * (z_deck - z_hold) + b.l * vz_deck;
	return r;
}

}  // namespace autonomous_landing
