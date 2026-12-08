#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "autonomous_landing/robust_controller.hpp"

using namespace autonomous_landing;
using Eigen::Vector3f;

TEST(RobustController, RejectsGainsThatCouldPointThrustDown)
{
	RobustControllerConfig cfg;
	cfg.u_bar = 2.0f;
	cfg.gamma2.z() = (kGravity - cfg.u_bar) / 2.f + 0.1f;
	EXPECT_THROW(cfg.validate(), std::invalid_argument);
	cfg.gamma2.z() = (kGravity - cfg.u_bar) / 2.f - 0.1f;
	EXPECT_NO_THROW(cfg.validate());
}

TEST(RobustController, OutputIsBoundedAndVerticalStaysBelowGravity)
{
	RobustControllerConfig cfg;
	RobustPositionController c(cfg);
	for (int i = 0; i < 200; ++i) {
		// Huge errors and velocity errors in all directions
		const float s = (i % 2) ? 1.f : -1.f;
		const Vector3f a = c.update(Vector3f(50, -50, 50) * s, Vector3f(20, 20, -20) * s, 0.02f);
		EXPECT_TRUE((a.cwiseAbs().array() <= cfg.max_accel().array() + 1e-4f).all());
		EXPECT_LT(std::abs(a.z()), kGravity);
	}
}

TEST(DynamicsEstimator, ConvergesToConstantDisturbance)
{
	// v' = a_cmd + d with a_cmd = 0: u_hat -> d
	DynamicsEstimator est(2.0f);
	const Vector3f d(0.5f, -0.3f, 0.8f);
	Vector3f v = Vector3f::Zero();
	const float dt = 0.02f;
	for (int i = 0; i < 500; ++i) {  // 10 s, 20 time constants
		v += dt * d;
		est.update(v, Vector3f::Zero(), dt);
	}
	EXPECT_LT((est.u_hat() - d).norm(), 0.02f);
}

TEST(RobustController, TracksHeavingSwayingTargetUnderWind)
{
	// Ideal acceleration tracking (PX4), constant wind, target moving like a swaying deck
	RobustControllerConfig cfg;
	RobustPositionController c(cfg);
	const Vector3f wind(0.4f, -0.3f, 0.5f);
	auto target = [](float t) {
		return Vector3f(0.5f * std::sin(0.4f * t), 0.3f * t, -2.0f + 0.2f * std::sin(1.2f * t));
	};
	auto target_vel = [](float t) {
		return Vector3f(0.2f * std::cos(0.4f * t), 0.3f, 0.24f * std::cos(1.2f * t));
	};

	Vector3f p(1.0f, -1.0f, -3.0f), v = Vector3f::Zero();
	const float dt = 0.02f;
	float max_err_late = 0.f;
	for (int i = 0; i < 2000; ++i) {  // 40 s
		const float t = i * dt;
		const Vector3f a = c.update(p - target(t), v - target_vel(t), dt);
		v += dt * (a + wind);
		p += dt * v;
		if (t > 20.f) {
			max_err_late = std::max(max_err_late, (p - target(t + dt)).norm());
		}
	}
	EXPECT_LT(max_err_late, 0.10f);
}

#include "autonomous_landing/landing_reference.hpp"

TEST(RobustLanding, ApproachHoldDescendOntoHeavingDeck)
{
	// Deck heaving 0.25 m at a 5 s period around z = 0 (NED); drone starts 5 m up.
	// Approach (5 s) to h = 2 m, hold until the deck is falling, blend down over 4 s to 0.5 m
	// above the deck (the handover height), following its heave. Ideal acceleration tracking.
	RobustPositionController c;
	const float h = 2.0f, w = 2.f * static_cast<float>(M_PI) / 5.f;
	auto deck_z = [&](float t) { return 0.25f * std::sin(w * t); };
	auto deck_vz = [&](float t) { return 0.25f * w * std::cos(w * t); };

	Vector3f p(0, 0, -5), v = Vector3f::Zero();
	const QuarticApproach approach(p.z() - (-h), 0.f, 5.0f);
	const float dt = 0.02f;
	float t = 0.f, t_descent = -1.f, min_clearance_before_descent = 1e9f;
	float rel_vz_at_handover = 0.f;
	bool handed_over = false;
	for (int i = 0; i < 3000 && !handed_over; ++i, t += dt) {
		RefSample zr;
		if (t < 5.f) {
			const RefSample e = approach.at(t);
			zr.pos = -h + e.pos;
			zr.vel = e.vel;
		} else if (t_descent < 0.f) {
			zr.pos = -h;
			if (t > 6.f && deck_vz(t) > 0.f) {  // landing window: deck falling (NED vz > 0)
				t_descent = t;
			}
		}
		if (t_descent >= 0.f) {
			zr = descent_reference(landing_blend(t - t_descent, 4.f, 2), -h, deck_z(t) - 0.5f, deck_vz(t));
		} else {
			min_clearance_before_descent = std::min(min_clearance_before_descent, deck_z(t) - p.z());
		}
		const float height = deck_z(t) - p.z();
		if (t_descent >= 0.f && (t - t_descent >= 4.f || height < 0.5f)) {
			handed_over = true;
			rel_vz_at_handover = v.z() - deck_vz(t);
			break;
		}
		const Vector3f a = c.update(Vector3f(p.x(), p.y(), p.z() - zr.pos), Vector3f(v.x(), v.y(), v.z() - zr.vel), dt);
		v += dt * a;
		p += dt * v;
	}
	ASSERT_TRUE(handed_over);
	EXPECT_GT(min_clearance_before_descent, h - 0.25f - 0.15f);  // never dips towards the deck while waiting
	EXPECT_LT(std::abs(rel_vz_at_handover), 0.25f);  // matching the heave at handover
	EXPECT_LT(std::abs(deck_z(t) - p.z() - 0.5f), 0.1f);  // at the handover height
}
