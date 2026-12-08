#include <gtest/gtest.h>

#include "autonomous_landing/landing_reference.hpp"

using namespace autonomous_landing;

TEST(QuarticApproach, MeetsBoundaryConditions)
{
	const float e0 = -3.0f, v0 = 0.4f, T = 5.0f;  // 3 m above the hold height, sinking at 0.4 m/s
	const QuarticApproach q(e0, v0, T);
	EXPECT_NEAR(q.at(0.f).pos, e0, 1e-5f);
	EXPECT_NEAR(q.at(0.f).vel, v0, 1e-5f);
	const RefSample end = q.at(T - 1e-4f);
	EXPECT_NEAR(end.pos, 0.f, 1e-3f);
	EXPECT_NEAR(end.vel, 0.f, 1e-3f);
	EXPECT_NEAR(end.acc, 0.f, 1e-2f);
	EXPECT_FLOAT_EQ(q.at(T + 1.f).pos, 0.f);  // holds afterwards
}

TEST(QuarticApproach, VelocityIsTheDerivativeOfPosition)
{
	const QuarticApproach q(2.0f, -0.5f, 4.0f);
	for (float t = 0.1f; t < 3.9f; t += 0.3f) {
		const float h = 1e-3f;
		EXPECT_NEAR((q.at(t + h).pos - q.at(t - h).pos) / (2 * h), q.at(t).vel, 2e-3f);
		EXPECT_NEAR((q.at(t + h).vel - q.at(t - h).vel) / (2 * h), q.at(t).acc, 2e-3f);
	}
}

TEST(LandingBlend, SmoothFromZeroToOne)
{
	const float tl = 4.f;
	EXPECT_FLOAT_EQ(landing_blend(0.f, tl, 2).l, 0.f);
	EXPECT_FLOAT_EQ(landing_blend(tl, tl, 2).l, 1.f);
	EXPECT_NEAR(landing_blend(1e-3f, tl, 2).l_dot, 0.f, 1e-3f);    // no velocity jump at the start
	EXPECT_NEAR(landing_blend(tl - 1e-3f, tl, 2).l_dot, 0.f, 1e-3f);
	float prev = 0.f;
	for (float t = 0.05f; t < tl; t += 0.05f) {
		const Blend b = landing_blend(t, tl, 2);
		EXPECT_GE(b.l, prev);
		prev = b.l;
		const float h = 1e-3f;
		EXPECT_NEAR((landing_blend(t + h, tl, 2).l - landing_blend(t - h, tl, 2).l) / (2 * h), b.l_dot, 2e-3f);
	}
}

TEST(DescentReference, BlendsFromHoldOntoTheMovingDeck)
{
	const float z_hold = -2.0f, z_deck = 0.1f, vz_deck = -0.2f;  // deck slightly low, rising
	const RefSample start = descent_reference({0.f, 0.f}, z_hold, z_deck, vz_deck);
	EXPECT_FLOAT_EQ(start.pos, z_hold);
	EXPECT_FLOAT_EQ(start.vel, 0.f);
	const RefSample end = descent_reference({1.f, 0.f}, z_hold, z_deck, vz_deck);
	EXPECT_FLOAT_EQ(end.pos, z_deck);
	EXPECT_FLOAT_EQ(end.vel, vz_deck);  // follows the heave at touchdown
}
