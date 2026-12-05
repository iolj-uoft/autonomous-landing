#include <gtest/gtest.h>

#include "autonomous_landing/pad_landing_controller.hpp"

using namespace autonomous_landing;
using Eigen::Vector3f;

TEST(PadLanding, CentresWithoutDescendingWhenFarOff)
{
	const PadLandingConfig cfg;
	const auto cmd = compute_pad_landing(Vector3f(0.0f, 2.0f, 5.0f), 0.02f, cfg);  // 2 m east, 5 m up
	EXPECT_FALSE(cmd.commit);
	EXPECT_FALSE(cmd.descending);
	EXPECT_FLOAT_EQ(cmd.v_ned.z(), 0.0f);
	EXPECT_NEAR(cmd.v_ned.y(), cfg.v_xy_max, 1e-5f);  // clamped, towards the pad
	EXPECT_NEAR(cmd.v_ned.x(), 0.0f, 1e-6f);
}

TEST(PadLanding, DescendsWhenCentredAndSlowsNearThePad)
{
	const PadLandingConfig cfg;
	const auto high = compute_pad_landing(Vector3f(0.05f, 0.0f, 4.0f), 0.02f, cfg);
	const auto low = compute_pad_landing(Vector3f(0.05f, 0.0f, 1.0f), 0.02f, cfg);
	EXPECT_TRUE(high.descending);
	EXPECT_TRUE(low.descending);
	EXPECT_GT(high.v_ned.z(), low.v_ned.z());
	EXPECT_GE(low.v_ned.z(), cfg.descend_min);
	EXPECT_LE(high.v_ned.z(), cfg.descend_max);
}

TEST(PadLanding, AlignmentToleranceShrinksWithHeight)
{
	const PadLandingConfig cfg;
	// 0.4 m off: fine to descend at 4 m (tol 0.6), not at 1.5 m (tol 0.225)
	EXPECT_TRUE(compute_pad_landing(Vector3f(0.4f, 0.0f, 4.0f), 0.02f, cfg).descending);
	EXPECT_FALSE(compute_pad_landing(Vector3f(0.4f, 0.0f, 1.5f), 0.02f, cfg).descending);
}

TEST(PadLanding, CommitsOnlyLowCentredAndCertain)
{
	const PadLandingConfig cfg;
	EXPECT_TRUE(compute_pad_landing(Vector3f(0.03f, 0.0f, 0.7f), 0.02f, cfg).commit);
	EXPECT_FALSE(compute_pad_landing(Vector3f(0.03f, 0.0f, 1.0f), 0.02f, cfg).commit);  // too high
	EXPECT_FALSE(compute_pad_landing(Vector3f(0.20f, 0.0f, 0.7f), 0.02f, cfg).commit);  // off centre
	EXPECT_FALSE(compute_pad_landing(Vector3f(0.03f, 0.0f, 0.7f), 0.20f, cfg).commit);  // uncertain
}
