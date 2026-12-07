#include <gtest/gtest.h>

#include <cmath>

#include "autonomous_landing/patrol.hpp"

using namespace autonomous_landing;
using Eigen::Vector3f;

TEST(Patrol, OnTheCircleFliesTangentially)
{
	const PatrolConfig cfg;  // 5 m, 1 m/s, clockwise
	const Vector3f c(10, 0, -5);
	const auto cmd = compute_patrol(c + Vector3f(5, 0, 0), c, 0.f, cfg);  // due north of the centre
	EXPECT_NEAR(cmd.radius_error, 0.f, 1e-5f);
	EXPECT_NEAR(cmd.v_ned.x(), 0.f, 1e-5f);
	EXPECT_NEAR(cmd.v_ned.y(), cfg.speed, 1e-5f);  // clockwise from above: north side moves east
	EXPECT_NEAR(cmd.v_ned.z(), 0.f, 1e-5f);
}

TEST(Patrol, CounterClockwiseReversesDirection)
{
	PatrolConfig cfg;
	cfg.clockwise = false;
	const auto cmd = compute_patrol(Vector3f(5, 0, -5), Vector3f(0, 0, -5), 0.f, cfg);
	EXPECT_NEAR(cmd.v_ned.y(), -cfg.speed, 1e-5f);
}

TEST(Patrol, LeavesTheCentreAlongTheHintAndHoldsAltitude)
{
	const PatrolConfig cfg;
	const auto cmd = compute_patrol(Vector3f(0, 0, -4), Vector3f(0, 0, -5), 0.f, cfg);  // 1 m low
	EXPECT_GT(cmd.v_ned.x(), 0.5f);                        // outwards, towards north (hint 0)
	EXPECT_LE(cmd.v_ned.head<2>().norm(), cfg.v_xy_max + 1e-5f);
	EXPECT_LT(cmd.v_ned.z(), 0.f);                          // NED: negative z = climb
}

TEST(Patrol, ConvergesOntoTheCircleFromInsideAndOutside)
{
	const PatrolConfig cfg;
	const Vector3f c(0, 0, -5);
	for (const Vector3f & start : {Vector3f(0.5f, 0, -5), Vector3f(12, 3, -5)}) {
		Vector3f p = start;
		float max_late_err = 0.f;
		for (int i = 0; i < 600; ++i) {  // 60 s at 10 Hz, ideal velocity tracking
			const auto cmd = compute_patrol(p, c, 0.f, cfg);
			p += 0.1f * cmd.v_ned;
			if (i > 300) {
				max_late_err = std::max(max_late_err, std::abs(cmd.radius_error));
			}
		}
		EXPECT_LT(max_late_err, 0.05f);
	}
}
