#include <gtest/gtest.h>

#include "autonomous_landing/time_sync.hpp"

using namespace autonomous_landing;
using Eigen::AngleAxisf;
using Eigen::Matrix3f;
using Eigen::Quaternionf;
using Eigen::Vector3f;

TEST(Derotate, LevelPadBelowTiltedYawedDrone)
{
	// Drone yawed 30 deg and pitched 10 deg; level pad 1.5 m straight below (NED), tag z up
	const Quaternionf q_att = AngleAxisf(0.5236f, Vector3f::UnitZ()) * AngleAxisf(0.1745f, Vector3f::UnitY());
	const Matrix3f Rnb = q_att.toRotationMatrix();
	const Matrix3f Rbc = R_body_cam();
	const Vector3f p_ned(0, 0, 1.5f);
	Matrix3f R_ned_tag;
	R_ned_tag << 1, 0, 0, 0, -1, 0, 0, 0, -1;

	const Vector3f p_cam = Rbc.transpose() * Rnb.transpose() * p_ned;
	const Quaternionf q_cam_tag(Matrix3f(Rbc.transpose() * Rnb.transpose() * R_ned_tag));
	const PadMeasurement m = derotate(p_cam, q_cam_tag, q_att);

	EXPECT_NEAR((m.p_ned_rel - p_ned).norm(), 0.f, 1e-4f);
	EXPECT_NEAR((m.p_level - p_ned).norm(), 0.f, 1e-4f);  // straight below: same in level frame
	EXPECT_LT(m.pad_tilt_rad, 1e-3f);
	EXPECT_GT(p_cam.y(), 0.1f);  // nose-up: belly looks forward, pad appears towards the image bottom
}

TEST(Derotate, CameraAxesMatchMounting)
{
	// Level drone: pad ahead -> above image centre (y_cam < 0); pad right -> right of centre (x_cam > 0)
	const Matrix3f Rcb = R_body_cam().transpose();
	EXPECT_LT((Rcb * Vector3f(1, 0, 2)).y(), 0.f);
	EXPECT_GT((Rcb * Vector3f(0, 1, 2)).x(), 0.f);
}

TEST(AttitudeBuffer, InterpolatesAndRejectsOutOfRange)
{
	AttitudeBuffer b;
	b.add(1000, Quaternionf::Identity());
	b.add(2000, Quaternionf(AngleAxisf(0.2f, Vector3f::UnitX())));

	const auto mid = b.at(1500);
	ASSERT_TRUE(mid);
	EXPECT_NEAR(AngleAxisf(*mid).angle(), 0.1f, 1e-4f);
	EXPECT_FALSE(b.at(999));
	EXPECT_FALSE(b.at(2001));
}

TEST(AttitudeBuffer, DropsOutOfOrderAndResetsOnRestart)
{
	AttitudeBuffer b;
	b.add(1000, Quaternionf::Identity());
	b.add(2000, Quaternionf::Identity());
	b.add(10, Quaternionf::Identity());  // small step back: dropped
	EXPECT_EQ(b.oldest_us(), 1000u);
	EXPECT_EQ(b.newest_us(), 2000u);

	b.add(5'000'000, Quaternionf::Identity());
	b.add(100, Quaternionf::Identity());  // > 1 s back: restart
	EXPECT_EQ(b.oldest_us(), 100u);
	EXPECT_EQ(b.newest_us(), 100u);
}

TEST(PositionBuffer, InterpolatesLinearly)
{
	PositionBuffer b;
	b.add(1000, Vector3f(0, 0, 0));
	b.add(3000, Vector3f(2, -4, 1));
	const auto p = b.at(1500);
	ASSERT_TRUE(p);
	EXPECT_NEAR((*p - Vector3f(0.5f, -1.0f, 0.25f)).norm(), 0.f, 1e-6f);
	EXPECT_FALSE(b.at(3001));
}

TEST(TimedBuffer, OverwritesOldestWhenFullAndInterpolatesAcrossWrap)
{
	TimedBuffer<Vector3f, 4> b;  // tiny capacity to force wrap-around
	for (uint64_t i = 0; i < 10; ++i) {
		b.add(1000 * i, Vector3f(static_cast<float>(i), 0, 0));
	}
	EXPECT_EQ(b.size(), 4u);
	EXPECT_EQ(b.oldest_us(), 6000u);
	EXPECT_EQ(b.newest_us(), 9000u);
	EXPECT_FALSE(b.at(5999));
	for (uint64_t t = 6000; t <= 9000; t += 250) {  // every point between the four samples
		const auto p = b.at(t);
		ASSERT_TRUE(p);
		EXPECT_NEAR(p->x(), t / 1000.0f, 1e-5f);
	}
}

TEST(TimedBuffer, DropsSamplesOlderThanSpan)
{
	TimedBuffer<Vector3f, 64> b(5000);  // 5 ms span
	for (uint64_t i = 0; i <= 20; ++i) {
		b.add(1000 * i, Vector3f::Zero());
	}
	EXPECT_EQ(b.newest_us(), 20000u);
	EXPECT_EQ(b.oldest_us(), 15000u);
	EXPECT_EQ(b.size(), 6u);
}
