#include <gtest/gtest.h>

#include <random>

#include "autonomous_landing/pad_kalman_filter.hpp"

using namespace autonomous_landing;
using Vec3 = Eigen::Vector3d;

namespace
{
constexpr uint64_t kStart = 1'000'000'000;  // arbitrary ROS time [us]
}

TEST(PadKalmanFilter, InitializesOnFirstMeasurement)
{
	PadKalmanFilter kf;
	EXPECT_FALSE(kf.initialized());
	EXPECT_EQ(kf.update(kStart, kStart, Vec3(1, 2, 3), Vec3::Zero(), Vec3::Zero()), PadKalmanFilter::UpdateResult::Initialized);
	EXPECT_TRUE(kf.initialized());
	EXPECT_NEAR((kf.p_rel() - Vec3(1, 2, 3)).norm(), 0.0, 1e-9);
}

TEST(PadKalmanFilter, PredictFollowsDroneMotion)
{
	// Drone flies 1 m north towards a static pad 2 m north: p_rel shrinks by 1 m
	PadKalmanFilter kf;
	kf.update(kStart, kStart, Vec3(2, 0, 3), Vec3::Zero(), Vec3::Zero());
	kf.predict(kStart + 1'000'000, Vec3(1, 0, 0));
	EXPECT_NEAR(kf.p_rel().x(), 1.0, 1e-6);
	EXPECT_NEAR(kf.p_rel().z(), 3.0, 1e-6);
}

TEST(PadKalmanFilter, ConvergesOnNoisyDelayedMeasurementsWhileFlying)
{
	// Drone circles over a static pad; detections at 25 Hz, 60 ms old, 3 cm noise
	PadKfConfig cfg;
	PadKalmanFilter kf(cfg);
	std::mt19937 rng(42);
	std::normal_distribution<double> noise(0.0, 0.03);

	const Vec3 pad(0.5, -0.3, 0.0);  // NED, pad at ground level
	auto drone_pos = [](double t) { return Vec3(std::cos(t), std::sin(t), -4.0 + 0.2 * t); };

	double max_err_late = 0.0;
	for (int i = 0; i < 250; ++i) {  // 10 s
		const double t = i * 0.04;
		const double t_meas = t - 0.06;
		const Vec3 z = pad - drone_pos(t_meas) + Vec3(noise(rng), noise(rng), noise(rng));
		const uint64_t now = kStart + static_cast<uint64_t>(t * 1e6);
		const uint64_t meas = kStart + static_cast<uint64_t>(std::max(0.0, t_meas) * 1e6);
		const auto r = kf.update(now, meas, z, drone_pos(t), drone_pos(t_meas));
		EXPECT_NE(r, PadKalmanFilter::UpdateResult::Reinitialized);

		if (t > 3.0) {
			max_err_late = std::max(max_err_late, (kf.p_rel() - (pad - drone_pos(t))).norm());
		}
	}
	// Without the delay compensation the error would be ~6 cm (1 m/s * 60 ms) on top of noise
	EXPECT_LT(max_err_late, 0.06);
	EXPECT_LT(kf.v_pad().norm(), 0.1);  // static pad
}

TEST(PadKalmanFilter, RejectsOutlierThenReinitializesIfPersistent)
{
	PadKfConfig cfg;
	cfg.max_consecutive_rejects = 3;
	PadKalmanFilter kf(cfg);
	uint64_t t = kStart;
	for (int i = 0; i < 20; ++i, t += 40'000) {
		kf.update(t, t, Vec3(0, 0, 2), Vec3::Zero(), Vec3::Zero());
	}
	using R = PadKalmanFilter::UpdateResult;
	EXPECT_EQ(kf.update(t, t, Vec3(3, 0, 2), Vec3::Zero(), Vec3::Zero()), R::Rejected);
	EXPECT_NEAR(kf.p_rel().x(), 0.0, 0.01);  // outlier did not move the estimate
	t += 40'000;
	EXPECT_EQ(kf.update(t, t, Vec3(3, 0, 2), Vec3::Zero(), Vec3::Zero()), R::Rejected);
	t += 40'000;
	EXPECT_EQ(kf.update(t, t, Vec3(3, 0, 2), Vec3::Zero(), Vec3::Zero()), R::Reinitialized);
	EXPECT_NEAR(kf.p_rel().x(), 3.0, 1e-6);
}

TEST(PadKalmanFilter, ReinitializesAfterLongGap)
{
	PadKfConfig cfg;
	cfg.reset_after_s = 3.0;
	PadKalmanFilter kf(cfg);
	kf.update(kStart, kStart, Vec3(0, 0, 2), Vec3::Zero(), Vec3::Zero());
	EXPECT_EQ(kf.update(kStart + 4'000'000, kStart + 4'000'000, Vec3(1, 1, 1), Vec3::Zero(), Vec3::Zero()),
		PadKalmanFilter::UpdateResult::Reinitialized);
	EXPECT_NEAR(kf.since_update_s(kStart + 4'500'000), 0.5, 1e-9);
}

TEST(PadKalmanFilter, UncertaintyGrowsWhileCoasting)
{
	PadKalmanFilter kf;
	uint64_t t = kStart;
	for (int i = 0; i < 50; ++i, t += 40'000) {
		kf.update(t, t, Vec3(0, 0, 2), Vec3::Zero(), Vec3::Zero());
	}
	const double s0 = kf.sigma_xy();
	kf.predict(t + 1'000'000, Vec3::Zero());
	EXPECT_GT(kf.sigma_xy(), s0 * 1.5);
}

TEST(PadKalmanFilter, IndependentOfSimSpeed)
{
	// Sim at 0.6x real time: the drone moves 1 m per sim-second = 0.6 m per ROS second.
	// Fed with positions, the filter tracks exactly; nothing depends on PX4's time base.
	PadKalmanFilter kf;
	const Vec3 pad(0.0, 0.0, 0.0);
	auto drone_pos = [](double t_ros) { return Vec3(0.6 * t_ros, 0.0, -3.0); };
	double max_err = 0.0;
	for (int i = 0; i < 100; ++i) {  // 4 s ROS time, exact detections 30 ms old
		const double t = i * 0.04, tm = std::max(0.0, t - 0.03);
		const uint64_t now = kStart + static_cast<uint64_t>(t * 1e6);
		const uint64_t meas = kStart + static_cast<uint64_t>(tm * 1e6);
		kf.update(now, meas, pad - drone_pos(tm), drone_pos(t), drone_pos(tm));
		max_err = std::max(max_err, (kf.p_rel() - (pad - drone_pos(t))).norm());
	}
	EXPECT_LT(max_err, 1e-6);
	EXPECT_LT(kf.v_pad().norm(), 1e-6);
}
