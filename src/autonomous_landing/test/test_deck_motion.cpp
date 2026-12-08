#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "autonomous_landing/deck_motion.hpp"
#include "autonomous_landing/time_sync.hpp"

using namespace autonomous_landing;
using Eigen::AngleAxisf;
using Eigen::Matrix3f;
using Eigen::Quaternionf;
using Eigen::Vector2d;
using Eigen::Vector2f;
using Eigen::Vector3f;

namespace
{
constexpr uint64_t kStart = 1'000'000'000;
}

TEST(DeckTilt, FromTagNormal)
{
	// Level drone, deck rolled 8 deg about north and pitched -5 deg about east
	const float roll = 0.1396f, pitch = -0.0873f;
	Matrix3f level_tag;
	level_tag << 1, 0, 0, 0, -1, 0, 0, 0, -1;  // tag z up
	const Matrix3f R_ned_tag = (AngleAxisf(pitch, Vector3f::UnitY()) * AngleAxisf(roll, Vector3f::UnitX())).toRotationMatrix() * level_tag;
	const Matrix3f Rcb = R_body_cam().transpose();
	const PadMeasurement m = derotate(Rcb * Vector3f(0, 0, 2), Quaternionf(Matrix3f(Rcb * R_ned_tag)), Quaternionf::Identity());
	EXPECT_NEAR(m.deck_tilt.x(), roll, 2e-3f);
	EXPECT_NEAR(m.deck_tilt.y(), pitch, 2e-3f);
}

TEST(TiltEstimator, TracksSwayAndItsDirection)
{
	// 10 deg roll sway, 6 s period; detections at 30 Hz with 1.5 deg noise; one flipped outlier
	TiltEstimator est;
	std::mt19937 rng(1);
	std::normal_distribution<double> noise(0.0, 0.026);
	const double A = 0.1745, w = 2 * M_PI / 6.0;
	int checked = 0, sign_ok = 0;
	double max_err = 0.0;
	for (int i = 0; i < 600; ++i) {  // 20 s
		const double t = i / 30.0;
		const uint64_t t_us = kStart + static_cast<uint64_t>(t * 1e6);
		Vector2d z(A * std::sin(w * t) + noise(rng), noise(rng));
		if (i == 400) {
			EXPECT_FALSE(est.update(t_us, Vector2d(-0.6, 0.5)));  // PnP flip: rejected
			continue;
		}
		est.update(t_us, z);
		if (t > 5.0) {
			max_err = std::max(max_err, std::abs(est.angle()(0) - A * std::sin(w * t)));
			const double true_rate = A * w * std::cos(w * t);
			// Near the sway peaks the rate crosses zero and the filter lags by a few samples, which
			// only delays the landing window (safe); check where the deck is clearly rotating
			if (std::abs(true_rate) > 0.3 * A * w) {
				++checked;
				sign_ok += (est.rate()(0) > 0) == (true_rate > 0);
			}
		}
	}
	EXPECT_LT(max_err, 0.04);                // < 2.3 deg
	EXPECT_GT(sign_ok, 0.95 * checked);      // rotating towards / away from level: what Condition 1 needs
}

TEST(DeckLevelMonitor, MeanAndPeakOfHeave)
{
	DeckLevelMonitor mon(5.f, 20.f);
	for (int i = 0; i < 3000; ++i) {  // 60 s at 50 Hz, 0.25 m heave, 4 s period, mean 0.3 m below origin
		const double t = i * 0.02;
		mon.update(kStart + static_cast<uint64_t>(t * 1e6), 0.3f + 0.25f * static_cast<float>(std::sin(2 * M_PI * t / 4.0)));
	}
	// A 5 s low-pass leaves ~0.25 / (w tau) = 3 cm of ripple on a 4 s heave
	EXPECT_NEAR(mon.mean_z(), 0.3f, 0.04f);
	EXPECT_NEAR(mon.peak_rise(), 0.25f, 0.04f);
}

TEST(LandingWindow, Condition1)
{
	const LandingWindowConfig cfg;
	const Vector2f tilt(0.1f, 0.f);
	// Tilted, rotating back towards level, deck falling, aligned: open
	EXPECT_TRUE(check_landing_window(tilt, Vector2f(-0.05f, 0.f), 0.1f, 0.05f, 0.03f, cfg).open);
	// Rotating away from level
	EXPECT_FALSE(check_landing_window(tilt, Vector2f(0.05f, 0.f), 0.1f, 0.05f, 0.03f, cfg).tilt_decreasing);
	// Too tilted
	EXPECT_FALSE(check_landing_window(Vector2f(0.3f, 0.f), Vector2f(-0.05f, 0.f), 0.1f, 0.05f, 0.03f, cfg).tilt_in_range);
	// Deck rising at 0.2 m/s (NED vz = -0.2)
	EXPECT_FALSE(check_landing_window(tilt, Vector2f(-0.05f, 0.f), -0.2f, 0.05f, 0.03f, cfg).deck_not_rising);
	// Level static deck: open regardless of the tilt-rate noise
	EXPECT_TRUE(check_landing_window(Vector2f(0.01f, 0.f), Vector2f(0.02f, 0.f), 0.f, 0.05f, 0.03f, cfg).open);
	// Off the pad or unsure
	EXPECT_FALSE(check_landing_window(tilt, Vector2f(-0.05f, 0.f), 0.1f, 0.3f, 0.03f, cfg).aligned);
	EXPECT_FALSE(check_landing_window(tilt, Vector2f(-0.05f, 0.f), 0.1f, 0.05f, 0.2f, cfg).aligned);
}
