#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "GroundHeight.hpp"

using formic_vio_est::GroundHeight;
using formic_vio_est::GroundHeightOutput;
using formic_vio_est::GroundSample;

namespace
{
constexpr float kSigmaMax = 0.3f;         // m
constexpr uint64_t kHoldUs = 2000000;     // 2 s
constexpr uint64_t kStartUs = 10000000;
constexpr uint64_t kMessagePeriodUs = 50000; // 20 Hz
constexpr uint64_t kEpoch = 7;
constexpr float kTolerance = 1e-5f;       // m
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

/// A GroundHeight with the limits of the tests.
GroundHeight makeGround()
{
	GroundHeight g;
	g.setLimits(kSigmaMax, kHoldUs);
	return g;
}

/// A message that passes every check: `agl` above the ground, taken where the output was at `z`.
GroundSample sample(float agl, float z, uint32_t plane_id = 1, uint64_t epoch = kEpoch)
{
	GroundSample s;
	s.epoch = epoch;
	s.plane_id = plane_id;
	s.known = true;
	s.agl = agl;
	s.sigma = 0.02f;
	s.z_at_pose = z;
	return s;
}
} // namespace

// Before the first message the height is not valid.
TEST(FormicGroundHeight, NotValidBeforeTheFirstMessage)
{
	GroundHeight g = makeGround();
	const GroundHeightOutput out = g.update(kStartUs, -1.f, false);

	EXPECT_FALSE(out.valid);
	EXPECT_TRUE(std::isnan(out.variance));
	EXPECT_EQ(out.reset_counter, 0);
}

// Rule 2: the level is kept, so the height follows the output between two messages.
TEST(FormicGroundHeight, HeightFollowsTheOutputBetweenMessages)
{
	GroundHeight g = makeGround();
	// the output is at z -5 (5 m above its origin) and the VIO sees the ground 2 m below
	ASSERT_TRUE(g.addSample(sample(2.f, -5.f), kEpoch, kStartUs));

	EXPECT_NEAR(g.update(kStartUs, -5.f, true).dist_bottom, 2.f, kTolerance);
	// the output descends 0.5 m with no new message
	const GroundHeightOutput out = g.update(kStartUs + 10000, -4.5f, true);
	EXPECT_TRUE(out.valid);
	EXPECT_NEAR(out.dist_bottom, 1.5f, kTolerance);
}

// Rule 2: a message belongs to a pose in the past. The level uses the output at that time.
TEST(FormicGroundHeight, LateMessageUsesTheOutputAtItsPose)
{
	GroundHeight g = makeGround();
	// at the pose the output was at -5 with 2 m below it; it has descended to -4.8 since
	ASSERT_TRUE(g.addSample(sample(2.f, -5.f), kEpoch, kStartUs));

	EXPECT_NEAR(g.update(kStartUs, -4.8f, true).dist_bottom, 1.8f, kTolerance);
}

// Rule 1: a message that cannot be trusted is not used and changes nothing.
TEST(FormicGroundHeight, UntrustedMessagesAreNotUsed)
{
	GroundHeight g = makeGround();
	ASSERT_TRUE(g.addSample(sample(2.f, -5.f), kEpoch, kStartUs));

	GroundSample unknown = sample(3.f, -5.f);
	unknown.known = false;
	GroundSample nan_agl = sample(kNaN, -5.f);
	GroundSample zero_agl = sample(0.f, -5.f);
	GroundSample below_zero = sample(-0.1f, -5.f);
	GroundSample large_sigma = sample(3.f, -5.f);
	large_sigma.sigma = kSigmaMax + 0.01f;
	GroundSample nan_sigma = sample(3.f, -5.f);
	nan_sigma.sigma = kNaN;
	GroundSample nan_z = sample(3.f, kNaN);
	GroundSample other_epoch = sample(3.f, -5.f, 1, kEpoch + 1);

	for (const GroundSample &s : {unknown, nan_agl, zero_agl, below_zero, large_sigma, nan_sigma, nan_z, other_epoch}) {
		EXPECT_FALSE(g.addSample(s, kEpoch, kStartUs + kMessagePeriodUs));
	}

	const GroundHeightOutput out = g.update(kStartUs + kMessagePeriodUs, -5.f, true);
	EXPECT_TRUE(out.valid);
	EXPECT_NEAR(out.dist_bottom, 2.f, kTolerance);
	EXPECT_EQ(out.reset_counter, 0);
}

// Rule 1: sigma at the limit is still trusted.
TEST(FormicGroundHeight, SigmaAtTheLimitIsTrusted)
{
	GroundHeight g = makeGround();
	GroundSample s = sample(2.f, -5.f);
	s.sigma = kSigmaMax;

	EXPECT_TRUE(g.addSample(s, kEpoch, kStartUs));
}

// Rule 3: the level is held for the hold time after the newest trusted message, then dropped.
TEST(FormicGroundHeight, LevelIsHeldThenNotValid)
{
	GroundHeight g = makeGround();
	ASSERT_TRUE(g.addSample(sample(2.f, -5.f), kEpoch, kStartUs));

	EXPECT_TRUE(g.update(kStartUs + kHoldUs, -5.f, true).valid);
	EXPECT_FALSE(g.update(kStartUs + kHoldUs + 1, -5.f, true).valid);
	// it stays dropped until a new trusted message
	EXPECT_FALSE(g.update(kStartUs + kHoldUs + 2, -5.f, true).valid);
	ASSERT_TRUE(g.addSample(sample(2.f, -5.f), kEpoch, kStartUs + kHoldUs + 3));
	EXPECT_TRUE(g.update(kStartUs + kHoldUs + 3, -5.f, true).valid);
}

// Rule 3: every trusted message starts the hold time again.
TEST(FormicGroundHeight, TrustedMessageRestartsTheHold)
{
	GroundHeight g = makeGround();
	ASSERT_TRUE(g.addSample(sample(2.f, -5.f), kEpoch, kStartUs));
	ASSERT_TRUE(g.addSample(sample(2.f, -5.f), kEpoch, kStartUs + kHoldUs));

	EXPECT_TRUE(g.update(kStartUs + 2 * kHoldUs, -5.f, true).valid);
}

// Rule 4: a new surface is a reset with the step of the height. The same surface is not.
TEST(FormicGroundHeight, NewSurfaceIsAReset)
{
	GroundHeight g = makeGround();
	ASSERT_TRUE(g.addSample(sample(2.f, -5.f, 1), kEpoch, kStartUs));
	// the same surface, the level moves 1 cm: no reset
	ASSERT_TRUE(g.addSample(sample(2.01f, -5.f, 1), kEpoch, kStartUs + kMessagePeriodUs));
	EXPECT_EQ(g.update(kStartUs + kMessagePeriodUs, -5.f, true).reset_counter, 0);

	// over a table 0.8 m high: the height steps from 2.01 to 1.21 m
	ASSERT_TRUE(g.addSample(sample(1.21f, -5.f, 2), kEpoch, kStartUs + 2 * kMessagePeriodUs));
	const GroundHeightOutput out = g.update(kStartUs + 2 * kMessagePeriodUs, -5.f, true);

	EXPECT_EQ(out.reset_counter, 1);
	EXPECT_NEAR(out.delta, -0.8f, kTolerance);
	EXPECT_NEAR(out.dist_bottom, 1.21f, kTolerance);
}

// Rule 4: a new VIO epoch that the output follows is a reset too.
TEST(FormicGroundHeight, NewEpochIsAReset)
{
	GroundHeight g = makeGround();
	ASSERT_TRUE(g.addSample(sample(2.f, -5.f, 1, kEpoch), kEpoch, kStartUs));
	ASSERT_TRUE(g.addSample(sample(2.3f, -5.f, 1, kEpoch + 1), kEpoch + 1, kStartUs + kMessagePeriodUs));

	const GroundHeightOutput out = g.update(kStartUs + kMessagePeriodUs, -5.f, true);
	EXPECT_EQ(out.reset_counter, 1);
	EXPECT_NEAR(out.delta, 0.3f, kTolerance);
}

// Rule 4: the first level after a time with no level is not a reset.
TEST(FormicGroundHeight, FirstLevelAfterADropIsNotAReset)
{
	GroundHeight g = makeGround();
	ASSERT_TRUE(g.addSample(sample(2.f, -5.f, 1), kEpoch, kStartUs));
	g.dropLevel();
	EXPECT_FALSE(g.update(kStartUs, -5.f, true).valid);

	ASSERT_TRUE(g.addSample(sample(1.f, -5.f, 2), kEpoch, kStartUs + kMessagePeriodUs));
	const GroundHeightOutput out = g.update(kStartUs + kMessagePeriodUs, -5.f, true);
	EXPECT_TRUE(out.valid);
	EXPECT_EQ(out.reset_counter, 0);
}

// Rule 5: the variance is sigma squared.
TEST(FormicGroundHeight, VarianceIsSigmaSquared)
{
	GroundHeight g = makeGround();
	GroundSample s = sample(2.f, -5.f);
	s.sigma = 0.1f;
	ASSERT_TRUE(g.addSample(s, kEpoch, kStartUs));

	EXPECT_NEAR(g.update(kStartUs, -5.f, true).variance, 0.01f, kTolerance);
}

// The height is never below 0.
TEST(FormicGroundHeight, HeightIsNeverBelowZero)
{
	GroundHeight g = makeGround();
	ASSERT_TRUE(g.addSample(sample(0.1f, -5.f), kEpoch, kStartUs));

	// the output goes 0.3 m down, below the level
	EXPECT_NEAR(g.update(kStartUs + 10000, -4.7f, true).dist_bottom, 0.f, kTolerance);
}

// Rule 8: with no level the number is the height above the arming place, and 0 while disarmed.
TEST(FormicGroundHeight, NumberWithoutLevelIsTheHeightAboveArming)
{
	GroundHeight g = makeGround();
	// disarmed on the ground, the output drifts: the number stays 0
	EXPECT_NEAR(g.update(kStartUs, -0.2f, false).dist_bottom, 0.f, kTolerance);
	EXPECT_NEAR(g.update(kStartUs + 5000, -0.3f, false).dist_bottom, 0.f, kTolerance);

	// armed at z -0.3, then a climb of 1.5 m
	EXPECT_NEAR(g.update(kStartUs + 10000, -0.3f, true).dist_bottom, 0.f, kTolerance);
	const GroundHeightOutput out = g.update(kStartUs + 15000, -1.8f, true);
	EXPECT_FALSE(out.valid);
	EXPECT_NEAR(out.dist_bottom, 1.5f, kTolerance);
}

// Rule 8: when the level is lost in flight, the number goes on as the height above the arming place.
TEST(FormicGroundHeight, NumberGoesOnWhenTheLevelIsLost)
{
	GroundHeight g = makeGround();
	g.update(kStartUs, 0.f, false);
	g.update(kStartUs + 5000, 0.f, true); // armed at z 0
	// 3 m above the arming place, over a table: the VIO sees 2.2 m
	ASSERT_TRUE(g.addSample(sample(2.2f, -3.f), kEpoch, kStartUs + 10000));
	EXPECT_NEAR(g.update(kStartUs + 10000, -3.f, true).dist_bottom, 2.2f, kTolerance);

	const GroundHeightOutput out = g.update(kStartUs + 10000 + kHoldUs + 1, -3.f, true);
	EXPECT_FALSE(out.valid);
	EXPECT_NEAR(out.dist_bottom, 3.f, kTolerance);
}

// Rule 8: a jump of the output does not move the number.
TEST(FormicGroundHeight, OutputJumpKeepsTheNumber)
{
	GroundHeight g = makeGround();
	g.update(kStartUs, 0.f, false);
	g.update(kStartUs + 5000, 0.f, true); // armed at z 0
	EXPECT_NEAR(g.update(kStartUs + 10000, -2.f, true).dist_bottom, 2.f, kTolerance);

	// a new segment: the output jumps 0.4 m down in its frame
	g.shiftOutput(0.4f);
	EXPECT_NEAR(g.update(kStartUs + 15000, -1.6f, true).dist_bottom, 2.f, kTolerance);
}

// A disarm sets the arming place anew.
TEST(FormicGroundHeight, DisarmSetsTheArmingPlaceAnew)
{
	GroundHeight g = makeGround();
	g.update(kStartUs, 0.f, true);
	EXPECT_NEAR(g.update(kStartUs + 5000, -2.f, true).dist_bottom, 2.f, kTolerance);

	// landed on a table 1 m above the first place, disarmed, armed again
	g.update(kStartUs + 10000, -1.f, false);
	EXPECT_NEAR(g.update(kStartUs + 15000, -1.f, true).dist_bottom, 0.f, kTolerance);
	EXPECT_NEAR(g.update(kStartUs + 20000, -1.5f, true).dist_bottom, 0.5f, kTolerance);
}
