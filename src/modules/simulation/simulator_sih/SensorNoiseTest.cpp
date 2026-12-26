/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file SensorNoiseTest.cpp
 * The random streams of the simulated sensors are repeatable and do not depend on each other.
 */

#include <gtest/gtest.h>

#include <modules/simulation/SensorNoise.hpp>

#include <mathlib/math/WhiteGaussianNoise.hpp>

#include <cmath>
#include <cstdlib>
#include <random>

using simulation::GaussianNoise;

TEST(SensorNoiseTest, UniformSourceIsMinstdRand)
{
	// reset() leaves the state at a value of its own choosing, so find it by drawing once
	for (const uint32_t stream : {0u, 1u, 77u}) {
		GaussianNoise noise(1234, stream);
		std::minstd_rand reference(noise.next());

		for (int i = 0; i < 100000; i++) {
			ASSERT_EQ(noise.next(), reference()) << "stream " << stream << " draw " << i;
		}
	}
}

TEST(SensorNoiseTest, StreamsDoNotShareState)
{
	GaussianNoise reference(1234, 1);
	GaussianNoise actual(1234, 1);
	GaussianNoise other(1234, 2);

	for (int i = 0; i < 1000; i++) {
		// neither another stream nor the process wide rand() moves this one
		other.sample();
		other.sample();
		math::generate_wgn();
		rand();
		EXPECT_FLOAT_EQ(actual.sample(), reference.sample());
	}
}

TEST(SensorNoiseTest, ResetRestartsTheSequence)
{
	for (const uint32_t seed : {0u, 1u, 1234u, UINT32_MAX}) {
		GaussianNoise reference(seed, 3);
		GaussianNoise actual(42, 4);
		actual.sample(); // leaves a cached second sample behind
		actual.reset(seed, 3);

		for (int i = 0; i < 100; i++) {
			EXPECT_FLOAT_EQ(actual.sample(), reference.sample());
		}
	}
}

TEST(SensorNoiseTest, SeedsAndStreamsAreUncorrelated)
{
	GaussianNoise generators[] {GaussianNoise(1234, 1), GaussianNoise(1234, 2), GaussianNoise(1235, 1)};
	constexpr int n = 200000;
	double sum[3] {};
	double squared[3] {};
	double cross[3] {};

	for (int i = 0; i < n; i++) {
		float samples[3];

		for (int j = 0; j < 3; j++) {
			samples[j] = generators[j].sample();
			ASSERT_TRUE(std::isfinite(samples[j]));
			sum[j] += double(samples[j]);
			squared[j] += double(samples[j]) * double(samples[j]);
		}

		cross[0] += double(samples[0]) * double(samples[1]);
		cross[1] += double(samples[0]) * double(samples[2]);
		cross[2] += double(samples[1]) * double(samples[2]);
	}

	for (int j = 0; j < 3; j++) {
		EXPECT_NEAR(sum[j] / n, 0.0, 0.02);
		EXPECT_NEAR(squared[j] / n, 1.0, 0.02);
		EXPECT_NEAR(cross[j] / n, 0.0, 0.02);
	}
}

TEST(SensorNoiseTest, VectorUsesRequestedStandardDeviations)
{
	GaussianNoise reference(7, 0);
	GaussianNoise scaled(7, 0);

	for (int i = 0; i < 100; i++) {
		const matrix::Vector3f value = scaled.vector(0.f, 0.5f, 2.f);
		reference.sample();
		EXPECT_FLOAT_EQ(value(0), 0.f);
		EXPECT_FLOAT_EQ(value(1), reference.sample() * 0.5f);
		EXPECT_FLOAT_EQ(value(2), reference.sample() * 2.f);
	}
}
