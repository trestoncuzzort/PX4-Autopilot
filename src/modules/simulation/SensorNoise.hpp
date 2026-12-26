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
 * @file SensorNoise.hpp
 * Private random streams for the simulated sensors.
 */

#pragma once

#include <math.h>
#include <stdint.h>

#include <matrix/matrix/math.hpp>
#include <parameters/param.h>

namespace simulation
{

/**
 * Repeatable stream of independent Gaussian samples with zero mean and unit standard deviation.
 *
 * Unlike math::generate_wgn(), which draws from the rand() shared by the whole process, the state is in the
 * object: what one sensor draws does not depend on how often another sensor, or another thread, draws.
 * Each instance must have a single owner.
 *
 * The uniform source is the Lehmer generator of std::minstd_rand, written out so that a sample needs neither
 * <random> nor a 64 bit division on a flight controller, followed by the polar Box-Muller transform also
 * used by math::generate_wgn().
 */
class GaussianNoise
{
public:
	GaussianNoise() = default;
	GaussianNoise(uint32_t seed, uint32_t stream) { reset(seed, stream); }

	/** restart the sequence that belongs to this seed and stream number */
	void reset(uint32_t seed, uint32_t stream)
	{
		// output function of SplitMix64, so that neighbouring seeds and streams start far apart
		// https://prng.di.unimi.it/splitmix64.c (public domain)
		uint64_t mixed = ((static_cast<uint64_t>(seed) << 32) | stream) + 0x9e3779b97f4a7c15ULL;
		mixed = (mixed ^ (mixed >> 30)) * 0xbf58476d1ce4e5b9ULL;
		mixed = (mixed ^ (mixed >> 27)) * 0x94d049bb133111ebULL;
		mixed ^= mixed >> 31;

		_state = static_cast<uint32_t>(mixed % (MODULUS - 1)) + 1; // 1 to MODULUS - 1
		_has_spare = false;
	}

	float sample()
	{
		if (_has_spare) {
			_has_spare = false;
			return _spare;
		}

		float v1;
		float v2;
		float s;

		do {
			v1 = uniform();
			v2 = uniform();
			s = v1 * v1 + v2 * v2;
		} while (s >= 1.f || s < 1e-8f);

		const float factor = sqrtf(-2.f * logf(s) / s);
		_spare = v2 * factor;
		_has_spare = true;
		return v1 * factor;
	}

	/** three independent samples with the given standard deviations */
	matrix::Vector3f vector(float stdx, float stdy, float stdz)
	{
		const float x = sample();
		const float y = sample();
		const float z = sample();
		return matrix::Vector3f(x * stdx, y * stdy, z * stdz);
	}

	/** next raw value of the uniform source, 1 to 2^31 - 2 */
	uint32_t next()
	{
		// state * 48271 mod (2^31 - 1): as 2^31 = 1 mod (2^31 - 1), the high bits fold onto the low ones
		const uint64_t product = static_cast<uint64_t>(_state) * 48271u;
		uint32_t folded = static_cast<uint32_t>(product & MODULUS) + static_cast<uint32_t>(product >> 31);

		if (folded >= MODULUS) {
			folded -= MODULUS;
		}

		_state = folded;
		return _state;
	}

private:
	static constexpr uint32_t MODULUS = 2147483647; // 2^31 - 1

	/** uniform in [-1, 1] */
	float uniform() { return 2.f * static_cast<float>(next()) / static_cast<float>(MODULUS - 1) - 1.f; }

	uint32_t _state{1};
	float _spare{0.f};
	bool _has_spare{false};
};

/**
 * Stream numbers of the simulated sensors.
 * Keep them stable: with SIM_NOISE_SEED they define the sequence of each sensor.
 */
enum class NoiseStream : uint32_t {
	SihAirspeed = 1,
	SihDistanceSensor = 2,
	SihOpticalFlow = 3,
	SihRangingBeacon = 4,
	SihWindTurbulence = 5,
	Barometer = 6,
	Magnetometer = 7,
	GnssPosition = 8,
	GnssVelocity = 9,
	AuxGlobalPosition = 10,
	DifferentialPressure = 11,

	// IMU instance i uses ImuFirst + 4 i + {0: accel noise, 1: accel bias, 2: gyro noise, 3: gyro bias}
	ImuFirst = 32,
};

/** seed of this run for all the streams, read once by each stream at its construction */
inline uint32_t noise_seed()
{
	// SIM_NOISE_SEED is defined with the parameters of sensor_baro_sim, which SIH and the common simulation
	// modules select in Kconfig. A build with other sensor_*_sim modules and without sensor_baro_sim has no
	// such parameter and keeps this default.
	int32_t seed = 1234;
	const param_t handle = param_find("SIM_NOISE_SEED");

	if (handle != PARAM_INVALID) {
		param_get(handle, &seed);
	}

	return static_cast<uint32_t>(seed);
}

/** the stream of one simulated sensor, seeded from SIM_NOISE_SEED */
class SensorNoise : public GaussianNoise
{
public:
	explicit SensorNoise(NoiseStream stream, uint32_t offset = 0) :
		GaussianNoise(noise_seed(), static_cast<uint32_t>(stream) + offset) {}
};

} // namespace simulation
