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

// Pins SIH's physics at default settings: fixed actuator inputs in, vehicle state out. No flight stack, no
// scheduling and no sensor noise are involved, so a difference means the equations changed. A scheduling change
// must not touch the expected values, and a new simulated condition is expected to leave them alone while it is
// at its default.
//
// State is compared at three points: in the air under power, in the air on the way down or gliding, and at the
// end, by which time most vehicles are back on the ground. The tolerances allow for rounding between compilers.
// To compare two builds from one compiler exactly, compare the "state hash" lines this test prints, which
// cover every bit of the integrated state at every step.
//
// To record new expected values after an intended physics change, run build/px4_sitl_test/functional-SihPhysics
// and copy the table rows it prints into kExpected.

#include <gtest/gtest.h>

#include "aero.hpp"
#include "sih.hpp"

#include <cinttypes>
#include <cstdio>
#include <cstring>

#include <parameters/param.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/actuator_outputs.h>

namespace
{

struct Checkpoint {
	float position[3];
	float velocity[3];
	float q[4];
	float rates[3];
};

struct Expected {
	const char *name;
	Checkpoint at[3];
};

struct ParamValue {
	const char *name;
	float value;
};

constexpr float kDt = 0.004f; // 250 Hz, the default SITL rate
constexpr int kSteps = 2500;  // 10 s of simulated time
constexpr int kCheckpointSteps[3] = {600, 1600, kSteps};

float wave(int step, float period_s, float phase = 0.f)
{
	return sinf(2.f * M_PI_F * (step * kDt) / period_s + phase);
}

// Rotors: climb, tilt about each axis, cut the throttle and hit the ground. Each rotor moves differently, so that
// every thrust and moment term is exercised.
void multirotor_inputs(int step, float *u, int rotors, float difference = 0.1f)
{
	const float base = (step < 750) ? 0.7f : (step < 1750) ? 0.55f : 0.f;

	for (int i = 0; i < rotors; i++) {
		u[i] = (base > 0.f) ? base + difference * wave(step, 0.7f + 0.13f * i, 0.5f * i) : 0.f;
	}
}

// A wing: pusher on, surfaces moving, then pusher off to glide down onto the ground.
void wing_inputs(int step, float *u, int roll_index, int pitch_index, int yaw_index, int motor_index)
{
	u[roll_index] = 0.3f * wave(step, 1.1f);
	u[pitch_index] = 0.3f * wave(step, 1.7f, 0.4f);
	u[yaw_index] = 0.2f * wave(step, 2.3f, 0.9f);
	u[motor_index] = (step < 1750) ? 0.8f : 0.f;
}

} // namespace

class SihPhysicsTest : public ::testing::Test
{
protected:
	using Inputs = void (*)(int step, float *outputs);

	void SetUp() override
	{
		param_control_autosave(false);
	}

	void run_vehicle(int vehicle_type, Inputs inputs, const ParamValue *params, size_t param_count, const Expected &expected)
	{
		param_reset_all();

		for (size_t i = 0; i < param_count; i++) {
			set_param(params[i].name, params[i].value);
		}

		Sih::_terrain = new Terrain{}; // flat ground at SIH_LOC_H0, deleted by ~Sih()
		Sih sih;
		sih.updateParams();
		sih._vehicle = static_cast<Sih::VehicleType>(vehicle_type);
		sih.parameters_updated();

		uORB::Publication<actuator_outputs_s> actuator_pub{ORB_ID(actuator_outputs_sim)};
		uint64_t hash = 14695981039346656037ull; // FNV-1a over every bit of the state at every step
		int checkpoint = 0;

		printf("{\"%s\", {\n", expected.name);

		for (int step = 1; step <= kSteps; step++) {
			actuator_outputs_s actuators{};
			actuators.timestamp = step;
			actuators.noutputs = actuator_outputs_s::NUM_ACTUATOR_OUTPUTS;
			inputs(step, actuators.output);
			actuator_pub.publish(actuators);

			sih.read_motors(kDt);
			sih.generate_force_and_torques(kDt);
			sih.equations_of_motion(kDt);

			hash = hash_state(hash, sih);

			if (step == kCheckpointSteps[checkpoint]) {
				check(sih, expected.at[checkpoint], expected.name, step);
				checkpoint++;
			}
		}

		printf("}},\n%s: state hash %016" PRIx64 "\n", expected.name, hash);
	}

	// these read the simulator's private state, which only the fixture itself may do
	void check_wind_without_turbulence();
	void check_wind_turbulence();

private:
	static void check(const Sih &sih, const Checkpoint &expected, const char *name, int step)
	{
		const matrix::Quatf &q = sih._q;
		printf("\t{{%.6ff, %.6ff, %.6ff}, {%.6ff, %.6ff, %.6ff}, {%.6ff, %.6ff, %.6ff, %.6ff}, {%.6ff, %.6ff, %.6ff}},\n",
		       (double)sih._lpos(0), (double)sih._lpos(1), (double)sih._lpos(2),
		       (double)sih._v_N(0), (double)sih._v_N(1), (double)sih._v_N(2),
		       (double)q(0), (double)q(1), (double)q(2), (double)q(3),
		       (double)sih._w_B(0), (double)sih._w_B(1), (double)sih._w_B(2));

		for (int i = 0; i < 3; i++) {
			EXPECT_NEAR(sih._lpos(i), expected.position[i], 0.005f) << name << " step " << step << " position " << i;
			EXPECT_NEAR(sih._v_N(i), expected.velocity[i], 0.005f) << name << " step " << step << " velocity " << i;
			EXPECT_NEAR(sih._w_B(i), expected.rates[i], 0.005f) << name << " step " << step << " rate " << i;
		}

		for (int i = 0; i < 4; i++) {
			EXPECT_NEAR(q(i), expected.q[i], 0.001f) << name << " step " << step << " quaternion " << i;
		}
	}

	static void set_param(const char *name, float value)
	{
		const param_t handle = param_find(name);
		ASSERT_NE(handle, PARAM_INVALID) << name;
		ASSERT_EQ(param_set_no_notification(handle, &value), PX4_OK) << name;
	}

	template <typename T>
	static uint64_t mix(uint64_t hash, const T &value)
	{
		const unsigned char *bytes = reinterpret_cast<const unsigned char *>(&value);

		for (size_t i = 0; i < sizeof(T); i++) {
			hash = (hash ^ bytes[i]) * 1099511628211ull;
		}

		return hash;
	}

	static uint64_t hash_state(uint64_t hash, const Sih &sih)
	{
		hash = mix(hash, sih._p_E);
		hash = mix(hash, sih._v_E);
		hash = mix(hash, sih._q_E);
		hash = mix(hash, sih._w_B);
		hash = mix(hash, sih._specific_force_E);
		hash = mix(hash, sih._grounded);
		return hash;
	}
};

// Values from the stock airframes in ROMFS/px4fmu_common/init.d-posix/airframes
static constexpr ParamValue kAirplane[] = {
	{"SIH_MASS", 0.3f}, {"SIH_IXX", 0.00402f}, {"SIH_IYY", 0.0144f}, {"SIH_IZZ", 0.0177f}, {"SIH_IXZ", 0.00046f}, {"SIH_KDV", 0.2f},
	{"SIH_F_CT0", 0.131f}, {"SIH_F_CT1", 0.004f}, {"SIH_F_CT2", -0.146f}, {"SIH_F_CP0", 0.0777f}, {"SIH_F_CP1", 0.0498f}, {"SIH_F_CP2", -0.11f},
	{"SIH_F_DIA_INCH", 8.f}, {"SIH_F_RPM_MAX", 13000.f},
};
static constexpr ParamValue kTailsitter[] = {
	{"SIH_T_MAX", 2.f}, {"SIH_Q_MAX", 0.0165f}, {"SIH_MASS", 0.2f}, {"SIH_IXX", 0.00354f}, {"SIH_IYY", 0.000625f}, {"SIH_IZZ", 0.003f},
	{"SIH_IXZ", 0.f}, {"SIH_KDV", 0.2f}, {"SIH_L_ROLL", 0.145f},
};
static constexpr ParamValue kStandardVtol[] = {
	{"SIH_T_MAX", 1.f}, {"SIH_Q_MAX", 0.00825f}, {"SIH_MASS", 0.2f}, {"SIH_IXX", 0.00354f}, {"SIH_IYY", 0.000625f}, {"SIH_IZZ", 0.003f},
	{"SIH_IXZ", 0.f}, {"SIH_KDV", 0.2f}, {"SIH_L_ROLL", 0.2f}, {"SIH_F_T_MAX", 6.f}, {"SIH_F_Q_MAX", 0.03f},
	{"SIH_F_CT0", 0.131f}, {"SIH_F_CT1", 0.004f}, {"SIH_F_CT2", -0.146f}, {"SIH_F_CP0", 0.0777f}, {"SIH_F_CP1", 0.0498f}, {"SIH_F_CP2", -0.11f},
	{"SIH_F_DIA_INCH", 8.f}, {"SIH_F_RPM_MAX", 9000.f},
};
static constexpr ParamValue kRover[] = {
	{"SIH_MASS", 20.f}, {"SIH_IXX", 0.4333f}, {"SIH_IYY", 1.6833f}, {"SIH_IZZ", 2.0833f}, {"SIH_IXZ", 0.f}, {"SIH_KDV", 50.f}, {"SIH_KDW", 10.f},
};
static constexpr ParamValue kRoverDifferential[] = {
	{"SIH_MASS", 20.f}, {"SIH_IXX", 0.75f}, {"SIH_IYY", 1.2167f}, {"SIH_IZZ", 1.6667f}, {"SIH_IXZ", 0.f}, {"SIH_KDW", 1.f},
};
#if defined(CONFIG_CONTROL_ALLOCATOR_THRUST_VECTORING)
static constexpr ParamValue kDuctedFan[] = {
	{"SIH_MASS", 1.5f}, {"SIH_IXX", 0.0126f}, {"SIH_IYY", 0.0126f}, {"SIH_IZZ", 0.005f}, {"SIH_T_MAX", 29.4f}, {"SIH_Q_MAX", 0.01f}, {"SIH_KDV", 0.1f},
};
#endif
static constexpr ParamValue kQuadWind[] = {{"SIH_WIND_N", 4.f}, {"SIH_WIND_E", -3.f}};

// Recorded on Linux x86-64 (GCC) from the simulator as it was when this test was added.
// See the note at the top of this file before changing one.
static constexpr Expected kExpected[] = {
	{
		"quadcopter", {
			{{-2.696105f, 3.690115f, -7.347504f}, {-3.228589f, 4.067163f, -4.889825f}, {-0.964292f, -0.214657f, -0.154512f, -0.013748f}, {-0.967647f, 0.578976f, -0.085849f}},
			{{-22.565607f, 23.654877f, -19.570892f}, {-5.640412f, 5.341545f, -1.140059f}, {-0.951118f, -0.256831f, -0.171355f, 0.007076f}, {0.633445f, 0.052025f, 0.032035f}},
			{{-34.940483f, 35.142128f, 0.049988f}, {0.000000f, 0.000000f, -0.000000f}, {-0.742712f, -0.631681f, 0.205533f, 0.084343f}, {0.065837f, -0.033259f, -0.005685f}},
		}
	},
	{
		"quadcopter_wind", {
			{{-6.575285f, 6.590127f, -7.347687f}, {-5.996212f, 6.142432f, -4.890030f}, {-0.964292f, -0.214657f, -0.154511f, -0.013748f}, {-0.967647f, 0.578976f, -0.085849f}},
			{{-40.317131f, 36.923855f, -19.572632f}, {-9.474447f, 8.215927f, -1.140592f}, {-0.951118f, -0.256830f, -0.171354f, 0.007074f}, {0.633445f, 0.052025f, 0.032035f}},
			{{-65.221062f, 57.775234f, 0.049988f}, {-0.000000f, -0.000000f, -0.000000f}, {-0.742713f, -0.631680f, 0.205534f, 0.084339f}, {0.065837f, -0.033259f, -0.005685f}},
		}
	},
	{
		"hexacopter", {
			{{1.006070f, -2.627229f, -8.717590f}, {0.886468f, -2.839874f, -6.383757f}, {-0.992552f, 0.114596f, 0.040907f, -0.005845f}, {0.031611f, -0.128125f, 0.013492f}},
			{{4.914899f, -17.096619f, -21.389435f}, {0.744295f, -3.854656f, 0.237338f}, {-0.992672f, 0.118233f, 0.023948f, -0.007020f}, {0.049272f, -0.010342f, 0.012031f}},
			{{6.365442f, -24.915810f, 0.046631f}, {-0.000000f, 0.000000f, -0.000000f}, {-0.988253f, 0.146513f, 0.043255f, 0.004228f}, {-0.004196f, -0.003010f, -0.001604f}},
		}
	},
	{
		"fixed_wing", {
			{{8.815232f, 23.912663f, -0.484100f}, {-14.731485f, 7.492064f, -1.127489f}, {-0.177648f, -0.155793f, -0.685074f, -0.689089f}, {2.595141f, 1.291492f, 0.760665f}},
			{{-37.053535f, -11.611351f, 0.001251f}, {-12.940037f, -10.809267f, 0.000004f}, {-0.112302f, 0.354776f, -0.896749f, 0.239506f}, {-1.561567f, 0.009225f, 0.214245f}},
			{{-59.477108f, -8.014835f, 0.001251f}, {-0.656898f, 1.234086f, -0.000000f}, {0.248297f, -0.436353f, -0.733815f, 0.457669f}, {0.028978f, 0.026372f, 0.040759f}},
		}
	},
	{
		"tailsitter", {
			{{-3.179388f, -2.421204f, -3.522491f}, {-3.347741f, -2.661759f, -1.718001f}, {-0.828616f, 0.212591f, -0.106166f, 0.506882f}, {-1.069764f, 0.988125f, -2.810278f}},
			{{-17.313040f, -10.521967f, 0.049988f}, {0.000000f, 0.000000f, 0.000000f}, {-0.654144f, 0.253749f, -0.542553f, 0.461892f}, {-0.235989f, -0.213743f, 2.901945f}},
			{{-17.313040f, -10.521967f, 0.049988f}, {-0.000000f, -0.000000f, -0.000000f}, {-0.590593f, 0.277596f, -0.496450f, 0.572432f}, {0.000000f, 0.000000f, -0.000000f}},
		}
	},
	{
		"standard_vtol", {
			{{1.641248f, 14.700414f, -4.938080f}, {-12.065121f, 1.899225f, 3.242651f}, {0.018642f, -0.161752f, -0.686863f, -0.708314f}, {1.332315f, 1.585491f, 0.764862f}},
			{{-5.524861f, 12.602441f, 0.044739f}, {-0.000000f, 0.000000f, -0.000000f}, {-0.026468f, -0.436874f, 0.255892f, -0.861951f}, {2.603107f, -0.042706f, -0.021727f}},
			{{-5.524861f, 12.602441f, 0.044739f}, {-0.000000f, 0.000000f, -0.000000f}, {0.444124f, -0.237003f, -0.715878f, -0.483842f}, {0.000000f, -0.000000f, 0.000000f}},
		}
	},
	{
		"rover", {
			{{3.646122f, 2.419154f, 0.000153f}, {1.941183f, 0.933893f, -0.000000f}, {-0.975234f, 0.000000f, -0.000001f, -0.221176f}, {0.000000f, 0.000000f, -0.982506f}},
			{{11.064514f, 5.134786f, 0.000153f}, {2.028618f, -0.114826f, 0.000000f}, {-0.999633f, 0.000001f, -0.000002f, 0.027094f}, {0.000000f, 0.000000f, 0.188316f}},
			{{12.661577f, 5.499758f, 0.000153f}, {0.000445f, 0.000328f, -0.000000f}, {-0.958124f, 0.000000f, -0.000003f, -0.286352f}, {0.000000f, 0.000000f, 0.000000f}},
		}
	},
	{
		"rover_differential", {
			{{1.493744f, -1.322732f, 0.000153f}, {0.740459f, -0.672581f, 0.000000f}, {-0.932796f, 0.000000f, -0.000001f, 0.360405f}, {0.000000f, 0.000000f, 1.095156f}},
			{{4.709916f, -3.173387f, 0.000153f}, {0.999556f, -0.033102f, 0.000000f}, {-0.999863f, -0.000000f, -0.000001f, 0.016554f}, {0.000000f, 0.000000f, 0.006393f}},
			{{5.507452f, -3.384733f, 0.000153f}, {0.000000f, -0.000000f, 0.000000f}, {-0.952388f, 0.000000f, -0.000002f, 0.304890f}, {0.000000f, 0.000000f, -0.000000f}},
		}
	},
	{
		"ducted_fan", {
			{{-0.637888f, -0.394717f, -9.710846f}, {-2.161721f, -1.256791f, -7.802713f}, {-0.812676f, -0.227684f, -0.163148f, -0.510981f}, {0.932875f, -2.806809f, 0.277254f}},
			{{6.823424f, -6.408971f, -5.772278f}, {4.596826f, -0.388771f, 12.539218f}, {0.848634f, 0.517146f, 0.111087f, -0.006323f}, {-0.272633f, 5.313257f, 0.185530f}},
			{{8.254768f, -6.238934f, 0.049988f}, {0.000000f, -0.000000f, -0.000000f}, {0.653316f, -0.025267f, 0.498555f, 0.569195f}, {0.000000f, 0.000000f, 0.000000f}},
		}
	},
};

TEST_F(SihPhysicsTest, Quadcopter)
{
	run_vehicle(0, [](int step, float * u) { multirotor_inputs(step, u, 4); }, nullptr, 0, kExpected[0]);
}

TEST_F(SihPhysicsTest, QuadcopterInWind)
{
	run_vehicle(0, [](int step, float * u) { multirotor_inputs(step, u, 4); }, kQuadWind, sizeof(kQuadWind) / sizeof(kQuadWind[0]),
	kExpected[1]);
}

TEST_F(SihPhysicsTest, Hexacopter)
{
	run_vehicle(4, [](int step, float * u) { multirotor_inputs(step, u, 6, 0.01f); }, nullptr, 0, kExpected[2]);
}

TEST_F(SihPhysicsTest, FixedWing)
{
	run_vehicle(1, [](int step, float * u) { wing_inputs(step, u, 0, 1, 2, 3); }, kAirplane, sizeof(kAirplane) / sizeof(kAirplane[0]),
	kExpected[3]);
}

TEST_F(SihPhysicsTest, Tailsitter)
{
	run_vehicle(2, [](int step, float * u) {
		multirotor_inputs(step, u, 2);
		u[4] = 0.3f * wave(step, 1.1f);
		u[5] = 0.3f * wave(step, 1.7f, 0.4f);
	}, kTailsitter, sizeof(kTailsitter) / sizeof(kTailsitter[0]), kExpected[4]);
}

TEST_F(SihPhysicsTest, StandardVtol)
{
	run_vehicle(3, [](int step, float * u) {
		multirotor_inputs(step, u, 4);
		wing_inputs(step, u, 4, 5, 6, 7);
	}, kStandardVtol, sizeof(kStandardVtol) / sizeof(kStandardVtol[0]), kExpected[5]);
}

TEST_F(SihPhysicsTest, RoverAckermann)
{
	run_vehicle(5, [](int step, float * u) {
		u[0] = 0.4f * wave(step, 3.1f);
		u[1] = (step < 1750) ? 0.5f : 0.f;
	}, kRover, sizeof(kRover) / sizeof(kRover[0]), kExpected[6]);
}

TEST_F(SihPhysicsTest, RoverDifferential)
{
	run_vehicle(6, [](int step, float * u) {
		u[0] = (step < 1750) ? 0.5f + 0.2f * wave(step, 3.1f) : 0.f;
		u[1] = (step < 1750) ? 0.5f - 0.2f * wave(step, 3.1f) : 0.f;
	}, kRoverDifferential, sizeof(kRoverDifferential) / sizeof(kRoverDifferential[0]), kExpected[7]);
}

TEST_F(SihPhysicsTest, SensorStreamsStartFromNoiseSeed)
{
	param_reset_all();
	const int32_t seed = 587;
	ASSERT_EQ(param_set_no_notification(param_find("SIM_NOISE_SEED"), &seed), PX4_OK);

	simulation::SensorNoise airspeed{simulation::NoiseStream::SihAirspeed};
	simulation::SensorNoise barometer{simulation::NoiseStream::Barometer};
	simulation::GaussianNoise reference(seed, static_cast<uint32_t>(simulation::NoiseStream::SihAirspeed));
	bool differs = false;

	for (int i = 0; i < 100; i++) {
		const float sample = airspeed.sample();
		EXPECT_EQ(sample, reference.sample());
		differs = differs || (fabsf(barometer.sample() - sample) > 1e-6f);
	}

	EXPECT_TRUE(differs); // another sensor, another sequence
}

void SihPhysicsTest::check_wind_without_turbulence()
{
	param_reset_all();
	set_param("SIH_WIND_N", 3.f);
	set_param("SIH_WIND_D", 1.f);
	Sih::_terrain = new Terrain{};
	Sih sih;
	sih.updateParams();
	sih._vehicle = Sih::VehicleType::Quadcopter;
	sih.parameters_updated();

	for (int step = 0; step < 1000; step++) {
		sih.generate_force_and_torques(kDt);
		sih.equations_of_motion(kDt);
		EXPECT_EQ(sih._v_wind_N, matrix::Vector3f(3.f, 0.f, 1.f));
	}

	// the stream is still at its start
	simulation::SensorNoise untouched{simulation::NoiseStream::SihWindTurbulence};
	EXPECT_EQ(sih._wind_noise_stream.sample(), untouched.sample());

	// an updraft lifts the vehicle off the ground
	set_param("SIH_WIND_D", 40.f);
	sih.updateParams();
	sih.parameters_updated();

	for (int step = 0; step < 250; step++) {
		sih.generate_force_and_torques(kDt);
		sih.equations_of_motion(kDt);
	}

	EXPECT_LT(sih._lpos(2), -0.1f);
}

void SihPhysicsTest::check_wind_turbulence()
{
	param_reset_all();
	set_param("SIH_WIND_N", 3.f);
	set_param("SIH_WIND_D", 1.f);
	set_param("SIH_WIND_TURB", 2.f);
	set_param("SIH_WIND_TC", 2.f);
	Sih::_terrain = new Terrain{};
	Sih sih;
	sih.updateParams();
	sih._vehicle = Sih::VehicleType::Quadcopter;
	sih.parameters_updated();

	constexpr int steps = 200000;
	double north = 0.0;
	double down = 0.0;
	double square = 0.0;
	double lag = 0.0;
	double previous = 0.0;

	for (int step = 0; step < steps; step++) {
		sih.equations_of_motion(kDt); // no forces: the vehicle stays on the ground, only the wind moves
		const matrix::Vector3f wind = sih._v_apparent_N - sih._v_N;
		north += (double)wind(0);
		down += (double)wind(2);
		const double east = (double)wind(1);
		square += east * east;
		lag += east * previous;
		previous = east;
	}

	// 800 simulated seconds are 400 correlation times, so the mean is good to about 0.15 m/s and the
	// standard deviation to about 5%
	EXPECT_NEAR(north / steps, 3.0, 0.5);
	EXPECT_NEAR(down / steps, 1.0, 0.5);
	const double variance = square / steps;
	EXPECT_NEAR(sqrt(variance), 2.0, 0.3);
	EXPECT_NEAR(lag / steps / variance, exp(-(double)kDt / 2.0), 0.001);

	// a changed standard deviation rescales the turbulence instead of drawing it again
	const matrix::Vector3f turbulence = sih._v_wind_turbulence_N;
	set_param("SIH_WIND_TURB", 1.f);
	sih.updateParams();
	sih.parameters_updated();
	EXPECT_LT((sih._v_wind_turbulence_N - 0.5f * turbulence).norm(), 1e-5f);

	// and setting it to zero leaves the steady wind alone
	set_param("SIH_WIND_TURB", 0.f);
	sih.updateParams();
	sih.parameters_updated();
	sih.equations_of_motion(kDt);
	EXPECT_EQ(sih._v_wind_N, matrix::Vector3f(3.f, 0.f, 1.f));
}

TEST_F(SihPhysicsTest, WindTurbulenceOffDrawsNoSamples)
{
	check_wind_without_turbulence();
}

TEST_F(SihPhysicsTest, WindTurbulenceHasConfiguredSizeAndCorrelation)
{
	check_wind_turbulence();
}

#if defined(CONFIG_CONTROL_ALLOCATOR_THRUST_VECTORING)
// The fan climbs, sinks and is cut, while each of the four vanes swings on its own.
TEST_F(SihPhysicsTest, DuctedFan)
{
	run_vehicle(7, [](int step, float * u) {
		u[0] = (step < 750) ? 0.8f : (step < 1750) ? 0.6f : 0.f;

		for (int i = 1; i <= 4; i++) {
			u[i] = 0.03f * wave(step, 0.7f + 0.13f * i, 0.5f * i);
		}
	}, kDuctedFan, sizeof(kDuctedFan) / sizeof(kDuctedFan[0]), kExpected[8]);
}
#endif
