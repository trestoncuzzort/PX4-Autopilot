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
 * @file WorkQueueInlineTest.cpp
 *
 * PX4_SIM_WQ_INLINE=1: the time master of a lockstep simulation runs the work items on its own thread.
 * In these tests the test thread is the time master.
 */

#include <gtest/gtest.h>

#include <atomic>
#include <thread>

#include <pthread.h>
#include <stdlib.h>

#include <drivers/drv_hrt.h>
#include <hrt_work.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>
#include <px4_platform_common/time.h>

namespace
{

constexpr int WAIT_FOR_NOTHING_US = 50000; // host time in which a worker thread would have run queued work
constexpr int WAIT_FOR_WORKER_END_US = 200000; // host time in which the worker of a stopped queue ends
constexpr int WAIT_MAX_MS = 2000; // host time after which a wait for another thread has failed

// The setting is read once, when the first work queue is looked up, and param_init() does that before the tests.
const int inline_requested = setenv("PX4_SIM_WQ_INLINE", "1", 1);

class RecordingWorkItem : public px4::WorkItem
{
public:
	RecordingWorkItem() : WorkItem("recording", px4::wq_configurations::lp_default) {}

	std::atomic<int> runs{0};
	std::atomic<bool> ran_on_time_master{false};
	pthread_t time_master{pthread_self()};

private:
	void Run() override
	{
		ran_on_time_master = pthread_equal(pthread_self(), time_master);
		runs++;
	}
};

void advance_time()
{
	static std::atomic<int> seconds{1};
	const timespec now{seconds++, 0};
	px4_clock_settime(CLOCK_MONOTONIC, &now);
}

// Simulated time that goes on while this lives. Starting and stopping the work queue manager sleep in it.
class RunningClock
{
public:
	RunningClock() : _thread([this]()
	{
		while (!_stop) {
			advance_time();
			system_usleep(1000);
		}
	}) {}

	~RunningClock()
	{
		_stop = true;
		_thread.join();
	}

private:
	std::atomic<bool> _stop{false};
	std::thread _thread;
};

void count_call(void *calls)
{
	(*static_cast<std::atomic<int> *>(calls))++;
}

class WorkQueueInlineTest : public ::testing::Test
{
protected:
	static void SetUpTestSuite()
	{
		// the timers and their thread, which the test program does not start
		hrt_init();
		hrt_work_queue_init();
	}

	void SetUp() override
	{
		ASSERT_EQ(inline_requested, 0);
		ASSERT_TRUE(px4::WorkQueueInlineRequested());

		RunningClock clock;
		px4::WorkQueueManagerStart();
	}

	void TearDown() override
	{
		px4::WorkQueueInlineStop();

		RunningClock clock;
		px4::WorkQueueManagerStop();
	}
};

TEST_F(WorkQueueInlineTest, WorkRunsOnTheTimeMaster)
{
	RecordingWorkItem item;

	// GIVEN: the time master has taken the work over
	ASSERT_TRUE(px4::WorkQueueInlineStart());

	// WHEN: work is queued
	item.ScheduleNow();
	system_usleep(WAIT_FOR_NOTHING_US);

	// THEN: it waits for the time master, and runs on its thread
	EXPECT_EQ(item.runs, 0);

	px4::WorkQueueInlineRun();

	EXPECT_EQ(item.runs, 1);
	EXPECT_TRUE(item.ran_on_time_master);
}

TEST_F(WorkQueueInlineTest, QueueThatEndsIsReplaced)
{
	ASSERT_TRUE(px4::WorkQueueInlineStart());

	// GIVEN: a queue that ends, because its last work item detaches
	{
		RecordingWorkItem item;
		item.ScheduleNow();
		px4::WorkQueueInlineRun();
		EXPECT_EQ(item.runs, 1);
	}

	// WHEN: the time master goes on, and a work item starts the queue again
	px4::WorkQueueInlineRun();
	system_usleep(WAIT_FOR_WORKER_END_US);
	px4::WorkQueueInlineRun();

	RecordingWorkItem item;
	item.ScheduleNow();
	system_usleep(WAIT_FOR_NOTHING_US);

	// THEN: the time master runs the new queue as well
	EXPECT_EQ(item.runs, 0);

	px4::WorkQueueInlineRun();

	EXPECT_EQ(item.runs, 1);
	EXPECT_TRUE(item.ran_on_time_master);
}

TEST_F(WorkQueueInlineTest, WorkGoesBackToTheWorker)
{
	RecordingWorkItem item;

	// GIVEN: work that was queued while the time master ran it
	ASSERT_TRUE(px4::WorkQueueInlineStart());
	item.ScheduleNow();

	// WHEN: the time master stops
	px4::WorkQueueInlineStop();

	// THEN: the worker thread runs it, and what is queued from then on
	for (int ms = 0; ms < WAIT_MAX_MS && item.runs < 1; ++ms) {
		system_usleep(1000);
	}

	EXPECT_EQ(item.runs, 1);
	EXPECT_FALSE(item.ran_on_time_master);

	item.ScheduleNow();

	for (int ms = 0; ms < WAIT_MAX_MS && item.runs < 2; ++ms) {
		system_usleep(1000);
	}

	EXPECT_EQ(item.runs, 2);
	EXPECT_FALSE(item.ran_on_time_master);
}

TEST_F(WorkQueueInlineTest, TimersGoBackToTheirThread)
{
	std::atomic<int> calls{0};
	hrt_call call{};
	constexpr hrt_abstime delay_us = 1000;

	// GIVEN: a time master that runs the timers
	px4_lockstep_run_timers();
	hrt_call_after(&call, delay_us, count_call, &calls);
	advance_time();
	system_usleep(WAIT_FOR_NOTHING_US);

	EXPECT_EQ(calls, 0);

	px4_lockstep_run_timers();

	EXPECT_EQ(calls, 1);

	// WHEN: it gives them back
	px4_lockstep_release_timers();
	hrt_call_after(&call, delay_us, count_call, &calls);

	// THEN: their own thread runs them when the time has come
	RunningClock clock;

	for (int ms = 0; ms < WAIT_MAX_MS && calls < 2; ++ms) {
		system_usleep(1000);
	}

	EXPECT_EQ(calls, 2);
}

} // namespace
