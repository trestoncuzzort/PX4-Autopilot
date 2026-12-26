/****************************************************************************
 *
 *   Copyright (c) 2019 PX4 Development Team. All rights reserved.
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

#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>

#include <px4_platform_common/px4_work_queue/WorkQueue.hpp>

#include <drivers/drv_hrt.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/tasks.h>
#include <px4_platform_common/time.h>
#include <px4_platform_common/atomic.h>
#include <containers/BlockingList.hpp>
#include <containers/BlockingQueue.hpp>
#include <lib/drivers/device/Device.hpp>
#include <lib/mathlib/mathlib.h>

#include <limits.h>
#include <stdlib.h>
#include <string.h>

#if defined(__PX4_ZEPHYR)
// SCHED_FIFO threads are cooperative on Zephyr
#define PX4_WQ_SCHED_POLICY SCHED_RR
#else
#define PX4_WQ_SCHED_POLICY SCHED_FIFO
#endif

using namespace time_literals;

namespace px4
{

// list of current work queues
static BlockingList<WorkQueue *> *_wq_manager_wqs_list{nullptr};

// queue of WorkQueues to be created (as threads in the wq manager task)
static BlockingQueue<const wq_config_t *, 1> *_wq_manager_create_queue{nullptr};

static px4::atomic_bool _wq_manager_should_exit{true};
static px4::atomic_bool _wq_manager_running{false};
static px4_task_t _wq_manager_task_id{-1};

// Track the worker pthreads so they can be joined on shutdown. POSIX-only on
// purpose: SITL exits as a process, so workers must be reaped for a clean
// (ASan/TSan-clean) exit. On NuttX, shutdown is a reboot/poweroff that tears
// everything down, the protected build runs workers as tasks (not pthreads) so
// pthread_join wouldn't apply, and joining a wedged worker would block the
// reboot. So it's neither needed nor safe there.
#ifdef __PX4_POSIX
#include <pthread.h>
static constexpr int WQ_MAX_THREADS = 16;
static pthread_t _wq_threads[WQ_MAX_THREADS] {};
static int _wq_thread_count = 0;
#endif


static WorkQueue *
FindWorkQueueByName(const char *name)
{
	if (!_wq_manager_running.load()) {
		PX4_ERR("not running");
		return nullptr;
	}

	LockGuard lg{_wq_manager_wqs_list->mutex()};

	// search list
	for (WorkQueue *wq : *_wq_manager_wqs_list) {
		if (strcmp(wq->get_name(), name) == 0) {
			return wq;
		}
	}

	return nullptr;
}

#if defined(ENABLE_LOCKSTEP_SCHEDULER)
static constexpr uint16_t SINGLE_QUEUE_STACK_SIZE = 60000; // has to hold the deepest work item of every queue
static constexpr wq_config_t single_queue{"wq:single", SINGLE_QUEUE_STACK_SIZE, 0};

/**
 * With PX4_SIM_WQ_SINGLE=1, every work item runs on one thread, in the order it was scheduled.
 *
 * In lockstep the barrier already keeps simulated time from advancing until the queues are idle, so work rarely
 * overlaps anyway, and each hand-off between queue threads costs a wake-up. This removes those. It also changes
 * scheduling relative to flight hardware, where queues preempt each other by priority, and any work item that
 * blocks now holds up all the others. It is for batch simulation, and off by default.
 */
static const wq_config_t &SelectWorkQueue(const wq_config_t &requested_wq)
{
	static const char *const setting = getenv("PX4_SIM_WQ_SINGLE");
	static const bool use_single_queue = (setting != nullptr && strcmp(setting, "1") == 0) || WorkQueueInlineRequested();

	return use_single_queue ? single_queue : requested_wq;
}

// The queue that the time master runs. Like every queue it lives on its worker thread's stack and goes when
// that thread ends: when it is asked to stop, or when its last work item detaches. The time master holds
// _inline_mutex while it runs the queue, and a worker takes it to withdraw its queue before the queue goes,
// so the time master never runs a queue that is gone.
static pthread_mutex_t _inline_mutex = PTHREAD_MUTEX_INITIALIZER;
static WorkQueue *_inline_wq{nullptr};
static bool _inline_active{false};
static pthread_t _inline_time_master{};

bool WorkQueueInlineRequested()
{
	static const char *const setting = getenv("PX4_SIM_WQ_INLINE");
	static const bool requested = setting != nullptr && strcmp(setting, "1") == 0;
	return requested;
}

bool WorkQueueInlineStart()
{
	// Create the queue if no module has yet. Any configuration: SelectWorkQueue maps all of them to the single queue.
	if (WorkQueueFindOrCreate(wq_configurations::hp_default) == nullptr) {
		return false;
	}

	LockGuard lg{_inline_mutex};
	_inline_active = true;
	_inline_time_master = pthread_self();

	// Looked up again with the lock held. A worker that ends takes its queue off the list with this lock, so
	// a queue found here stays until the lock is released. If the queue has ended since it was created, the
	// next one hands itself over when its worker starts.
	WorkQueue *wq = FindWorkQueueByName(single_queue.name);

	if (wq != nullptr && _inline_wq == nullptr) {
		wq->HandOverToTimeMaster(_inline_time_master);
		_inline_wq = wq;
	}

	return true;
}

void WorkQueueInlineRun()
{
	LockGuard lg{_inline_mutex};

	if (_inline_wq != nullptr) {
		_inline_wq->RunPending();
	}
}

void WorkQueueInlineStop()
{
	LockGuard lg{_inline_mutex};
	_inline_active = false;

	if (_inline_wq != nullptr) {
		_inline_wq->HandBackToWorker();
		_inline_wq = nullptr;
	}
}

// Called by a worker when its queue is on the list, before it runs any work.
static void WorkQueueInlineCreated(WorkQueue &wq)
{
	LockGuard lg{_inline_mutex};

	// The queue before this one has ended, and the time master runs work: it runs this queue from the start.
	if (_inline_active && _inline_wq == nullptr && strcmp(wq.get_name(), single_queue.name) == 0) {
		wq.HandOverToTimeMaster(_inline_time_master);
		_inline_wq = &wq;
	}
}

// Called by a worker when its queue has ended. Takes the queue off the list.
static void WorkQueueInlineEnded(WorkQueue &wq)
{
	// Waits here while the time master runs the queue's work.
	LockGuard lg{_inline_mutex};

	if (_inline_wq == &wq) {
		_inline_wq = nullptr;
	}

	// With the lock held, so that WorkQueueInlineStart() cannot find a queue that is about to go.
	_wq_manager_wqs_list->remove(&wq);
}
#endif // ENABLE_LOCKSTEP_SCHEDULER

WorkQueue *
WorkQueueFindOrCreate(const wq_config_t &requested_wq)
{
#if defined(ENABLE_LOCKSTEP_SCHEDULER)
	const wq_config_t &new_wq = SelectWorkQueue(requested_wq);
#else
	const wq_config_t &new_wq = requested_wq;
#endif // ENABLE_LOCKSTEP_SCHEDULER

	if (!_wq_manager_running.load()) {
		PX4_ERR("not running");
		return nullptr;
	}

	// search list for existing work queue
	WorkQueue *wq = FindWorkQueueByName(new_wq.name);

	// create work queue if it doesn't already exist
	if (wq == nullptr) {
		// add WQ config to list
		//  main thread wakes up, creates the thread
		_wq_manager_create_queue->push(&new_wq);

		// we wait until new wq is created, then return
		uint64_t t = 0;

		while (wq == nullptr && t < 10_s) {
			// Wait up to 10 seconds, checking every 1 ms
			t += 1_ms;
#if defined(ENABLE_LOCKSTEP_SCHEDULER)
			system_usleep(1_ms); // lockstep time can stand still until this thread goes on
#else
			px4_usleep(1_ms);
#endif

			wq = FindWorkQueueByName(new_wq.name);
		}

		if (wq == nullptr) {
			PX4_ERR("failed to create %s", new_wq.name);
		}
	}

	return wq;
}

const wq_config_t &
device_bus_to_wq(uint32_t device_id_int)
{
	union device::Device::DeviceId device_id;
	device_id.devid = device_id_int;

	const device::Device::DeviceBusType bus_type = device_id.devid_s.bus_type;
	const uint8_t bus = device_id.devid_s.bus;

	if (bus_type == device::Device::DeviceBusType_I2C) {
		switch (bus) {
		case 0: return wq_configurations::I2C0;

		case 1: return wq_configurations::I2C1;

		case 2: return wq_configurations::I2C2;

		case 3: return wq_configurations::I2C3;

		case 4: return wq_configurations::I2C4;

		case 5: return wq_configurations::I2C5;

		case 6: return wq_configurations::I2C6;
		}

	} else if (bus_type == device::Device::DeviceBusType_SPI) {
		switch (bus) {
		case 0: return wq_configurations::SPI0;

		case 1: return wq_configurations::SPI1;

		case 2: return wq_configurations::SPI2;

		case 3: return wq_configurations::SPI3;

		case 4: return wq_configurations::SPI4;

		case 5: return wq_configurations::SPI5;

		case 6: return wq_configurations::SPI6;

		case 7: return wq_configurations::SPI7;

		case 8: return wq_configurations::SPI8;
		}
	}

	// otherwise use high priority
	return wq_configurations::hp_default;
};

const wq_config_t &
serial_port_to_wq(const char *serial)
{
	if (serial == nullptr) {
		return wq_configurations::ttyUnknown;
	}

#if defined(__PX4_QURT)

	// Use the same queue names for QuRT's numeric UART ports.
	char qurt_port[] = "ttySx";

	if (serial[0] >= '0' && serial[0] <= '9' && serial[1] == '\0') {
		qurt_port[4] = serial[0];
		serial = qurt_port;
	}

#endif

	if (strstr(serial, "ttyS0")) {
		return wq_configurations::ttyS0;

	} else if (strstr(serial, "ttyS1")) {
		return wq_configurations::ttyS1;

	} else if (strstr(serial, "ttyS2")) {
		return wq_configurations::ttyS2;

	} else if (strstr(serial, "ttyS3")) {
		return wq_configurations::ttyS3;

	} else if (strstr(serial, "ttyS4")) {
		return wq_configurations::ttyS4;

	} else if (strstr(serial, "ttyS5")) {
		return wq_configurations::ttyS5;

	} else if (strstr(serial, "ttyS6")) {
		return wq_configurations::ttyS6;

	} else if (strstr(serial, "ttyS7")) {
		return wq_configurations::ttyS7;

	} else if (strstr(serial, "ttyS8")) {
		return wq_configurations::ttyS8;

	} else if (strstr(serial, "ttyS9")) {
		return wq_configurations::ttyS9;

	} else if (strstr(serial, "ttyACM0")) {
		return wq_configurations::ttyACM0;
	}

	PX4_DEBUG("unknown serial port: %s", serial);

	return wq_configurations::ttyUnknown;
}

const wq_config_t &ins_instance_to_wq(uint8_t instance)
{
	switch (instance) {
	case 0: return wq_configurations::INS0;

	case 1: return wq_configurations::INS1;

	case 2: return wq_configurations::INS2;

	case 3: return wq_configurations::INS3;
	}

	PX4_WARN("no INS%d wq configuration, using INS0", instance);

	return wq_configurations::INS0;
}

static void *
WorkQueueRunner(void *context)
{
	wq_config_t *config = static_cast<wq_config_t *>(context);
	WorkQueue wq(*config);

	// add to work queue list
	_wq_manager_wqs_list->add(&wq);

#if defined(ENABLE_LOCKSTEP_SCHEDULER)
	WorkQueueInlineCreated(wq);
#endif // ENABLE_LOCKSTEP_SCHEDULER

	wq.Run();

	// remove from work queue list
#if defined(ENABLE_LOCKSTEP_SCHEDULER)
	WorkQueueInlineEnded(wq);
#else
	_wq_manager_wqs_list->remove(&wq);
#endif // ENABLE_LOCKSTEP_SCHEDULER

	return nullptr;
}

#if (defined(__PX4_NUTTX) && !defined(CONFIG_BUILD_FLAT)) || defined(__PX4_ZEPHYR)
// Wrapper for px4_task_spawn_cmd interface
inline static int
WorkQueueRunner(int argc, char *argv[])
{
	wq_config_t *context = (wq_config_t *)strtoul(argv[argc - 1], nullptr, 16);
	WorkQueueRunner(context);
	return 0;
}
#endif

static int
WorkQueueManagerRun(int, char **)
{
	_wq_manager_wqs_list = new BlockingList<WorkQueue *>();
	_wq_manager_create_queue = new BlockingQueue<const wq_config_t *, 1>();
	_wq_manager_running.store(true);

	while (!_wq_manager_should_exit.load()) {
		// create new work queues as needed
		const wq_config_t *wq = _wq_manager_create_queue->pop();

		if (wq != nullptr) {
			// create new work queue

			// stack size
#if defined(__PX4_NUTTX) || defined(__PX4_QURT) || defined(__PX4_ZEPHYR)
			const size_t stacksize = math::max((int)PTHREAD_STACK_MIN, PX4_STACK_ADJUSTED(wq->stacksize));
#elif defined(__PX4_POSIX)
			// On posix system , the desired stacksize round to the nearest multiplier of the system pagesize
			// It is a requirement of the  pthread_attr_setstacksize* function
			const unsigned int page_size = sysconf(_SC_PAGESIZE);
			const size_t stacksize_adj = math::max((int)PTHREAD_STACK_MIN, PX4_STACK_ADJUSTED(wq->stacksize));
			const size_t stacksize = (stacksize_adj + page_size - (stacksize_adj % page_size));
#endif

			// priority
#if defined(__PX4_ZEPHYR)
			// a PX4 priority, which the platform maps to Zephyr's
			int sched_priority = SCHED_PRIORITY_MAX + wq->relative_priority;
#else
			int sched_priority = sched_get_priority_max(PX4_WQ_SCHED_POLICY) + wq->relative_priority;
#endif

			// use pthreads for NuttX flat and posix builds. For NuttX protected build and Zephyr, use tasks or kernel threads
#if (!defined(__PX4_NUTTX) || defined(CONFIG_BUILD_FLAT)) && !defined(__PX4_ZEPHYR)
			pthread_attr_t attr;
			int ret_attr_init = pthread_attr_init(&attr);

			int ret_setstacksize = pthread_attr_setstacksize(&attr, stacksize);

			if (ret_setstacksize != 0) {
				PX4_ERR("setting stack size for %s failed (%i)", wq->name, ret_setstacksize);
			}

			if (ret_attr_init != 0) {
				PX4_ERR("attr init for %s failed (%i)", wq->name, ret_attr_init);
			}

			sched_param param;
			int ret_getschedparam = pthread_attr_getschedparam(&attr, &param);

			if (ret_getschedparam != 0) {
				PX4_ERR("getting sched param for %s failed (%i)", wq->name, ret_getschedparam);
			}

			// schedule policy FIFO
			int ret_setschedpolicy = pthread_attr_setschedpolicy(&attr, SCHED_FIFO);

			if (ret_setschedpolicy != 0) {
				PX4_ERR("failed to set sched policy SCHED_FIFO (%i)", ret_setschedpolicy);
			}

			// priority
			param.sched_priority = sched_priority;
			int ret_setschedparam = pthread_attr_setschedparam(&attr, &param);

			if (ret_setschedparam != 0) {
				PX4_ERR("setting sched params for %s failed (%i)", wq->name, ret_setschedparam);
			}

			// create thread
			pthread_t thread;
			int ret_create = pthread_create(&thread, &attr, WorkQueueRunner, (void *)wq);

			if (ret_create == 0) {
				PX4_DEBUG("starting: %s, priority: %d, stack: %zu bytes", wq->name, param.sched_priority, stacksize);

#ifdef __PX4_POSIX

				if (_wq_thread_count < WQ_MAX_THREADS) {
					_wq_threads[_wq_thread_count++] = thread;
				}

#endif

			} else {
				PX4_ERR("failed to create thread for %s (%i): %s", wq->name, ret_create, strerror(ret_create));
			}

			// destroy thread attributes
			int ret_destroy = pthread_attr_destroy(&attr);

			if (ret_destroy != 0) {
				PX4_ERR("failed to destroy thread attributes for %s (%i)", wq->name, ret_create);
			}

#else
			// create thread

			// pack wq struct pointer into string, this is compatible with px4_task_spawn_cmd
			char arg1[sizeof(void *) * 3];
			sprintf(arg1, "%lx", (long unsigned)wq);
			const char *arg[2] = {arg1, nullptr};

			int pid = px4_task_spawn_cmd(wq->name,
						     PX4_WQ_SCHED_POLICY,
						     sched_priority,
						     stacksize,
						     WorkQueueRunner,
						     (char *const *)arg);

			if (pid > 0) {
				PX4_DEBUG("starting: %s, priority: %d, stack: %zu bytes", wq->name, sched_priority, stacksize);

			} else {
				PX4_ERR("failed to create thread for %s (%i): %s", wq->name, pid, strerror(pid));
			}

#endif
		}
	}

	_wq_manager_running.store(false);

	return 0;
}

int
WorkQueueManagerStart()
{
	if (_wq_manager_should_exit.load() && !_wq_manager_running.load()) {

		_wq_manager_should_exit.store(false);

		_wq_manager_task_id = px4_task_spawn_cmd("wq:manager",
				      SCHED_DEFAULT,
				      SCHED_PRIORITY_MAX,
				      PX4_STACK_ADJUSTED(1280),
				      (px4_main_t)&WorkQueueManagerRun,
				      nullptr);

		if (_wq_manager_task_id < 0) {
			_wq_manager_should_exit.store(true);
			PX4_ERR("task start failed (%i)", _wq_manager_task_id);
			return -errno;
		}

		// Wait until initialized
		int max_tries = 1000;

		while (!_wq_manager_running.load() && --max_tries > 0) {
			px4_usleep(1000);
		}

		if (max_tries <= 0) {
			PX4_ERR("failed to wait for task to start");
			return PX4_ERROR;
		}

	} else {
		PX4_WARN("already running");
		return PX4_ERROR;
	}

	return PX4_OK;
}

int
WorkQueueManagerStop()
{
	if (!_wq_manager_should_exit.load()) {

		// first ask all WQs to stop
		if (_wq_manager_wqs_list != nullptr) {
			{
				LockGuard lg{_wq_manager_wqs_list->mutex()};

				// ask all work queues (threads) to stop
				for (WorkQueue *wq : *_wq_manager_wqs_list) {
					wq->request_stop();
				}
			}

			// wait until they're all stopped (empty list)
			while (_wq_manager_wqs_list->size() > 0) {
				px4_usleep(1000);
			}

			delete _wq_manager_wqs_list;
			_wq_manager_wqs_list = nullptr;
		}

		// signal wq:manager thread to exit
		_wq_manager_should_exit.store(true);

		if (_wq_manager_create_queue != nullptr) {
			// push nullptr to wake the wq manager task
			_wq_manager_create_queue->push(nullptr);

			// wait for wq:manager thread to finish
			px4_task_join(_wq_manager_task_id);
			_wq_manager_task_id = -1;

			delete _wq_manager_create_queue;
			_wq_manager_create_queue = nullptr;
		}

#ifdef __PX4_POSIX

		// join all work queue threads (safe now that wq:manager has exited)
		for (int i = 0; i < _wq_thread_count; i++) {
			pthread_join(_wq_threads[i], nullptr);
		}

		_wq_thread_count = 0;
#endif

	} else {
		PX4_WARN("not running");
		return PX4_ERROR;
	}

	return PX4_OK;
}

int
WorkQueueManagerStatus()
{
	if (!_wq_manager_should_exit.load() && _wq_manager_running.load()) {

		const size_t num_wqs = _wq_manager_wqs_list->size();
		PX4_INFO_RAW("\nWork Queue: %-2zu threads                          RATE        INTERVAL\n", num_wqs);

		LockGuard lg{_wq_manager_wqs_list->mutex()};
		size_t i = 0;

		for (WorkQueue *wq : *_wq_manager_wqs_list) {
			i++;

			const bool last_wq = (i >= num_wqs);

			if (!last_wq) {
				PX4_INFO_RAW("|__ %zu) ", i);

			} else {
				PX4_INFO_RAW("\\__ %zu) ", i);
			}

			wq->print_status(last_wq);
		}

	} else {
		PX4_INFO("not running");
	}

	return PX4_OK;
}

} // namespace px4
