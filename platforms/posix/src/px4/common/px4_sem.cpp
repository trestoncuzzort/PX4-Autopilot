/****************************************************************************
 *
 *   Copyright (c) 2015 PX4 Development Team. All rights reserved.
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
 * @file px4_sem.cpp
 *
 * PX4 Middleware Wrapper Linux Implementation
 */

#include <px4_platform_common/defines.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/workqueue.h>
#include <px4_platform_common/time.h>
#include <stdint.h>
#include <stdio.h>
#include <pthread.h>
#include <errno.h>

#if (defined(__PX4_DARWIN) || defined(__PX4_CYGWIN) || defined(__PX4_POSIX)) && !defined(__PX4_QURT)

#include <px4_platform_common/posix.h>

int px4_sem_init(px4_sem_t *s, int pshared, unsigned value)
{
	// We do not used the process shared arg
	(void)pshared;
	__atomic_store_n(&s->value, (int)value, __ATOMIC_SEQ_CST);
	pthread_cond_init(&(s->wait), nullptr);
	pthread_mutex_init(&(s->lock), nullptr);

#if !defined(__PX4_DARWIN)
	// We want to use CLOCK_MONOTONIC if possible but we can't on macOS
	// because it's not available.
	pthread_condattr_t attr;
	pthread_condattr_init(&attr);
	pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
	pthread_cond_init(&(s->wait), &attr);
#endif

	return 0;
}

int px4_sem_setprotocol(px4_sem_t *s, int protocol)
{
	return 0;
}

// The counter is only ever changed with atomic operations, so that the two cases in which no
// thread has to sleep or be woken need neither the mutex nor the condition variable:
// - taking a semaphore whose count is positive (px4_sem_wait, px4_sem_trywait),
// - posting a semaphore that nobody waits for (count not negative).
// Everything else takes the mutex exactly as before. A waiter makes the count negative while it
// holds the mutex and keeps the mutex until it sleeps in pthread_cond_wait, and a post that sees
// a negative count takes the mutex before it signals, so no wake-up can be lost: the lock-free
// post only succeeds while the count is not negative, which means no waiter has registered.
static inline bool px4_sem_try_take(px4_sem_t *s)
{
	int value = __atomic_load_n(&s->value, __ATOMIC_RELAXED);

	while (value > 0) {
		if (__atomic_compare_exchange_n(&s->value, &value, value - 1, true, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) {
			return true;
		}
	}

	return false;
}

static inline bool px4_sem_try_give(px4_sem_t *s)
{
	int value = __atomic_load_n(&s->value, __ATOMIC_RELAXED);

	while (value >= 0) {
		if (__atomic_compare_exchange_n(&s->value, &value, value + 1, true, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) {
			return true;
		}
	}

	return false;
}

int px4_sem_wait(px4_sem_t *s)
{
	if (px4_sem_try_take(s)) {
		return 0;
	}

	int ret = pthread_mutex_lock(&(s->lock));

	if (ret) {
		return ret;
	}

	if (__atomic_sub_fetch(&s->value, 1, __ATOMIC_SEQ_CST) < 0) {
		ret = pthread_cond_wait(&(s->wait), &(s->lock));

	} else {
		ret = 0;
	}

	if (ret) {
		PX4_WARN("px4_sem_wait failure");
	}

	int mret = pthread_mutex_unlock(&(s->lock));

	return (ret) ? ret : mret;
}

int px4_sem_trywait(px4_sem_t *s)
{
	if (px4_sem_try_take(s)) {
		return 0;
	}

	errno = EAGAIN;
	return -1;
}

int px4_sem_timedwait(px4_sem_t *s, const struct timespec *abstime)
{
	if (px4_sem_try_take(s)) {
		errno = 0;
		return 0;
	}

	int ret = pthread_mutex_lock(&(s->lock));

	if (ret) {
		return ret;
	}

	errno = 0;

	if (__atomic_sub_fetch(&s->value, 1, __ATOMIC_SEQ_CST) < 0) {
		ret = px4_pthread_cond_timedwait(&(s->wait), &(s->lock), abstime);

	} else {
		ret = 0;
	}

	errno = ret;

	if (ret != 0 && ret != ETIMEDOUT) {
		(void)setvbuf(stdout, nullptr, _IONBF, 0);
		(void)setvbuf(stderr, nullptr, _IONBF, 0);
		const unsigned NAMELEN = 32;
		char thread_name[NAMELEN] = {};
		(void)pthread_getname_np(pthread_self(), thread_name, NAMELEN);
		PX4_WARN("%s: px4_sem_timedwait failure: ret: %d", thread_name, ret);
	}

	int mret = pthread_mutex_unlock(&(s->lock));

	if (ret || mret) {
		return -1;
	}

	return 0;
}

int px4_sem_post(px4_sem_t *s)
{
	if (px4_sem_try_give(s)) {
		return 0;
	}

	int ret = pthread_mutex_lock(&(s->lock));

	if (ret) {
		return ret;
	}

	if (__atomic_add_fetch(&s->value, 1, __ATOMIC_SEQ_CST) <= 0) {
		ret = pthread_cond_signal(&(s->wait));

	} else {
		ret = 0;
	}

	if (ret) {
		PX4_WARN("px4_sem_post failure");
	}

	int mret = pthread_mutex_unlock(&(s->lock));

	// return the cond signal failure if present,
	// else return the mutex status
	return (ret) ? ret : mret;
}

int px4_sem_getvalue(px4_sem_t *s, int *sval)
{
	int ret = pthread_mutex_lock(&(s->lock));

	if (ret) {
		PX4_WARN("px4_sem_getvalue failure");
	}

	if (ret) {
		return ret;
	}

	*sval = __atomic_load_n(&s->value, __ATOMIC_SEQ_CST);
	ret = pthread_mutex_unlock(&(s->lock));

	return ret;
}

int px4_sem_destroy(px4_sem_t *s)
{
	pthread_mutex_lock(&(s->lock));
	pthread_cond_destroy(&(s->wait));
	pthread_mutex_unlock(&(s->lock));
	pthread_mutex_destroy(&(s->lock));

	return 0;
}

#endif
