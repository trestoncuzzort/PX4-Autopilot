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
 * The writer thread writes what the logger appended while a write to the file was in progress, also when
 * the log is stopped during that write.
 *
 * The full log is a FIFO that only the test reads. A write of more than the FIFO can hold stays in write()
 * until the test reads, so the test can append data and stop the log while that write is in progress.
 * No case waits for a time to pass, the time limit only ends a case that fails.
 */

#include <gtest/gtest.h>

#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <vector>

#include "log_writer_file.h"

using namespace px4::logger;

class LogWriterFileFlushTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		// GIVEN: a full log that is a FIFO
		char directory[] = "/tmp/px4_log_writer_file_flush_test_XXXXXX";
		ASSERT_NE(mkdtemp(directory), nullptr);
		_directory = directory;
		ASSERT_EQ(mkfifo(fullLog().c_str(), 0600), 0);
		_fifo = open(fullLog().c_str(), O_RDONLY | O_NONBLOCK);
		ASSERT_GE(_fifo, 0);
		_capacity = fcntl(_fifo, F_GETPIPE_SZ);
		ASSERT_GT(_capacity, 0);

		// The buffer of the writer has room for all the data of a case, 2.5 times what the FIFO holds
		_writer = std::make_unique<LogWriterFile>(3 * _capacity);
		ASSERT_TRUE(_writer->start_log(LogType::Full, fullLog().c_str()));
	}

	void TearDown() override
	{
		if (_thread_started) {
			// thread_stop() waits for the writer thread. Read what a write still waits for, and call notify()
			// again: the idle wait of the thread has no predicate, so it can miss the one of thread_stop().
			std::future<void> stopped = std::async(std::launch::async, [this]() { _writer->thread_stop(); });

			while (stopped.wait_for(std::chrono::milliseconds(kPollIntervalMs)) != std::future_status::ready) {
				_writer->notify();
				readAvailable();
			}
		}

		_writer.reset();

		if (_fifo >= 0) {
			close(_fifo);
		}

		if (!_directory.empty()) {
			unlink(fullLog().c_str());
			unlink(missionLog().c_str());
			rmdir(_directory.c_str());
		}
	}

	std::string fullLog() const { return _directory + "/full"; }
	std::string missionLog() const { return _directory + "/mission"; }

	bool append(uint8_t *bytes, size_t size)
	{
		_writer->lock();
		const int ret = _writer->write_message(LogType::Full, bytes, size);
		_writer->unlock();
		return ret == 0;
	}

	// Wait until the writer thread is in a write to the FIFO. Its idle wait can miss a notify(), so call it
	// until the data shows, like the logger that calls it on every pass.
	bool waitForWrite()
	{
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(kTimeLimitS);
		pollfd fifo{_fifo, POLLIN, 0};

		do {
			_writer->notify();
		} while (poll(&fifo, 1, kPollIntervalMs) <= 0 && std::chrono::steady_clock::now() < deadline);

		return fifo.revents & POLLIN;
	}

	// Returns true at the end of the file, which is when the writer thread has closed it
	bool readAvailable()
	{
		uint8_t bytes[4096]; // any size will do, the loop reads until the FIFO is empty
		ssize_t count;

		while ((count = read(_fifo, bytes, sizeof(bytes))) > 0) {
			_received.insert(_received.end(), bytes, bytes + count);
		}

		return count == 0;
	}

	bool readToEndOfFile()
	{
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(kTimeLimitS);

		while (!readAvailable()) {
			if (std::chrono::steady_clock::now() > deadline) {
				return false;
			}

			pollfd fifo{_fifo, POLLIN, 0};
			poll(&fifo, 1, kPollIntervalMs);
		}

		return true;
	}

	void stopFullLogDuringWrite()
	{
		std::vector<uint8_t> data(2 * _capacity + _capacity / 2);

		for (size_t i = 0; i < data.size(); ++i) {
			data[i] = i % 251; // a prime, so that data at a wrong place in the file does not match
		}

		// The writer thread starts here, when all logs of the case are open: a start_log() while the thread
		// runs for the other log has a race of its own, which this test is not about.
		ASSERT_EQ(_writer->thread_start(), 0);
		_thread_started = true;

		// WHEN: the full log is stopped while a write to its file is in progress, with data appended during
		// that write. The write is larger than the FIFO, so it does not return before the test reads.
		const size_t write_size = 2 * _capacity;
		ASSERT_TRUE(append(data.data(), write_size));
		ASSERT_TRUE(waitForWrite());
		ASSERT_TRUE(append(data.data() + write_size, data.size() - write_size));
		_writer->stop_log(LogType::Full);

		// THEN: all the data gets into the file and the file is closed, without another call of notify()
		const bool end_of_file = readToEndOfFile();
		const size_t matching = std::mismatch(_received.begin(), _received.end(), data.begin(), data.end()).first
					- _received.begin();
		EXPECT_TRUE(end_of_file && _received == data)
				<< "received " << _received.size() << " of " << data.size() << " bytes, the first " << matching
				<< " as expected, end of file " << (end_of_file ? "seen" : "not seen");
	}

	// [s] A case that fails gives up after this time. No case that passes waits for it.
	static constexpr int kTimeLimitS = 10;

	// [ms] The loops that wait for the writer thread look again after this time
	static constexpr int kPollIntervalMs = 1;

	std::unique_ptr<LogWriterFile> _writer;
	bool _thread_started{false};
	std::string _directory;
	int _fifo{-1}; ///< read end of the full log
	int _capacity{0}; ///< number of bytes the FIFO can hold
	std::vector<uint8_t> _received;
};

TEST_F(LogWriterFileFlushTest, StopFlushesDataAppendedDuringWrite)
{
	// GIVEN: only the full log runs
	stopFullLogDuringWrite();
}

TEST_F(LogWriterFileFlushTest, StopFlushesWhileMissionLogRuns)
{
	// GIVEN: the mission log runs as well, so the writer thread waits for a notify() when it has nothing to do
	ASSERT_TRUE(_writer->start_log(LogType::Mission, missionLog().c_str()));
	stopFullLogDuringWrite();
}
