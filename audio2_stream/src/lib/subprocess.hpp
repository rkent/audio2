// Copyright (c) 2026 R. Kent James <kent@caspia.com>
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef LIB__SUBPROCESS_HPP_
#define LIB__SUBPROCESS_HPP_

// Internal to the audio2_stream library; not installed.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "audio2_stream/visibility_control.hpp"

/**
 * A child process connected to this one by pipes on its stdin and stdout. Its stderr is
 * inherited from this process.
 *
 * The program is run directly (no shell), so its arguments need no quoting and are never
 * interpreted as commands. It is looked up on the PATH.
 *
 * write() and close_stdin() may be called from one thread while another is blocked in read().
 * Other calls must not overlap. On POSIX, writing after the child has closed its stdin fails
 * instead of raising SIGPIPE.
 */
class AUDIO2_STREAM_PUBLIC Subprocess
{
public:
  Subprocess() = default;
  // Stops the child if it is still running (terminate(), then kill() if it does not exit)
  ~Subprocess();
  Subprocess(const Subprocess &) = delete;
  Subprocess & operator=(const Subprocess &) = delete;

  /**
   * Start the program. argv is the program name followed by its arguments and must not be
   * empty. Returns an error message if the program could not be started. A Subprocess can be
   * started only once.
   */
  std::optional<std::string> start(const std::vector<std::string> & argv);

  /** Write all of data to the child's stdin. Returns false if it could not be written. */
  bool write(const void * data, std::size_t size);
  /** Close the child's stdin, so it reads end of file */
  void close_stdin();

  /**
   * Read up to size bytes from the child's stdout, blocking until some are available.
   * Returns the number read, 0 at end of file (the child exited or closed its stdout), or -1
   * on error.
   */
  long read(void * buffer, std::size_t size);

  /** Ask the child to exit (SIGTERM; TerminateProcess on Windows) */
  void terminate();
  /** Force the child to exit (SIGKILL; TerminateProcess on Windows) */
  void kill();

  /**
   * Wait up to timeout for the child to exit. Returns its exit code (128 + signal number if it
   * was killed by a signal, on POSIX) once it has exited, or std::nullopt if it is still
   * running. Once the child has exited, returns the same code at once.
   */
  std::optional<int> wait_for(std::chrono::milliseconds timeout);
  /** Wait for the child to exit and return its exit code */
  int wait();

  bool started() const {return started_;}

private:
  bool started_ = false;
  std::optional<int> exit_code_;
#ifdef _WIN32
  void * process_ = nullptr;
  void * stdin_ = nullptr;
  void * stdout_ = nullptr;
#else
  int pid_ = -1;
  int stdin_ = -1;
  int stdout_ = -1;
#endif
};

/**
 * Run a program directly (no shell), write input to its stdin, and collect its stdout.
 *
 * Arguments are passed to the program as-is, so they need no shell quoting, and
 * untrusted data passed as input can never be interpreted as a command.
 * The program is looked up on the PATH. Its stderr is inherited from this process.
 * stdin is written from a separate thread, so a program that produces output before
 * reading all its input cannot deadlock.
 *
 * \param argv      Program name followed by its arguments. Must not be empty.
 * \param input     Data written to the program's stdin, which is then closed.
 * \param output    Receives everything the program writes to stdout (appended).
 * \param exit_code Set to the program's exit code; 128 + signal number if it was
 *                  killed by a signal (POSIX).
 * \return          std::nullopt if the program ran (check exit_code), or an error
 *                  message if it could not be started.
 */
std::optional<std::string> run_process(
  const std::vector<std::string> & argv,
  const std::string & input,
  std::vector<uint8_t> & output,
  int & exit_code);

#endif  // LIB__SUBPROCESS_HPP_
