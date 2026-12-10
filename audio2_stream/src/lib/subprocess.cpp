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

#include "subprocess.hpp"

#include <algorithm>
#include <thread>

#ifdef _WIN32

#include <windows.h>
#include <format>

namespace
{

std::string last_error(const std::string & what)
{
  return std::format("{} failed (Windows error {})", what, GetLastError());
}

// Quote one argument so the program's C runtime parses it back unchanged
// (CommandLineToArgvW rules: backslashes are literal except before a quote).
std::string quote_arg(const std::string & arg)
{
  if (!arg.empty() && arg.find_first_of(" \t\n\v\"") == std::string::npos) {
    return arg;
  }
  std::string quoted = "\"";
  for (auto it = arg.begin(); ; ++it) {
    std::size_t backslashes = 0;
    while (it != arg.end() && *it == '\\') {
      ++it;
      ++backslashes;
    }
    if (it == arg.end()) {
      // Double them so they do not escape the closing quote
      quoted.append(backslashes * 2, '\\');
      break;
    }
    if (*it == '"') {
      quoted.append(backslashes * 2 + 1, '\\');
    } else {
      quoted.append(backslashes, '\\');
    }
    quoted.push_back(*it);
  }
  quoted.push_back('"');
  return quoted;
}

// HANDLE is void *, so this serves both the local handles and the members
void close_handle(void * & handle)
{
  if (handle) {
    CloseHandle(static_cast<HANDLE>(handle));
    handle = nullptr;
  }
}

}  // namespace

std::optional<std::string> Subprocess::start(const std::vector<std::string> & argv)
{
  if (argv.empty()) {
    return std::string("Subprocess: no program given");
  }
  if (started_) {
    return std::string("Subprocess: already started");
  }

  // Pipes for the child's stdin and stdout. Only the child's ends are inheritable.
  SECURITY_ATTRIBUTES sa{sizeof(sa), nullptr, TRUE};
  HANDLE in_read = nullptr, in_write = nullptr, out_read = nullptr, out_write = nullptr;
  if (!CreatePipe(&in_read, &in_write, &sa, 0)) {
    return last_error("CreatePipe");
  }
  if (!CreatePipe(&out_read, &out_write, &sa, 0)) {
    auto error = last_error("CreatePipe");
    close_handle(in_read);
    close_handle(in_write);
    return error;
  }
  SetHandleInformation(in_write, HANDLE_FLAG_INHERIT, 0);
  SetHandleInformation(out_read, HANDLE_FLAG_INHERIT, 0);

  // The child shares our stderr, through an inheritable duplicate
  HANDLE err_dup = nullptr;
  HANDLE err = GetStdHandle(STD_ERROR_HANDLE);
  if (err && err != INVALID_HANDLE_VALUE) {
    if (!DuplicateHandle(GetCurrentProcess(), err, GetCurrentProcess(), &err_dup, 0, TRUE,
        DUPLICATE_SAME_ACCESS))
    {
      err_dup = nullptr;
    }
  }

  // Let the child inherit only these handles, not ones another thread is creating
  HANDLE inherit[3] = {in_read, out_write, err_dup};
  DWORD inherit_count = err_dup ? 3 : 2;
  SIZE_T attr_size = 0;
  InitializeProcThreadAttributeList(nullptr, 1, 0, &attr_size);
  std::vector<char> attr_buffer(attr_size);
  auto attrs = reinterpret_cast<LPPROC_THREAD_ATTRIBUTE_LIST>(attr_buffer.data());
  bool attrs_ok = InitializeProcThreadAttributeList(attrs, 1, 0, &attr_size) &&
    UpdateProcThreadAttribute(attrs, 0, PROC_THREAD_ATTRIBUTE_HANDLE_LIST, inherit,
      inherit_count * sizeof(HANDLE), nullptr, nullptr);

  std::optional<std::string> error;
  PROCESS_INFORMATION pi{};
  if (!attrs_ok) {
    error = last_error("InitializeProcThreadAttributeList");
  } else {
    STARTUPINFOEXA si{};
    si.StartupInfo.cb = sizeof(si);
    si.StartupInfo.dwFlags = STARTF_USESTDHANDLES;
    si.StartupInfo.hStdInput = in_read;
    si.StartupInfo.hStdOutput = out_write;
    si.StartupInfo.hStdError = err_dup;
    si.lpAttributeList = attrs;

    std::string command_line;
    for (const auto & arg : argv) {
      if (!command_line.empty()) {
        command_line.push_back(' ');
      }
      command_line += quote_arg(arg);
    }
    if (!CreateProcessA(nullptr, command_line.data(), nullptr, nullptr, TRUE,
        EXTENDED_STARTUPINFO_PRESENT, nullptr, nullptr, &si.StartupInfo, &pi))
    {
      error = last_error("Starting '" + argv[0] + "'");
    }
    DeleteProcThreadAttributeList(attrs);
  }

  // The child has its own copies now; close ours so EOF is seen when it exits
  close_handle(in_read);
  close_handle(out_write);
  close_handle(err_dup);
  if (error) {
    close_handle(in_write);
    close_handle(out_read);
    return error;
  }
  CloseHandle(pi.hThread);
  process_ = pi.hProcess;
  stdin_ = in_write;
  stdout_ = out_read;
  started_ = true;
  return std::nullopt;
}

bool Subprocess::write(const void * data, std::size_t size)
{
  if (!stdin_) {
    return false;
  }
  const auto * bytes = static_cast<const char *>(data);
  std::size_t offset = 0;
  while (offset < size) {
    DWORD chunk = static_cast<DWORD>(std::min<std::size_t>(size - offset, 1 << 16));
    DWORD written = 0;
    if (!WriteFile(static_cast<HANDLE>(stdin_), bytes + offset, chunk, &written, nullptr)) {
      return false;  // The child exited or closed its stdin
    }
    offset += written;
  }
  return true;
}

void Subprocess::close_stdin()
{
  close_handle(stdin_);
}

long Subprocess::read(void * buffer, std::size_t size)
{
  if (!stdout_) {
    return -1;
  }
  DWORD bytes_read = 0;
  DWORD chunk = static_cast<DWORD>(std::min<std::size_t>(size, 1 << 20));
  if (!ReadFile(static_cast<HANDLE>(stdout_), buffer, chunk, &bytes_read, nullptr)) {
    // The write end is closed once the child (and anything that inherited it) exits
    return GetLastError() == ERROR_BROKEN_PIPE ? 0 : -1;
  }
  return static_cast<long>(bytes_read);
}

void Subprocess::terminate()
{
  if (process_ && !exit_code_) {
    TerminateProcess(static_cast<HANDLE>(process_), 1);
  }
}

void Subprocess::kill()
{
  terminate();
}

std::optional<int> Subprocess::wait_for(std::chrono::milliseconds timeout)
{
  if (exit_code_ || !process_) {
    return exit_code_;
  }
  auto ms = static_cast<DWORD>(std::max<int64_t>(0, timeout.count()));
  if (WaitForSingleObject(static_cast<HANDLE>(process_), ms) != WAIT_OBJECT_0) {
    return std::nullopt;
  }
  DWORD code = 0;
  GetExitCodeProcess(static_cast<HANDLE>(process_), &code);
  exit_code_ = static_cast<int>(code);
  return exit_code_;
}

int Subprocess::wait()
{
  if (!process_) {
    return -1;
  }
  return *wait_for(std::chrono::milliseconds(INFINITE));
}

Subprocess::~Subprocess()
{
  if (started_ && !exit_code_) {
    close_stdin();
    terminate();
    wait();
  }
  close_handle(stdin_);
  close_handle(stdout_);
  close_handle(process_);
}

#else  // POSIX

#include <fcntl.h>
#include <pthread.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <csignal>
#include <cstring>
#include <ctime>

extern char ** environ;

namespace
{

std::string errno_message(const std::string & what, int err)
{
  return what + " failed: " + std::strerror(err);
}

void close_fd(int & fd)
{
  if (fd >= 0) {
    ::close(fd);
    fd = -1;
  }
}

// A pipe whose ends are not inherited by child processes unless dup2'd to a standard fd
int cloexec_pipe(int fds[2])
{
  if (::pipe(fds) != 0) {
    return errno;
  }
  for (int i = 0; i < 2; ++i) {
    if (::fcntl(fds[i], F_SETFD, FD_CLOEXEC) != 0) {
      int err = errno;
      ::close(fds[0]);
      ::close(fds[1]);
      return err;
    }
  }
  return 0;
}

int exit_code_from_status(int status)
{
  if (WIFEXITED(status)) {
    return WEXITSTATUS(status);
  } else if (WIFSIGNALED(status)) {
    return 128 + WTERMSIG(status);
  }
  return -1;
}

}  // namespace

std::optional<std::string> Subprocess::start(const std::vector<std::string> & argv)
{
  if (argv.empty()) {
    return std::string("Subprocess: no program given");
  }
  if (started_) {
    return std::string("Subprocess: already started");
  }

  int in_pipe[2] = {-1, -1};
  int out_pipe[2] = {-1, -1};
  if (int err = cloexec_pipe(in_pipe)) {
    return errno_message("pipe", err);
  }
  if (int err = cloexec_pipe(out_pipe)) {
    close_fd(in_pipe[0]);
    close_fd(in_pipe[1]);
    return errno_message("pipe", err);
  }

  posix_spawn_file_actions_t actions;
  posix_spawn_file_actions_init(&actions);
  posix_spawn_file_actions_adddup2(&actions, in_pipe[0], STDIN_FILENO);
  posix_spawn_file_actions_adddup2(&actions, out_pipe[1], STDOUT_FILENO);

  std::vector<char *> args;
  args.reserve(argv.size() + 1);
  for (const auto & arg : argv) {
    args.push_back(const_cast<char *>(arg.c_str()));
  }
  args.push_back(nullptr);

  pid_t pid = -1;
  int spawn_err = posix_spawnp(&pid, args[0], &actions, nullptr, args.data(), environ);
  posix_spawn_file_actions_destroy(&actions);

  // The child has its own copies now; close ours so EOF is seen when it exits
  close_fd(in_pipe[0]);
  close_fd(out_pipe[1]);
  if (spawn_err != 0) {
    close_fd(in_pipe[1]);
    close_fd(out_pipe[0]);
    return errno_message("Starting '" + argv[0] + "'", spawn_err);
  }
  pid_ = pid;
  stdin_ = in_pipe[1];
  stdout_ = out_pipe[0];
#ifdef F_SETNOSIGPIPE
  // macOS: writing to a closed pipe fails with EPIPE without raising SIGPIPE
  fcntl(stdin_, F_SETNOSIGPIPE, 1);
#endif
  started_ = true;
  return std::nullopt;
}

bool Subprocess::write(const void * data, std::size_t size)
{
  if (stdin_ < 0) {
    return false;
  }
  // If the child has closed its stdin, write() fails with EPIPE and raises SIGPIPE, which would
  // kill this process. Block SIGPIPE in this thread while writing, and discard one raised here.
  sigset_t sigpipe, old_mask;
  sigemptyset(&sigpipe);
  sigaddset(&sigpipe, SIGPIPE);
  pthread_sigmask(SIG_BLOCK, &sigpipe, &old_mask);

  bool ok = true;
  const auto * bytes = static_cast<const char *>(data);
  std::size_t offset = 0;
  while (offset < size) {
    ssize_t n = ::write(stdin_, bytes + offset, size - offset);
    if (n < 0) {
      if (errno == EINTR) {
        continue;
      }
#ifndef F_SETNOSIGPIPE
      // Where SIGPIPE cannot be suppressed on the pipe (start()), it is pending; discard it.
      // sigtimedwait is not available on macOS, which uses F_SETNOSIGPIPE instead.
      if (errno == EPIPE) {
        timespec zero{0, 0};
        sigtimedwait(&sigpipe, nullptr, &zero);
      }
#endif
      ok = false;  // The child exited or closed its stdin
      break;
    }
    offset += static_cast<std::size_t>(n);
  }
  pthread_sigmask(SIG_SETMASK, &old_mask, nullptr);
  return ok;
}

void Subprocess::close_stdin()
{
  close_fd(stdin_);
}

long Subprocess::read(void * buffer, std::size_t size)
{
  if (stdout_ < 0) {
    return -1;
  }
  for (;; ) {
    ssize_t n = ::read(stdout_, buffer, size);
    if (n < 0 && errno == EINTR) {
      continue;
    }
    return static_cast<long>(n);
  }
}

void Subprocess::terminate()
{
  if (pid_ > 0 && !exit_code_) {
    ::kill(pid_, SIGTERM);
  }
}

void Subprocess::kill()
{
  if (pid_ > 0 && !exit_code_) {
    ::kill(pid_, SIGKILL);
  }
}

std::optional<int> Subprocess::wait_for(std::chrono::milliseconds timeout)
{
  if (exit_code_ || pid_ <= 0) {
    return exit_code_;
  }
  auto deadline = std::chrono::steady_clock::now() + timeout;
  for (;; ) {
    int status = 0;
    pid_t result = ::waitpid(pid_, &status, WNOHANG);
    if (result == pid_) {
      exit_code_ = exit_code_from_status(status);
      return exit_code_;
    }
    if (result < 0 && errno != EINTR) {
      exit_code_ = -1;  // Not our child any more; nothing to wait for
      return exit_code_;
    }
    auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      return std::nullopt;
    }
    std::this_thread::sleep_for(std::min<std::chrono::steady_clock::duration>(
        deadline - now, std::chrono::milliseconds(5)));
  }
}

int Subprocess::wait()
{
  if (exit_code_ || pid_ <= 0) {
    return exit_code_.value_or(-1);
  }
  int status = 0;
  while (::waitpid(pid_, &status, 0) < 0) {
    if (errno != EINTR) {
      exit_code_ = -1;
      return -1;
    }
  }
  exit_code_ = exit_code_from_status(status);
  return *exit_code_;
}

Subprocess::~Subprocess()
{
  if (started_ && !exit_code_) {
    close_stdin();
    terminate();
    if (!wait_for(std::chrono::seconds(2))) {
      kill();
      wait();
    }
  }
  close_fd(stdin_);
  close_fd(stdout_);
}

#endif

std::optional<std::string> run_process(
  const std::vector<std::string> & argv,
  const std::string & input,
  std::vector<uint8_t> & output,
  int & exit_code)
{
  if (argv.empty()) {
    return std::string("run_process: no program given");
  }
  Subprocess child;
  if (auto error = child.start(argv)) {
    return error;
  }
  // Written from a separate thread, so a child that writes output before reading all its
  // input cannot deadlock
  std::thread writer([&child, &input]() {
      child.write(input.data(), input.size());
      child.close_stdin();
    });
  char buffer[4096];
  long n;
  while ((n = child.read(buffer, sizeof(buffer))) > 0) {
    output.insert(output.end(), buffer, buffer + n);
  }
  writer.join();
  exit_code = child.wait();
  return std::nullopt;
}
