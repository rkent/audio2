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

// Child program for test_subprocess, standing in for cat, echo, sh -c "exit N" and true.
// Usage:
//   subprocess_helper cat          copy stdin to stdout unchanged
//   subprocess_helper args A B...  write each argument followed by a NUL byte
//   subprocess_helper exit N       exit with code N
//   subprocess_helper ignore       exit 0 without reading stdin
//   subprocess_helper flood N      write N bytes to stdout before reading stdin, then copy stdin

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#define read_fd _read
#define write_fd _write
#else
#include <unistd.h>
#define read_fd read
#define write_fd write
#endif

namespace
{

// Copies with unbuffered reads and writes, so each piece of input is echoed as soon as it
// arrives, like cat. fread would wait to fill its whole buffer, and stdout to a pipe is fully
// buffered, so a caller exchanging data with a running child would never see a reply.
void copy_stdin_to_stdout()
{
  std::vector<char> buffer(65536);
  int count;
  while ((count = read_fd(0, buffer.data(), static_cast<unsigned>(buffer.size()))) > 0) {
    int offset = 0;
    while (offset < count) {
      const int written = write_fd(1, buffer.data() + offset,
          static_cast<unsigned>(count - offset));
      if (written <= 0) {
        return;
      }
      offset += written;
    }
  }
}

}  // namespace

int main(int argc, char ** argv)
{
#ifdef _WIN32
  // No CR/LF translation, so bytes pass through exactly
  _setmode(_fileno(stdin), _O_BINARY);
  _setmode(_fileno(stdout), _O_BINARY);
#endif
  if (argc < 2) {
    return 99;
  }
  const char * mode = argv[1];
  if (std::strcmp(mode, "cat") == 0) {
    copy_stdin_to_stdout();
  } else if (std::strcmp(mode, "args") == 0) {
    for (int i = 2; i < argc; i++) {
      std::fwrite(argv[i], 1, std::strlen(argv[i]) + 1, stdout);
    }
  } else if (std::strcmp(mode, "exit") == 0 && argc == 3) {
    return std::atoi(argv[2]);
  } else if (std::strcmp(mode, "ignore") == 0) {
    return 0;
  } else if (std::strcmp(mode, "flood") == 0 && argc == 3) {
    std::vector<char> data(static_cast<std::size_t>(std::atol(argv[2])), 'f');
    std::fwrite(data.data(), 1, data.size(), stdout);
    std::fflush(stdout);
    copy_stdin_to_stdout();
  } else {
    return 99;
  }
  return 0;
}
