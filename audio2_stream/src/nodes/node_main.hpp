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

#ifndef NODES__NODE_MAIN_HPP_
#define NODES__NODE_MAIN_HPP_

#include <cstdio>
#include <exception>

/**
 * Run a node program's body, and report an exception that escapes it (a bad parameter, say, or an
 * audio device that will not open) with exit status 1. Left to escape main(), the exception would
 * end the process in std::terminate without unwinding the stack, so the destructors that close
 * streams and audio devices would not run.
 */
inline int run_node_main(const char * program, int (*body)(int, char **), int argc, char ** argv)
{
  try {
    return body(argc, argv);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "%s: %s\n", program, e.what());
  } catch (...) {
    std::fprintf(stderr, "%s: unknown exception\n", program);
  }
  return 1;
}

#endif  // NODES__NODE_MAIN_HPP_
