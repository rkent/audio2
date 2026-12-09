#ifndef AUDIO2_STREAM__NODES__NODE_MAIN_HPP_
#define AUDIO2_STREAM__NODES__NODE_MAIN_HPP_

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

#endif  // AUDIO2_STREAM__NODES__NODE_MAIN_HPP_
