/*
 * rcutils_strdup on the strings rcl copies from the command line, as rclcpp::init does for the
 * path after --params-file. If the runtime's memchr misses the NUL, rcutils_strndup copies
 * SIZE_MAX bytes and this crashes, as audio2's nodes did, with 0xC0000005 or 0xC0000374.
 *
 * Needs only rcutils. Build and run with Visual Studio's x64 tools, and with the ROS 2 install's
 * bin directory on PATH (C:\pixi_ws\ros2-windows\setup.bat does that):
 *   cl /O2 strdup_demo.c /I C:\pixi_ws\ros2-windows\include\rcutils ^
 *     /link /LIBPATH:C:\pixi_ws\ros2-windows\lib rcutils.lib
 *   strdup_demo.exe
 * Prints one line per copy that comes back wrong; ends with "all copies right" if none crashed
 * and none were wrong.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"
#include "rcutils/strdup.h"

int main(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  unsigned long wrong = 0;
  for (int round = 0; round < 1000; ++round) {
    for (size_t length = 1; length <= 300; ++length) {
      /* A fresh heap string each time, at whatever address the heap gives */
      char * str = malloc(length + 1);
      memset(str, 'x', length);
      str[length] = '\0';
      char * copy = rcutils_strdup(str, allocator);
      if (copy == NULL || strcmp(copy, str) != 0) {
        ++wrong;
        printf("round %d, length %zu: wrong copy\n", round, length);
      }
      allocator.deallocate(copy, allocator.state);
      free(str);
    }
  }
  printf(wrong ? "%lu copies wrong\n" : "all copies right\n", wrong);
  return wrong ? 1 : 0;
}
