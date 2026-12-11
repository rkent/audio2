/*
 * Does the C runtime's memchr find a string's NUL when given a length of SIZE_MAX?
 *
 * rcutils_strdup(str) calls rcutils_strndup(str, SIZE_MAX), which finds the end of str with
 * memchr(str, '\0', SIZE_MAX). If memchr returns NULL there, strndup copies SIZE_MAX bytes and
 * the process crashes. This program makes that memchr call for strings at every alignment, of
 * many lengths, and with the NUL just before a page boundary, and counts the calls that do not
 * return the NUL's address. It never copies anything, so it does not crash.
 *
 * Plain C, no ROS. Build and run:
 *   Windows:  cl /O2 memchr_demo.c && memchr_demo.exe
 *   Linux:    cc -O2 memchr_demo.c -o memchr_demo && ./memchr_demo
 * Exit status 0 if every call found the NUL, 1 if any did not.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Called through a pointer, so the compiler uses the runtime's memchr and cannot fold the call */
static void * (*volatile memchr_fn)(const void *, int, size_t) = memchr;

static unsigned long calls = 0;
static unsigned long failures = 0;

static void check(const char * str, size_t length, const char * where)
{
  const char * p = memchr_fn(str, '\0', SIZE_MAX);
  ++calls;
  if (p != str + length) {
    if (++failures <= 20) {
      printf("FAIL %s: str=%p (address %% 64 = %2u), length %3zu: memchr returned %p, not %p\n",
        where, (const void *)str, (unsigned)((uintptr_t)str % 64), length, (const void *)p,
        (const void *)(str + length));
    }
  }
}

int main(void)
{
  enum { PAGE = 4096, MAX_LENGTH = 300, MAX_OFFSET = 64 };

  /* Strings at every offset from a 64-byte boundary, of lengths 0 to MAX_LENGTH */
  char * buffer = malloc(MAX_OFFSET + MAX_LENGTH + 128);
  char * aligned = (char *)(((uintptr_t)buffer + 63) & ~(uintptr_t)63);
  for (size_t offset = 0; offset < MAX_OFFSET; ++offset) {
    for (size_t length = 0; length <= MAX_LENGTH; ++length) {
      char * str = aligned + offset;
      memset(str, 'x', length);
      str[length] = '\0';
      memset(str + length + 1, 'y', 32);  /* No other NUL right after it */
      check(str, length, "aligned buffer");
    }
  }

  /* Strings whose NUL is the last byte, or near the last byte, before a page boundary */
  char * pages = malloc(3 * PAGE);
  char * boundary = (char *)(((uintptr_t)pages + PAGE - 1) & ~(uintptr_t)(PAGE - 1)) + PAGE;
  for (size_t gap = 0; gap < 64; ++gap) {
    for (size_t length = 0; length <= MAX_LENGTH; ++length) {
      char * nul = boundary - 1 - gap;
      char * str = nul - length;
      memset(str, 'x', length);
      *nul = '\0';
      check(str, length, "before a page boundary");
    }
  }

  /* Heap strings, as rcl's command-line copies are */
  for (size_t length = 0; length <= MAX_LENGTH; ++length) {
    char * str = malloc(length + 1);
    memset(str, 'x', length);
    str[length] = '\0';
    check(str, length, "heap");
    free(str);
  }

  printf("%lu calls of memchr(str, '\\0', SIZE_MAX), %lu did not return the NUL\n",
    calls, failures);
  free(pages);
  free(buffer);
  return failures ? 1 : 0;
}
