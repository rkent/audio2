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

#if defined(_MSC_VER)
#include <intrin.h>
static void cpuid(int leaf, int sub, unsigned int r[4])
{
  int regs[4];
  __cpuidex(regs, leaf, sub);
  for (int i = 0; i < 4; ++i) {r[i] = (unsigned int)regs[i];}
}
#elif defined(__x86_64__) || defined(__i386__)
#include <cpuid.h>
static void cpuid(int leaf, int sub, unsigned int r[4])
{
  __cpuid_count(leaf, sub, r[0], r[1], r[2], r[3]);
}
#else
static void cpuid(int leaf, int sub, unsigned int r[4])
{
  (void)leaf; (void)sub; r[0] = r[1] = r[2] = r[3] = 0;
}
#endif

#ifdef _WIN32
#include <windows.h>

/* Follow the jumps from a function's address (import, incremental-link and function override
   thunks) to the code that runs */
static const unsigned char * follow_jumps(const unsigned char * p)
{
  for (int hop = 0; hop < 8; ++hop) {
    if (p[0] == 0xe9) {
      p = p + 5 + *(const int32_t *)(p + 1);
    } else if (p[0] == 0xeb) {
      p = p + 2 + (int8_t)p[1];
    } else if (p[0] == 0xff && p[1] == 0x25) {
      p = *(const unsigned char * const *)(p + 6 + *(const int32_t *)(p + 2));
    } else if (p[0] == 0x48 && p[1] == 0xff && p[2] == 0x25) {
      p = *(const unsigned char * const *)(p + 7 + *(const int32_t *)(p + 3));
    } else {
      break;
    }
  }
  return p;
}

/* Where a function's code is, as a module and offset: Windows may replace a runtime function
   with another at load time, through the runtime DLL's function override thunks (section fothk) */
static void print_code(const char * name, const void * function)
{
  const unsigned char * code = follow_jumps((const unsigned char *)function);
  HMODULE module = NULL;
  char path[MAX_PATH] = "?";
  if (GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
    GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT, (LPCSTR)code, &module))
  {
    GetModuleFileNameA(module, path, MAX_PATH);
  }
  printf("  %s runs %s+0x%llx:", name, path,
    (unsigned long long)(code - (const unsigned char *)module));
  for (int i = 0; i < 16; ++i) {
    printf(" %02x", code[i]);
  }
  printf("\n");
}
#endif

/* The CPU and the features a C runtime chooses its memchr and memcpy by */
static void print_cpu(void)
{
  unsigned int r[4];
  char vendor[13] = {0};
  char brand[49] = {0};
  cpuid(0, 0, r);
  unsigned int max_leaf = r[0];
  memcpy(vendor, &r[1], 4);
  memcpy(vendor + 4, &r[3], 4);
  memcpy(vendor + 8, &r[2], 4);
  cpuid(0x80000000, 0, r);
  if (r[0] >= 0x80000004) {
    for (int i = 0; i < 3; ++i) {
      cpuid(0x80000002 + i, 0, r);
      memcpy(brand + 16 * i, r, 16);
    }
  }
  cpuid(1, 0, r);
  unsigned int leaf1_ecx = r[2];
  unsigned int leaf7_ebx = 0, leaf7_edx = 0;
  if (max_leaf >= 7) {
    cpuid(7, 0, r);
    leaf7_ebx = r[1];
    leaf7_edx = r[3];
  }
  printf("CPU: %s, %s\n", vendor, brand);
  printf("  family/model/stepping signature 0x%08x\n", (cpuid(1, 0, r), r[0]));
  printf("  SSE4.2 %d, AVX %d, AVX2 %d, BMI2 %d, AVX-512F %d, AVX-512BW %d, ERMS %d, FSRM %d\n",
    (leaf1_ecx >> 20) & 1, (leaf1_ecx >> 28) & 1, (leaf7_ebx >> 5) & 1, (leaf7_ebx >> 8) & 1,
    (leaf7_ebx >> 16) & 1, (leaf7_ebx >> 30) & 1, (leaf7_ebx >> 9) & 1, (leaf7_edx >> 4) & 1);
}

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

  print_cpu();
#ifdef _WIN32
  print_code("memchr", (const void *)(uintptr_t)memchr_fn);
  print_code("memcpy", (const void *)(uintptr_t)memcpy);
#endif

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
