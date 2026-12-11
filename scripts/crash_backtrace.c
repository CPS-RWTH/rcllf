// Copyright 2026 rcllf Contributors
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

// Preloadable SIGABRT / SIGSEGV / SIGBUS handler that prints a backtrace of
// every thread to stderr, then re-raises.
// It also prints the shutdown timeline: every exit() call, entry and return of
// rcllf_runtime_shutdown() and every socket shutdown() print one line with
// the thread id and CLOCK_MONOTONIC ns (the clock of LTTng UST events). An
// exit() off the main thread also dumps every thread. With RQ2B_DROP_LOG set
// (a run script sets it beside its LD_PRELOAD) the same lines go to
// crash-<pid>.txt in that file's directory.
// Build: gcc -shared -fPIC -O1 -g -o crash_backtrace.so scripts/crash_backtrace.c -ldl
// Use:   LD_PRELOAD=$PWD/crash_backtrace.so <binary>
#define _GNU_SOURCE
#include <dirent.h>
#include <dlfcn.h>
#include <execinfo.h>
#include <fcntl.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#define DUMP_SIGNAL (SIGRTMIN + 7)

static int g_file = -1;
static atomic_int g_dump_done;

static long tid_now(void) {return syscall(SYS_gettid);}

static void out(const char * s, size_t n)
{
  write(STDERR_FILENO, s, n);
  if (g_file >= 0) {
    write(g_file, s, n);
  }
}

static void outs(const char * s) {out(s, strlen(s));}

static void out_num(long long v)
{
  char d[24];
  int n = 0;
  int neg = v < 0;
  unsigned long long u = neg ? (unsigned long long)(-v) : (unsigned long long)v;
  do {
    d[n++] = (char)('0' + u % 10);
    u /= 10;
  } while (u > 0 && n < 23);
  if (neg) {
    d[n++] = '-';
  }
  char r[24];
  for (int i = 0; i < n; ++i) {
    r[i] = d[n - 1 - i];
  }
  out(r, n);
}

// "*** crash_backtrace: <what> tid <tid> pid <pid> mono_ns <ns>"
static void head(const char * what, long arg)
{
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  outs("\n*** crash_backtrace: ");
  outs(what);
  if (arg != -1) {
    outs(" ");
    out_num(arg);
  }
  outs(" tid ");
  out_num(tid_now());
  outs(" pid ");
  out_num(getpid());
  outs(" mono_ns ");
  out_num((long long)ts.tv_sec * 1000000000LL + ts.tv_nsec);
  outs("\n");
}

static void trace_self(void)
{
  void * frames[64];
  int n = backtrace(frames, 64);
  backtrace_symbols_fd(frames, n, STDERR_FILENO);
  if (g_file >= 0) {
    backtrace_symbols_fd(frames, n, g_file);
  }
}

static void on_dump(int sig)
{
  (void)sig;
  head("thread", -1);
  trace_self();
  atomic_store(&g_dump_done, 1);
}

// Backtrace of the calling thread, then of every other thread, one at a time.
static void dump_all(void)
{
  trace_self();
  int dir = open("/proc/self/task", O_RDONLY | O_DIRECTORY);
  if (dir < 0) {
    return;
  }
  char buf[4096];
  long n;
  while ((n = syscall(SYS_getdents64, dir, buf, sizeof(buf))) > 0) {
    for (long off = 0; off < n; ) {
      struct dirent64 * e = (struct dirent64 *)(buf + off);
      off += e->d_reclen;
      long t = strtol(e->d_name, NULL, 10);
      if (t <= 0 || t == tid_now()) {
        continue;
      }
      atomic_store(&g_dump_done, 0);
      if (syscall(SYS_tgkill, getpid(), t, DUMP_SIGNAL) != 0) {
        continue;
      }
      for (int i = 0; i < 200 && !atomic_load(&g_dump_done); ++i) {
        struct timespec d = {0, 1000000};
        nanosleep(&d, NULL);
      }
    }
  }
  close(dir);
}

static void on_crash(int sig)
{
  head(strsignal(sig), -1);
  dump_all();
  signal(sig, SIG_DFL);
  raise(sig);
}

void exit(int status)
{
  static void (*real)(int);
  if (!real) {
    real = (void (*)(int))dlsym(RTLD_NEXT, "exit");
  }
  if (tid_now() != getpid()) {
    head("exit off the main thread, status", status);
    dump_all();
  } else {
    head("exit, status", status);
  }
  real(status);
  __builtin_unreachable();
}

void rcllf_runtime_shutdown(void)
{
  void (*real)(void) = (void (*)(void))dlsym(RTLD_NEXT, "rcllf_runtime_shutdown");
  head("rcllf_runtime_shutdown enter", -1);
  if (real) {
    real();
  }
  head("rcllf_runtime_shutdown return", -1);
}

int shutdown(int fd, int how)
{
  static int (*real)(int, int);
  if (!real) {
    real = (int (*)(int, int))dlsym(RTLD_NEXT, "shutdown");
  }
  head("socket shutdown, fd", fd);
  return real(fd, how);
}

__attribute__((constructor)) static void install(void)
{
  void * warm[1];
  backtrace(warm, 1);  // load libgcc before a crash needs it
  const char * log = getenv("RQ2B_DROP_LOG");
  if (log && *log) {
    char path[4096];
    const char * slash = strrchr(log, '/');
    int dlen = slash ? (int)(slash - log) : 1;
    snprintf(path, sizeof(path), "%.*s/crash-%d.txt", dlen, slash ? log : ".", getpid());
    g_file = open(path, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
  }
  struct sigaction sa;
  memset(&sa, 0, sizeof(sa));
  sa.sa_handler = on_dump;
  sa.sa_flags = SA_RESTART;
  sigaction(DUMP_SIGNAL, &sa, NULL);
  signal(SIGABRT, on_crash);
  signal(SIGSEGV, on_crash);
  signal(SIGBUS, on_crash);
}
