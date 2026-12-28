/* Küçük test yardımcıları. Her test kendi sürecinde (fork) koşar: modüllerin static
   değişkenleri böylece gerçek açılıştaki gibi sıfırdan başlar. */
#ifndef CHECK_H
#define CHECK_H

#include <stdio.h>
#include <stdlib.h>
#include <sys/wait.h>
#include <unistd.h>

static int fails;

#define CHECK(cond, ...) do { \
    if (cond) break; \
    fails++; printf("    HATA %s:%d  ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); \
  } while (0)

#define NEAR(got, want, tol, name) \
  CHECK((double)(got) >= (double)(want) - (tol) && (double)(got) <= (double)(want) + (tol), \
        "%s = %.4g, beklenen %.4g +- %.3g", name, (double)(got), (double)(want), (double)(tol))

static int total_failed;

static void run_test(const char *name, void (*fn)(void))
{
  fflush(stdout);
  pid_t pid = fork();
  if (pid == 0) { fn(); fflush(stdout); _exit(fails ? 1 : 0); }
  int status = 1;
  waitpid(pid, &status, 0);
  if (status) total_failed++;
  printf("  %-4s %s\n", status ? "HATA" : "ok", name);
}
#define RUN(fn) run_test(#fn, fn)

#endif
