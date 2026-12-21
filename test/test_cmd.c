/* Host test for the UART command parser:
     gcc -std=c11 -Wall -Wextra -I Inc test/test_cmd.c Src/cmd.c -o build/test_cmd && build/test_cmd */
#include <assert.h>
#include <stdio.h>
#include "cmd.h"

static int feed(cmd_parser_t *p, const char *s)
{
  int r = 0;
  while (*s) { int k = cmd_feed(p, *s++); if (k) r = k; }
  return r;
}

int main(void)
{
  cmd_parser_t p = {0};
  assert(feed(&p, "V50 T-20\n") == 1 && p.v == 50 && p.t == -20);
  assert(feed(&p, "V-100 T0\r\n") == 1 && p.v == -100 && p.t == 0);
  assert(feed(&p, "V999 T-999\n") == 1 && p.v == 100 && p.t == -100);       /* clamped */
  /* bad lines are rejected and keep the last valid command */
  assert(feed(&p, "hello\n") == -1 && p.v == 100 && p.t == -100);
  assert(feed(&p, "V T5\n") == -1);
  assert(feed(&p, "V5 T\n") == -1);
  assert(feed(&p, "V5 T5x\n") == -1);
  assert(feed(&p, "V5T5\n") == -1);
  /* a line longer than the buffer is dropped whole, the next line still parses */
  assert(feed(&p, "V1 T1 0123456789012345678901234567890\n") == -1);
  assert(feed(&p, "V7 T-7\n") == 1 && p.v == 7 && p.t == -7);
  /* a line split across calls (bytes arrive one at a time) */
  assert(feed(&p, "V3") == 0 && feed(&p, "3 T4\n") == 1 && p.v == 33 && p.t == 4);
  printf("test_cmd: all checks passed\n");
  return 0;
}
