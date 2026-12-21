/* Host test for the UART command parser:
     gcc -std=c11 -Wall -Wextra -I Inc test/test_cmd.c Src/cmd.c -o build/test_cmd && build/test_cmd */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "cmd.h"

static int feed(cmd_parser_t *p, const char *s)
{
  int r = 0;
  while (*s) { int k = cmd_feed(p, *s++); if (k) r = k; }
  return r;
}

static void put_str(cmd_rx_t *rx, const char *s)
{
  while (*s) cmd_rx_put(rx, (uint8_t)*s++, 0);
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
  /* ring overflow (review 1): the main loop drained "V-5", then stalled while a full ring's
     worth of bytes and "0 T-20\n" arrived. The lapped ring must not splice them into V-50 T-20. */
  {
    cmd_rx_t rx = {0};
    cmd_parser_t q = {0};
    uint8_t c;
    int bad_valid = 0, r;
    put_str(&rx, "V-5");
    while (cmd_rx_get(&rx, &c)) cmd_feed(&q, (char)c);
    int dropped = 0;
    for (int i = 0; i < CMD_RX_SIZE; i++) dropped += !cmd_rx_put(&rx, 'x', 0);
    assert(dropped > 0);   /* ring holds CMD_RX_SIZE - 1 bytes */
    put_str(&rx, "0 T-20\n");
    while (cmd_rx_get(&rx, &c))
      if (cmd_feed(&q, (char)c) == 1 && q.v == -50) bad_valid = 1;
    put_str(&rx, "V7 T7\nV8 T8\n");  /* the link recovers: a later line parses again */
    while (cmd_rx_get(&rx, &c))
      if ((r = cmd_feed(&q, (char)c)) == 1 && q.v == -50) bad_valid = 1;
    assert(!bad_valid);
    assert(q.v == 8 && q.t == 8);
  }
  /* UART error (review 2): a byte flagged FE/NE/ORE ('7' received for '2') rejects its line */
  {
    cmd_rx_t rx = {0};
    cmd_parser_t q = {0};
    uint8_t c;
    int r = 0;
    put_str(&rx, "V");
    cmd_rx_put(&rx, '7', 1);
    put_str(&rx, "0 T0\n");
    while (cmd_rx_get(&rx, &c)) { int k = cmd_feed(&q, (char)c); if (k) r = k; }
    assert(r == -1);
    put_str(&rx, "V20 T0\n");    /* next clean line parses */
    while (cmd_rx_get(&rx, &c)) { int k = cmd_feed(&q, (char)c); if (k) r = k; }
    assert(r == 1 && q.v == 20);
  }
  /* strict format (review 3): only "V<-?digits> T<-?digits>" */
  {
    cmd_parser_t q = {0};
    const char *bad[] = { "V 5 T5\n", "V5  T5\n", "V5 T 5\n", "V+5 T5\n", "V5 T+5\n", "V5 T5 \n",
                          " V5 T5\n", "V- T5\n", "V5 T-\n", "V--5 T5\n", "V5 t5\n", "V5xT5\n" };
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++) assert(feed(&q, bad[i]) == -1);
    /* a 0 byte (UART error marker or a break) anywhere in the line rejects it */
    const char z1[] = "V5 T5\0garbage\n", z2[] = "V5 T5\0\n", z3[] = "V5\0 T5\n";
    const char *zs[] = { z1, z2, z3 };
    const unsigned zn[] = { sizeof z1 - 1, sizeof z2 - 1, sizeof z3 - 1 };
    for (unsigned i = 0; i < 3; i++) {
      int r = 0;
      for (unsigned k = 0; k < zn[i]; k++) { int x = cmd_feed(&q, zs[i][k]); if (x) r = x; }
      assert(r == -1);
    }
    assert(feed(&q, "V-0 T0\n") == 1 && q.v == 0);   /* still accepted: -?digits */
  }
  /* dropped bytes must not splice (lost marker): "V1" stored, "2 T3\n" dropped on a full ring,
     then "4 T4\n" arrives -> without the marker the parser would see V14 T4 */
  {
    cmd_rx_t rx = {0};
    cmd_parser_t q = {0};
    uint8_t c;
    int r = 0;
    for (int i = 0; i < CMD_RX_SIZE - 3; i++) cmd_rx_put(&rx, '\n', 0);
    put_str(&rx, "V1");                       /* ring now full (CMD_RX_SIZE - 1 bytes) */
    assert(!cmd_rx_put(&rx, '2', 0));
    put_str(&rx, " T3\n");                     /* dropped too */
    while (cmd_rx_get(&rx, &c)) cmd_feed(&q, (char)c);
    put_str(&rx, "4 T4\n");
    while (cmd_rx_get(&rx, &c)) { int k = cmd_feed(&q, (char)c); if (k) r = k; }
    assert(r == -1 && q.v != 14);
  }
  /* line length boundary: 24 bytes (sizeof buf) parse, 25+ are rejected, not truncated */
  {
    cmd_parser_t q = {0};
    char line[64] = "V1 T";
    memset(line + 4, '1', 20);
    strcpy(line + 24, "\n");
    assert(feed(&q, line) == 1 && q.v == 1 && q.t == 100);
    memset(line + 4, '1', 21);
    strcpy(line + 25, "\n");
    assert(feed(&q, line) == -1);
    memset(line + 4, '1', 40);
    strcpy(line + 44, "\n");
    assert(feed(&q, line) == -1);
  }
  printf("test_cmd: all checks passed\n");
  return 0;
}
