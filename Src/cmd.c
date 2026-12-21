#include "cmd.h"
#include <stdlib.h>

static int clamp100(long x) { return x > 100 ? 100 : (x < -100 ? -100 : (int)x); }

int cmd_feed(cmd_parser_t *p, char c)
{
  if (c != '\n' && c != '\r') {
    if (p->n < sizeof p->buf - 1) p->buf[p->n] = c;
    if (p->n < sizeof p->buf) p->n++;  /* stops at sizeof buf = overflow marker */
    return 0;
  }
  if (p->n == 0) return 0;             /* empty line, e.g. the '\n' after a '\r' */
  int ok = p->n < sizeof p->buf;
  p->buf[ok ? p->n : 0] = '\0';
  p->n = 0;
  char *e;
  if (!ok || p->buf[0] != 'V') return -1;
  long v = strtol(p->buf + 1, &e, 10);
  if (e == p->buf + 1 || e[0] != ' ' || e[1] != 'T') return -1;
  char *t0 = e + 2;
  long t = strtol(t0, &e, 10);
  if (e == t0 || *e != '\0') return -1;
  p->v = (int8_t)clamp100(v);
  p->t = (int8_t)clamp100(t);
  return 1;
}

int cmd_rx_put(cmd_rx_t *r, uint8_t c, int err)
{
  uint16_t next = (r->head + 1) & (CMD_RX_SIZE - 1);
  if (next == r->tail) { r->lost = 1; return 0; }
  r->buf[r->head] = (r->lost || err) ? 0 : c;
  r->lost = 0;
  r->head = next;
  return 1;
}

int cmd_rx_get(cmd_rx_t *r, uint8_t *c)
{
  if (r->tail == r->head) return 0;
  *c = r->buf[r->tail];
  r->tail = (r->tail + 1) & (CMD_RX_SIZE - 1);
  return 1;
}
