#include "cmd.h"

/* "-?digits" at *s (before end) -> value clamped to +-100, *s moved past it; 0 if no digit */
static int parse_num(const char **s, const char *end, int *out)
{
  const char *p = *s;
  int neg = p < end && *p == '-';
  p += neg;
  if (p == end || *p < '0' || *p > '9') return 0;
  long x = 0;
  for (; p < end && *p >= '0' && *p <= '9'; p++) if (x <= 100) x = x * 10 + (*p - '0');
  if (x > 100) x = 100;
  *out = (int)(neg ? -x : x);
  *s = p;
  return 1;
}

int cmd_feed(cmd_parser_t *p, char c)
{
  if (c != '\n' && c != '\r') {
    if (p->n < sizeof p->buf) p->buf[p->n] = c;
    if (p->n <= sizeof p->buf) p->n++;   /* sizeof buf + 1 = overflow marker */
    return 0;
  }
  if (p->n == 0) return 0;               /* empty line, e.g. the '\n' after a '\r' */
  unsigned n = p->n;
  p->n = 0;
  if (n > sizeof p->buf) return -1;      /* too long */
  /* exactly "V<-?digits> T<-?digits>": no spaces, '+' or 0 bytes anywhere else */
  const char *s = p->buf, *end = p->buf + n;
  int v, t;
  if (*s++ != 'V' || !parse_num(&s, end, &v)) return -1;
  if (end - s < 2 || s[0] != ' ' || s[1] != 'T') return -1;
  s += 2;
  if (!parse_num(&s, end, &t) || s != end) return -1;
  p->v = (int8_t)v;
  p->t = (int8_t)t;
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
  /* compiler barriers: buf is not volatile, so keep its read after the head check
     and before tail hands the slot back to the ISR (single core, no DMB needed) */
  __asm volatile("" ::: "memory");
  *c = r->buf[r->tail];
  __asm volatile("" ::: "memory");
  r->tail = (r->tail + 1) & (CMD_RX_SIZE - 1);
  return 1;
}
