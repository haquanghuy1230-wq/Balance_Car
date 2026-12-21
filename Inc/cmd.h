#ifndef CMD_H
#define CMD_H

#include <stdint.h>

/* Drive commands from the ESP32 over USART1: "V<speed> T<turn>\n", each -100..100
   (esp32/src/main.cpp). Pure parser, no HAL: unit-tested on the PC by test/test_cmd.c. */
typedef struct {
  char buf[24];
  uint8_t n;         /* chars in buf; > sizeof buf - 1 = line too long, skipped to '\n' */
  int8_t v, t;       /* last valid command */
} cmd_parser_t;

/* Byte ring between the USART1 RX interrupt (cmd_rx_put) and the main loop (cmd_rx_get). */
#define CMD_RX_SIZE 64
typedef struct {
  uint8_t buf[CMD_RX_SIZE];
  volatile uint16_t head;  /* written only by cmd_rx_put */
  volatile uint16_t tail;  /* written only by cmd_rx_get */
} cmd_rx_t;

void cmd_rx_put(cmd_rx_t *r, uint8_t c);
int cmd_rx_get(cmd_rx_t *r, uint8_t *c);  /* 1 = got a byte */

/* Feed one received char. Returns 1 when it completes a valid line (then p->v, p->t are set),
   -1 for a completed line that is not a command, 0 otherwise. Values are clamped to +-100. */
int cmd_feed(cmd_parser_t *p, char c);

#endif
