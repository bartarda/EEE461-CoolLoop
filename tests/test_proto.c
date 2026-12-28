#ifndef STM32F411xE      /* yalnız bilgisayarda derlenir; CubeIDE kart derlemesinde bu dosyayı boş görür */
/* CRC-16 ve paket çözücü: bozuk, eksik ve çöp veriler (FR-9) */
#include "check.h"
#include "sim.h"
#include "proto.h"
#include <string.h>

static uint8_t sent[4096];
static int     n_sent;
static void capture(const uint8_t *p, int n) { memcpy(sent + n_sent, p, (size_t)n); n_sent += n; }

static void start(void) { sim_init(); sim_uart_out = capture; proto_init(); }
static int  frame(uint8_t *b, uint8_t type, uint8_t seq, const void *data, uint8_t len)
{
  b[0] = 0xA5; b[1] = len; b[2] = type; b[3] = seq;
  memcpy(b + 4, data, len);
  uint16_t c = proto_crc16(b + 1, len + 3u);
  b[4 + len] = (uint8_t)c; b[5 + len] = (uint8_t)(c >> 8);
  return len + 6;
}
static int receive_all(proto_msg_t *m)          /* gelen byte'ları işle, kaç paket çıktığını say */
{
  int n = 0;
  proto_msg_t x;
  for (int i = 0; i < 600; i++) { sim_advance(1); proto_poll(); while (proto_receive(&x)) { *m = x; n++; } }
  return n;
}

static void crc_check_value(void) { CHECK(proto_crc16((const uint8_t *)"123456789", 9) == 0x29B1, "CRC yanlis"); }

static void good_frames(void)
{
  start();
  uint8_t b[200]; proto_msg_t m;
  int n = frame(b, 0x11, 7, "\x84\x03", 2);
  n += frame(b + n, 0x13, 8, "\x64\x00\x32\x00", 4);
  n += frame(b + n, 0x14, 9, "", 0);
  sim_uart_in(b, n);
  CHECK(receive_all(&m) == 3 && m.type == 0x14 && m.seq == 9 && m.len == 0, "son paket %02X/%u/%u", m.type, m.seq, m.len);
  CHECK(proto_rejected() == 0, "saglam paket atildi");
}

static void every_corrupted_bit_is_rejected(void)
{
  start();
  uint8_t b[16]; proto_msg_t m;
  int n = frame(b, 0x11, 1, "\x84\x03", 2), accepted = 0;
  for (int i = 0; i < n; i++) for (int k = 0; k < 8; k++) {
    uint8_t c[16];
    memcpy(c, b, (size_t)n);
    c[i] ^= (uint8_t)(1 << k);
    sim_uart_in(c, n);
    accepted += receive_all(&m);
  }
  CHECK(accepted == 0, "%d bozuk paket kabul edildi", accepted);
  sim_uart_in(b, n);
  CHECK(receive_all(&m) == 1, "bozuk paketlerden sonra saglam paket okunmadi");
}

static void truncated_and_garbage(void)
{
  start();
  uint8_t b[64]; proto_msg_t m;
  int n = frame(b, 0x12, 3, "\x2C\x01", 2);
  sim_uart_in(b, n - 3);                        /* yarım paket, sonra sessizlik */
  CHECK(receive_all(&m) == 0, "yarim paket kabul edildi");
  CHECK(proto_rejected() == 1, "atilan %u", proto_rejected());
  sim_uart_in((const uint8_t *)"\x01\x02hello\xFF", 8);
  sim_uart_in(b, n);
  CHECK(receive_all(&m) == 1 && m.type == 0x12 && m.data[0] == 0x2C, "copten sonra paket okunmadi");
}

static void transmit_queue(void)
{
  start();
  uint8_t d[32];
  for (int i = 0; i < 32; i++) d[i] = (uint8_t)i;
  for (int i = 0; i < 5; i++) proto_send(0x02, d, 32);
  proto_send(0x02, d, 33);                      /* fazla uzun: gönderilmez */
  for (int i = 0; i < 50; i++) { proto_poll(); sim_advance(1); }
  CHECK(n_sent == 5 * 38, "%d byte gitti", n_sent);
  for (int i = 0; i < 5; i++) CHECK(sent[i * 38] == 0xA5 && sent[i * 38 + 3] == i, "paket %d bozuk", i);
}

static void works_without_dma_interrupt(void)   /* CubeMX'te DMA kesmesi kapalı kalmışsa */
{
  start();
  W.uart_no_dma_irq = 1;
  uint8_t d[2] = { 1, 2 };
  for (int i = 0; i < 30; i++) { proto_send(0x01, d, 2); for (int k = 0; k < 10; k++) { proto_poll(); sim_advance(10); } }
  CHECK(n_sent == 30 * 8, "%d byte gitti", n_sent);
}

int main(void)
{
  puts("proto");
  RUN(crc_check_value); RUN(good_frames); RUN(every_corrupted_bit_is_rejected); RUN(truncated_and_garbage);
  RUN(transmit_queue); RUN(works_without_dma_interrupt);
  return total_failed;
}
#endif
