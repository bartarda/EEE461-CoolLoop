#ifndef PROTO_H
#define PROTO_H

#include "main.h"

/* Paket: 0xA5 | LEN | TYPE | SEQ | payload (LEN byte) | CRC düşük | CRC yüksek
   CRC-16/CCITT-FALSE (0x1021, başlangıç 0xFFFF), LEN'den payload sonuna kadar.
   Çok byte'lı sayılar little-endian. */
#define PROTO_MAX_PAYLOAD  32u

#define MSG_TELEMETRY      0x01      /* kart -> PC, 100 ms'de bir, 14 byte */
#define MSG_DIAG           0x02      /* kart -> PC, 1 s'de bir, 30 byte */
#define MSG_PROBE          0x03      /* kart -> PC, CMD_PROBE sonucu, 20 byte */
#define MSG_HEALTH         0x04      /* kart -> PC, 500 ms'de bir, 20 byte */
#define MSG_CURVE          0x05      /* kart -> PC, öğrenilen fan eğrisi, 2 parça (25 ve 26 byte) */
#define CMD_SET_MODE       0x10      /* u8: 0 = AUTO, 1 = MANUAL */
#define CMD_SET_RPM        0x11      /* u16: 500-1700 rpm (yalnız MANUAL) */
#define CMD_SET_TON        0x12      /* u16: 0.1 °C birimi, 250-400, 5'in katı */
#define CMD_SET_GAINS      0x13      /* u16 Kp x1000, u16 Ki x1000 */
#define CMD_TEST_HANG      0x14      /* watchdog testi: ana döngüyü kilitler */
#define CMD_OPEN_LOOP      0x15      /* u16: binde duty; 0xFFFF = PI'ye dön (yalnız MANUAL) */
#define CMD_PROBE          0x16      /* u8 süzgeç, u16 süre ms: A1'deki sinyali ölç */
#define CMD_LEARN          0x17      /* u8: 1 başlat, 0 durdur, 2 eğriyi gönder, 3 hazır tabloya dön */
#define CMD_AIRFLOW        0x18      /* u16 duty sınırı (binde), u16 akım sınırı (binde): Flash'a yazılır */
#define MSG_ACK            0x7F      /* kart -> PC: komut tipi, komut SEQ'i, sonuç */

#define ACK_OK             0
#define ACK_BAD_LENGTH     1
#define ACK_BAD_VALUE      2
#define ACK_BAD_STATE      3
#define ACK_UNKNOWN        4

typedef struct {
  uint8_t type, seq, len;
  uint8_t data[PROTO_MAX_PAYLOAD];
} proto_msg_t;

uint16_t proto_crc16(const uint8_t *p, uint32_t n);
void     proto_init(void);
void     proto_send(uint8_t type, const uint8_t *data, uint8_t len);
uint8_t  proto_receive(proto_msg_t *m);   /* CRC'si doğru yeni paket varsa 1 */
uint16_t proto_rejected(void);            /* atılan bozuk paket sayısı */
void     proto_poll(void);                /* ana döngüde: sıradaki paketi DMA ile gönder */

#endif
