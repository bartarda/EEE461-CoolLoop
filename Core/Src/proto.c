#include "proto.h"
#include "usart.h"

#define SOF            0xA5
#define TX_SLOTS       16u          /* bekleyen paket sayısı (2'nin kuvveti) */
#define TX_TIMEOUT_MS  50u
#define RX_SIZE        128u         /* 2'nin kuvveti */
#define RX_GAP_MS      50u          /* yarım kalan paket bu süre sonra atılır */

/* ---- Gönderme: paketler sıraya girer, DMA sırayla yollar ---- */
static uint8_t  tx_buf[TX_SLOTS][PROTO_MAX_PAYLOAD + 6u];
static uint8_t  tx_len[TX_SLOTS];
static uint8_t  tx_head, tx_tail, tx_seq;
static volatile uint8_t tx_busy;
static uint32_t tx_start_ms;
static uint8_t  use_dma;

/* ---- Alma: kesme her byte'ı halka tampona koyar ---- */
static uint8_t  rx_byte;
static volatile uint8_t rx_ring[RX_SIZE];
static volatile uint8_t rx_head;
static uint8_t  rx_tail;

/* ---- Paket çözücü ---- */
static uint8_t  frame[PROTO_MAX_PAYLOAD + 5u];   /* LEN'den CRC'ye kadar */
static uint8_t  pos;                             /* 0 = SOF bekleniyor */
static uint32_t last_rx_ms;
static uint16_t rejected;                        /* CRC'si ya da boyu bozuk paketler */

uint16_t proto_crc16(const uint8_t *p, uint32_t n)
{
  uint16_t crc = 0xFFFF;
  while (n--) {
    crc ^= (uint16_t)(*p++ << 8);
    for (int i = 0; i < 8; i++)
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

void proto_init(void)
{
  use_dma = (huart2.hdmatx != NULL);             /* DMA ayarlı değilse bekleyerek gönder */
  HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
}

void proto_send(uint8_t type, const uint8_t *data, uint8_t len)
{
  uint8_t next = (uint8_t)((tx_head + 1u) % TX_SLOTS);
  if (len > PROTO_MAX_PAYLOAD || next == tx_tail) return;      /* sıra dolu: paketi at */

  uint8_t *b = tx_buf[tx_head];
  b[0] = SOF; b[1] = len; b[2] = type; b[3] = tx_seq++;
  for (uint8_t i = 0; i < len; i++) b[4 + i] = data[i];
  uint16_t crc = proto_crc16(&b[1], len + 3u);
  b[4 + len] = (uint8_t)crc;
  b[5 + len] = (uint8_t)(crc >> 8);
  tx_len[tx_head] = (uint8_t)(len + 6u);
  tx_head = next;
}

void proto_poll(void)
{
  /* Alma bir hatadan sonra durduysa yeniden başlat */
  if (huart2.RxState == HAL_UART_STATE_READY) HAL_UART_Receive_IT(&huart2, &rx_byte, 1);

  if (tx_busy) {
    if (HAL_GetTick() - tx_start_ms < TX_TIMEOUT_MS) return;
    HAL_UART_AbortTransmit(&huart2);             /* DMA kesmesi gelmedi: DMA'sız devam et */
    use_dma = 0;
    tx_busy = 0;
  }
  if (tx_tail == tx_head) return;

  static uint8_t out[PROTO_MAX_PAYLOAD + 6u];    /* DMA okurken değişmesin */
  uint8_t n = tx_len[tx_tail];
  for (uint8_t i = 0; i < n; i++) out[i] = tx_buf[tx_tail][i];
  tx_tail = (uint8_t)((tx_tail + 1u) % TX_SLOTS);

  if (use_dma) {
    tx_start_ms = HAL_GetTick();
    tx_busy = 1;
    if (HAL_UART_Transmit_DMA(&huart2, out, n) == HAL_OK) return;
    tx_busy = 0;
  }
  HAL_UART_Transmit(&huart2, out, n, 20);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2) tx_busy = 0;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART2) return;
  uint8_t next = (uint8_t)((rx_head + 1u) % RX_SIZE);
  if (next != rx_tail) { rx_ring[rx_head] = rx_byte; rx_head = next; }
  HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
}

uint8_t proto_receive(proto_msg_t *m)
{
  if (pos && HAL_GetTick() - last_rx_ms > RX_GAP_MS) { pos = 0; rejected++; }   /* yarım kaldı */

  while (rx_tail != rx_head) {
    uint8_t c = rx_ring[rx_tail];
    rx_tail = (uint8_t)((rx_tail + 1u) % RX_SIZE);
    last_rx_ms = HAL_GetTick();

    if (pos == 0) { if (c == SOF) pos = 1; continue; }
    if (pos == 1 && c > PROTO_MAX_PAYLOAD) { rejected++; pos = (c == SOF); continue; }
    frame[pos - 1] = c;
    pos++;
    uint8_t len = frame[0];
    if (pos < len + 6u) continue;

    pos = 0;
    uint16_t crc = (uint16_t)(frame[len + 3] | (frame[len + 4] << 8));
    if (crc != proto_crc16(frame, len + 3u)) { rejected++; continue; }   /* yok say, PC tekrar yollar */
    m->len = len; m->type = frame[1]; m->seq = frame[2];
    for (uint8_t i = 0; i < len; i++) m->data[i] = frame[3 + i];
    return 1;
  }
  return 0;
}

uint16_t proto_rejected(void) { return rejected; }
