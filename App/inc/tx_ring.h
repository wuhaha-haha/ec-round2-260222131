#ifndef TX_RING_H
#define TX_RING_H

#include <stdint.h>
#include <stdbool.h>

#ifndef TX_RING_SIZE
#define TX_RING_SIZE 512u
#endif

/* 发送环形缓冲：满了丢最旧的字节，永不阻塞控制节拍（T5a 的硬要求） */
typedef struct {
    uint8_t  buf[TX_RING_SIZE];
    uint16_t head;      /* 写入位置 */
    uint16_t tail;      /* 读出位置 */
    uint16_t count;
    uint32_t dropped;   /* 累计丢弃字节数，答辩时可以直接拿出来说 */
} tx_ring_t;

void     tx_ring_init(tx_ring_t *r);
bool     tx_ring_push(tx_ring_t *r, const uint8_t *data, uint16_t len);  /* false = 被挤掉过旧数据 */
uint16_t tx_ring_pop(tx_ring_t *r, uint8_t *out, uint16_t max);
uint16_t tx_ring_count(const tx_ring_t *r);
uint32_t tx_ring_dropped(const tx_ring_t *r);

#endif /* TX_RING_H */
