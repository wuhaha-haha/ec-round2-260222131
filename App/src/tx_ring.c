#include "tx_ring.h"

/* 用途：清空发送环形缓冲 */
void tx_ring_init(tx_ring_t *r)
{
    r->head = 0;
    r->tail = 0;
    r->count = 0;
    r->dropped = 0;
}

/* 用途：查询队列里还有多少字节 */
uint16_t tx_ring_count(const tx_ring_t *r) { return r->count; }
/* 用途：查询累计丢弃了多少字节 */
uint32_t tx_ring_dropped(const tx_ring_t *r) { return r->dropped; }

/* 用途：入队；满了丢最旧，绝不阻塞调用者 */
bool tx_ring_push(tx_ring_t *r, const uint8_t *data, uint16_t len)
{
    bool lost = false;

    for (uint16_t i = 0; i < len; i++) {
        if (r->count == TX_RING_SIZE) {          /* 满 -> 丢最旧的一个字节 */
            r->tail = (uint16_t)((r->tail + 1u) % TX_RING_SIZE);
            r->count--;
            r->dropped++;
            lost = true;
        }
        r->buf[r->head] = data[i];
        r->head = (uint16_t)((r->head + 1u) % TX_RING_SIZE);
        r->count++;
    }
    return !lost;
}

/* 用途：取出最多 max 字节 */
uint16_t tx_ring_pop(tx_ring_t *r, uint8_t *out, uint16_t max)
{
    uint16_t n = 0;
    while (n < max && r->count > 0u) {
        out[n++] = r->buf[r->tail];
        r->tail = (uint16_t)((r->tail + 1u) % TX_RING_SIZE);
        r->count--;
    }
    return n;
}
