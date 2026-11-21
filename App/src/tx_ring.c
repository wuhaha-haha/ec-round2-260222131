#include "tx_ring.h"

void tx_ring_init(tx_ring_t *r)
{
    r->head = 0;
    r->tail = 0;
    r->count = 0;
    r->dropped = 0;
}

uint16_t tx_ring_count(const tx_ring_t *r) { return r->count; }
uint32_t tx_ring_dropped(const tx_ring_t *r) { return r->dropped; }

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
