#ifndef OMNI_LINK_H
#define OMNI_LINK_H
#include "radio.h"
#define LINK_BYTES 48
#define LINK_PERIOD_MS 150u
#define LINK_RESPONSE_MS 135u
typedef struct {
    uint8_t key[16];
    uint32_t pair_id, challenge, issued_ms;
    uint64_t boot;
    bool awaiting;
} link_t;
uint64_t link_tag(const uint8_t key[16], const uint8_t *message, unsigned length);
void link_beacon(link_t *l, uint32_t now, const radio_status_t *s, uint8_t out[LINK_BYTES]);
bool link_accept(link_t *l, uint32_t now, const uint8_t frame[LINK_BYTES], radio_command_t *out);
#endif
