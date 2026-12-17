#ifndef CARCHECK_BLE_H
#define CARCHECK_BLE_H
#include "telemetry.h"

/* Only the host holding the matching local key can use the signed extension.
   Plain CC1 remains readable. A CRC is never a grant to change the car. */
typedef struct {
    uint8_t key[32], session[32];
    uint32_t epoch, high, last;
    char boot[33];
    uint8_t enabled;
} Radio;

void keyed_digest(uint8_t digest[32], const uint8_t key[32], const void *bytes, size_t n);
void radio_init(Radio *r, const uint8_t key[32], const uint32_t seed[4]);
int radio_request(Radio *r, char *line, char *reply, Snapshot *s, const FlightMemory *mem,
                  int (*apply)(const Config *,const Config *));
#endif
