#ifndef TELEMETRY_H
#define TELEMETRY_H
#include "car.h"
#include <stddef.h>

#define LOG_ROWS 1802
#define SENSOR_PIXELS (160*30)
#define REQUEST_BYTES 160
#define REPLY_BYTES 464
#define LOG_INTERVAL 20u
typedef struct { uint16_t ticks; int16_t data[15]; } Sample;
/* Every row consumed by analyze(), at full horizontal resolution.
   The missing rows are never synthesized for on-board lane detection. */
typedef struct {
    uint8_t lines[SENSOR_PIXELS];
    uint32_t id;
    uint16_t width;
    Tracker before;
    Config cfg;
    int16_t error;
    uint8_t road, threshold;
    uint8_t markers[3*ROWS]; /* left, right, center at y=108,104,...,12 */
} Image;
typedef struct { Sample rows[LOG_ROWS]; Image stop; } FlightMemory;
typedef struct {
    uint32_t token, section_start;
    uint16_t sections;
    uint16_t count, digest;
    uint8_t active;
    Config used;
} LogBook;

typedef struct {
    Car now;
    Config cfg;
    LogBook log;
    unsigned sensor;
    uint32_t serial, camera_errors, fps, vision_us;
    uint8_t writable;
    Image *current;
    Tracker before;
    const uint8_t *pixels;
    const Lane *lane;
    unsigned width;
    const Config *view_cfg;
    uint32_t radio_session;
    const char *(*service)(const uint32_t *,int,uint32_t,char *,int *);
} Snapshot;

uint16_t crc16(const void *bytes, size_t n);
void record_tick(LogBook *book, FlightMemory *ram, const Car *car, const Config *cfg);
void photograph(Image *im, const uint8_t *gray, int w, const Tracker *before,
                const Lane *lane, const Config *cfg, uint32_t id);
int respond(const char *request, char *reply, const Snapshot *s, const FlightMemory *ram,
            int (*apply)(const Config *expected, const Config *replacement));
#endif
