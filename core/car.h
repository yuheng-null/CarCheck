#ifndef CAR_H
#define CAR_H

#include <stdint.h>

#define TICK_MS 5
#define FRAME_ROWS 120
#define ROWS 25
#define SCAN_Y(i) (108 - 4 * (i))
#define LIMIT_MS 180000u
#define STALE_MS 100u
#define TUNE_COUNT 9
#define CAR_VERSION 1

/* All settings are signed integers, in the order used by the serial link.
   Wheel speeds are expressed in encoder counts per 10 ms, not RPM. */
enum {
    SPEED, STEER_P, STEER_D, SLOW, WHEEL_P, WHEEL_I, FEED, BIAS_L, BIAS_R,
    LIMIT, TRACK, OFFSET, WIDTH_N, WIDTH_F, MIRROR, FLIP, SWAP, M1, M2, E1, E2,
    PULSE, EXPOSURE, CONTRAST, COUNTS_M, SETTING_COUNT
};
enum { PVC, WHITE_TAPE, BLACK_TAPE };
typedef struct { const char *label; int16_t lo, hi, step, initial; } Range;
typedef struct { int16_t v[SETTING_COUNT]; } Config;
extern const Range ranges[SETTING_COUNT];
void defaults(Config *cfg);
int config_valid(const Config *cfg);
int learn_distance(Config *cfg, int32_t left, int32_t right);
unsigned exposure_lines(unsigned ms, unsigned hts, unsigned sclk_hz);
int bounded(int x, int lo, int hi);

enum { LOST, TRACKING, CROSS, PARTIAL };
typedef struct {
    int16_t left[FRAME_ROWS], right[FRAME_ROWS], mid[FRAME_ROWS];
    int16_t error, near_error, far_error, bend;
    uint8_t state, quality, threshold, contrast, rows, wide, span_n, span_f, guided;
} Lane;
typedef struct {
    int16_t seed;
    uint8_t trusted, crossing;
} Tracker;

/* Top row is distant. Output errors use a 160-pixel reference image.
   A positive error always requests a right turn. */
void analyze(Tracker *history, const Config *cfg, const uint8_t *gray, int width, Lane *lane);
int learn_width(Config *cfg, const Lane *lane, int width, const uint8_t *gray);

enum { PARK, COUNTDOWN, DRIVE, JOG_L, JOG_R, FAULT };
enum { NONE, USER_STOP, NO_FRAME, NO_ROAD, WRONG_SIGN, STALLED, OVERSPEED,
       LONG_CROSS, TIMEOUT_STOP, NOT_READY, UNCHECKED, BAD_TICK, CABLE, MOVING, OTHER_WHEEL,
       BLE_LOST, TRIAL_END, REMOTE_STOP, NEED_ARM, GATE_ERROR, EDGE_RISK };
typedef struct {
    int32_t sum, filter;
    int16_t goal, delta, pwm;
    uint16_t stopped, reverse, fast;
} Wheel;

typedef struct {
    Wheel wheel[2];
    uint32_t tick, start, frame_tick, frame_id, previous_frame, sample_tick;
    uint16_t raw[2], cross_ticks, partial_ticks, weak_ticks;
    uint32_t cross_counts;
    int32_t position[2];
    int16_t jog_counts[2];
    int16_t error, last_error, turn, bend, base, yaw, ceiling, near_error;
    uint16_t pace; /* Supervised training override. Zero in ordinary drives. */
    uint8_t phase, reason, road, good, quality, slope_ready, half, verified, pending, quiet, guided;
} Car;

void car_init(Car *car, uint16_t cnt1, uint16_t cnt2);
void car_stop(Car *car, int reason);
int car_start(Car *car);
int car_jog(Car *car, int side);
void car_frame(Car *car, const Lane *lane, uint32_t id);
void car_tick(Car *car, const Config *cfg, uint16_t cnt1, uint16_t cnt2);
int drive_pwm(const Car *car, const Config *cfg, int port);
const char *road_name(int road);
const char *reason_name(int reason);

#endif
