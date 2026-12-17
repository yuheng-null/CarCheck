#ifndef CARCHECK_COACH_H
#define CARCHECK_COACH_H
#include "car.h"

/* Standalone drives still have the original 180 s limit. In supervised mode
   only an authenticated, live foreground process renews this local deadline. */
#define BEAT_TICKS (1250u/TICK_MS)
#define PRACTICE_MS 1200000u
enum { LAP_GEOMETRY=1, LAP_EDGE=2, LAP_QUALITY=4, LAP_PWM=8, LAP_FRAME=16,
       LAP_MIXED=32, LAP_GUIDANCE=64, LAP_SPEED=128 };

typedef struct {
    uint32_t duration, first_mm, second_mm;
    uint16_t speed, flags, error_p95, peak, weak_pm, rail_pm, edge_pm, max_age;
} Lap;

typedef struct {
    uint32_t elapsed, weak, edge, rail, guided, seen, start, first_mm;
    uint16_t bins[81], peak, max_age, flags;
} Survey;

enum { CHECKING, FASTER, AT_LIMIT, BUDGET, VARIABLE, NO_GAIN, MARGIN, DISQUALIFIED };
typedef struct {
    uint32_t session, beat, staged, began, last_gate, last_pass;
    uint32_t reference[2];
    uint16_t speed, ceiling, request, straight, missed, crossing, exit_ticks;
    uint16_t limit_s, proposal, best, base_p95;
    uint32_t previous_time, best_time;
    uint8_t verdict;
    uint8_t required, armed, driving, gates, laps, max_laps, confirmed, finishing;
    uint8_t stepped, synced;
    Config profile;
    Survey survey;
    Lap last;
} Coach;

void supervision_needed(Coach *g);
int coach_stage(Coach *g,const Car *c,const Config *cfg,uint32_t session,
                unsigned ceiling,unsigned laps,unsigned seconds);
enum { PANEL_IDLE, SCALE_OK, SCALE_FAIL, FLASH_OK, FLASH_FULL, FLASH_FOREIGN,
       FLASH_FAIL, ALIGN_OK, ALIGN_FAIL, VIEW_FAIL, SCALE_CANCEL };
enum { INSPECT, TO_LIFT, DO_ALIGN, TO_ROLL, TO_SAVE, TO_HOME, SET_VIEW,
       SET_WIRING, SET_PULSE, STAGE, HEARTBEAT, ADVANCE, HALT, SET_EXPOSURE, TO_ALIGN };

int coach_beat(Coach *g,const Car *c,uint32_t session);
int coach_next(Coach *g,const Car *c,uint32_t session,unsigned lap,unsigned speed);
void coach_before(Coach *g,Car *c);
void coach_after(Coach *g,Car *c,const Config *cfg);
#endif
