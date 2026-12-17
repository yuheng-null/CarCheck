/* A host shim. The camera estimator and both servo loops are production C. */
#include "car.h"
#include "coach.h"
#include <string.h>

static Config config;
static Car car;
static Coach practice;
static Tracker tracker, previous;
static Lane lane;
static uint32_t frame;

void reset_car(int speed,int steer,int derivative,int slow,int near_width,int far_width)
{
    defaults(&config);
    config.v[SPEED]=(int16_t)speed;
    config.v[STEER_P]=(int16_t)steer;
    config.v[STEER_D]=(int16_t)derivative;
    config.v[SLOW]=(int16_t)slow;
    config.v[WIDTH_N]=(int16_t)near_width;
    config.v[WIDTH_F]=(int16_t)far_width;
    car_init(&car,0,0);
    memset(&practice,0,sizeof(practice));
    memset(&lane,0,sizeof(lane));
    memset(&previous,0,sizeof(previous));
    car.verified=3; /* simulated plant is wired with positive encoder polarity */
    memset(&tracker,0,sizeof(tracker));
    frame=0;
}

void camera(const uint8_t *image, int w)
{
    previous=tracker;
    analyze(&tracker,&config,image,w,&lane);
    car_frame(&car,&lane,++frame);
}

/* Learn perspective from a centred straight before entering the course. */
int align_camera(const uint8_t *image, int w)
{
    Tracker fresh={0};
    Lane view;
    analyze(&fresh,&config,image,w,&view);
    if (!learn_width(&config,&view,w,image)) return 0;
    return config.v[WIDTH_N]*256+config.v[WIDTH_F];
}

int roll_metre(int counts)
{
    return learn_distance(&config,counts,counts) ? config.v[SPEED] : 0;
}

/* Same edit a driver can make on LINK after ROLL. */
int set_speed(int speed)
{
    if (speed<ranges[SPEED].lo || speed>ranges[SPEED].hi) return 0;
    config.v[SPEED]=(int16_t)speed;
    return speed;
}

int launch(void) { return car_start(&car); }

void sample(int left, int right, int *data)
{
    coach_before(&practice,&car);
    car_tick(&car,&config,(uint16_t)left,(uint16_t)right);
    coach_after(&practice,&car,&config);
    int result[]={car.phase,car.reason,car.road,car.error,car.turn,
                  car.wheel[0].goal,car.wheel[1].goal,car.wheel[0].delta,car.wheel[1].delta,
                  drive_pwm(&car,&config,0),drive_pwm(&car,&config,1),
                  car.quality,lane.wide,lane.rows,lane.near_error,lane.far_error,lane.contrast,
                  lane.threshold,previous.seed,previous.trusted,previous.crossing,lane.guided,
                  car.partial_ticks,car.weak_ticks,car.ceiling};
    memcpy(data,result,sizeof(result));
}

/* Simulation seam. Never linked into an STM32 image. The host deliberately
   has no interface for providing a lane centre, crossing flag or lap time. */
int stage(int cap,int laps,int seconds)
{
    return coach_stage(&practice,&car,&config,1,(unsigned)cap,(unsigned)laps,(unsigned)seconds);
}

int heartbeat(void) { return coach_beat(&practice,&car,1); }
int approve(int lap,int next) { return coach_next(&practice,&car,1,(unsigned)lap,(unsigned)next); }
void halt(void) { car_stop(&car,REMOTE_STOP); }

void report(int *data)
{
    const Coach *g=&practice;
    const Lap *l=&g->last;
    int result[]={g->armed,g->driving,g->gates,g->laps,g->speed,g->request,g->finishing,
                  g->confirmed,l->speed,(int)l->duration,(int)l->first_mm,(int)l->second_mm,
                  l->flags,l->error_p95,l->peak,l->weak_pm,l->rail_pm,l->edge_pm,l->max_age,
                  g->proposal,g->best,(int)g->best_time,g->verdict,g->missed,
                  (int)(car.tick-car.frame_tick)*TICK_MS};
    memcpy(data,result,sizeof(result));
}

#ifdef __wasm__
/* A local comparison can carry over the recorded PI and calibrated
   perspective. Do not import electrical polarity into an ideal plant. */
int profile(int p, int i, int feed, int left, int right, int limit, int offset, int contrast)
{
    Config next=config;
    const int fields[]={WHEEL_P,WHEEL_I,FEED,BIAS_L,BIAS_R,LIMIT,OFFSET,CONTRAST};
    const int values[]={p,i,feed,left,right,limit,offset,contrast};
    for (unsigned j=0; j<sizeof(fields)/sizeof(fields[0]); j++) {
        int k=fields[j];
        if (values[j]<ranges[k].lo || values[j]>ranges[k].hi) return 0;
        next.v[k]=(int16_t)values[j];
    }
    if (!config_valid(&next)) return 0;
    config=next;
    return 1;
}

static uint8_t gray[160*120];
enum { MOTION_FIELDS=25, TRAINING_FIELDS=25, MARKERS=MOTION_FIELDS+TRAINING_FIELDS };
static int values[MARKERS+3*ROWS];
uint8_t *image_ptr(void) { return gray; }
int *data_ptr(void) { return values; }
void see(void)
{
    camera(gray,160);
    for (int i=0;i<ROWS;++i) {
        int y=SCAN_Y(i);
        values[MARKERS+3*i]=lane.left[y];
        values[MARKERS+1+3*i]=lane.right[y];
        values[MARKERS+2+3*i]=lane.mid[y];
    }
}

void step(int left,int right)
{
    sample(left,right,values);
    report(values+MOTION_FIELDS);
}
#endif
