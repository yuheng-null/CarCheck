/* A host shim. The camera estimator and both servo loops are production C. */
#include "car.h"
#include <string.h>

static Config config;
static Car car;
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
    car_tick(&car,&config,(uint16_t)left,(uint16_t)right);
    int result[]={car.phase,car.reason,car.road,car.error,car.turn,
                  car.wheel[0].goal,car.wheel[1].goal,car.wheel[0].delta,car.wheel[1].delta,
                  drive_pwm(&car,&config,0),drive_pwm(&car,&config,1),
                  car.quality,lane.wide,lane.rows,lane.near_error,lane.far_error,lane.contrast,
                  lane.threshold,previous.seed,previous.trusted,previous.crossing,lane.guided,
                  car.partial_ticks,car.weak_ticks,car.ceiling};
    memcpy(data,result,sizeof(result));
}
