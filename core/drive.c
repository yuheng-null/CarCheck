#include "car.h"
#include "coach.h"
#include <stdlib.h>
#include <string.h>

/* TIM7 owns all motion state. Commands and new frames arrive between ticks. */
void car_init(Car *c, uint16_t cnt1, uint16_t cnt2)
{
    memset(c,0,sizeof(*c));
    c->yaw=INT16_MIN; /* missing, distinct from a stationary gyroscope */
    c->raw[0]=cnt1;
    c->raw[1]=cnt2;
}

void car_stop(Car *c, int reason)
{
    c->phase=(reason==NONE || reason==USER_STOP || reason==TRIAL_END || reason==REMOTE_STOP) ? PARK : FAULT;
    c->reason=(uint8_t)reason;
    c->base=0;
    c->ceiling=ranges[SPEED].hi*10;
    c->turn=0;
    c->slope_ready=0;
    c->cross_ticks=c->partial_ticks=c->weak_ticks=c->cross_counts=0;
    c->pending=0;
    c->half=0;
    memset(c->wheel,0,sizeof(c->wheel));
    if (reason==WRONG_SIGN || reason==STALLED || reason==OVERSPEED || reason==OTHER_WHEEL)
        c->verified=0;
}

static int ready(const Car *c)
{
    return c->good>=5 && c->road==TRACKING && c->quality>=55 &&
           abs(c->error)<=18 && (c->tick-c->frame_tick)<STALE_MS/TICK_MS;
}

int car_start(Car *c)
{
    if (c->phase!=PARK && c->phase!=FAULT) return 0;
    if (c->quiet<10) { car_stop(c,MOVING); return 0; }
    if (c->verified!=3 || !ready(c)) {
        car_stop(c,c->verified!=3 ? UNCHECKED : NOT_READY);
        return 0;
    }
    car_stop(c,NONE);
    c->phase=COUNTDOWN;
    c->start=c->tick;
    return 1;
}

int car_jog(Car *c, int side)
{
    if ((c->phase!=PARK && c->phase!=FAULT) || (unsigned)side>1) return 0;
    if (c->quiet<10) { car_stop(c,MOVING); return 0; }
    car_stop(c,NONE);
    c->phase=(uint8_t)(JOG_L+side);
    c->verified&=(uint8_t)~(1u<<side);
    c->jog_counts[0]=c->jog_counts[1]=0;
    c->start=c->tick;
    return 1;
}

void car_frame(Car *c, const Lane *lane, uint32_t id)
{
    if (c->frame_id==id) return;
    c->frame_id=id;
    c->frame_tick=c->tick;
    c->error=lane->error;
    c->near_error=lane->near_error;
    c->bend=lane->bend;
    c->quality=lane->quality;
    c->road=lane->state;
    c->guided=lane->guided;
    /* Sustained, paired edges on a curve can occupy fewer rows than a
       straight start grid. Keep the stricter threshold for arming. */
    if (lane->state==TRACKING && c->quality>=(c->phase==DRIVE ? 40 : 55)) {
        if (c->good<255) ++c->good;
    } else c->good=0;
    if (c->road==LOST && (c->phase==DRIVE || c->phase==COUNTDOWN))
        car_stop(c,NO_ROAD);
}

static int change(uint16_t a, uint16_t b)
{
    unsigned d=(uint16_t)(a-b);
    return (int)d-(d>32767u ? 65536 : 0);
}

static void steer(Car *c, const int16_t *v)
{
    if (c->road==CROSS) {
        c->turn=(int16_t)bounded(c->error*v[STEER_P],-140,140);
        c->slope_ready=0;
    } else if (!c->slope_ready || c->previous_frame!=c->frame_id) {
        int ticks=bounded((int)(c->tick-c->sample_tick),2,20);
        int d=c->slope_ready ? (c->error-c->last_error)*4/ticks : 0;
        int turn=c->error*v[STEER_P]+bounded(d*v[STEER_D],-150,150);
        if (c->road==PARTIAL && c->quality>=40 && c->bend>=16) {
            /* If the outside edge stays in view through a long arc,
               increase the correction gradually to recover the inside. */
            int gain=25+bounded((int)c->partial_ticks-100,0,100)/4;
            turn+=bounded(turn*gain/100,-2*gain,2*gain);
        }
        c->turn=(int16_t)bounded(turn,-780,780);
        c->last_error=c->error;
        c->previous_frame=c->frame_id;
        c->sample_tick=c->tick;
        c->slope_ready=1;
    }
    /* Base and goal have TWO fractional decimal digits. Interpolate in
       this unit all the way to the PI, including the inner wheel. */
    int amount=bounded(abs(c->turn)/4+c->bend*2,0,100);
    if (c->road==CROSS) amount=50;
    if (c->road==PARTIAL) amount=100;
    int speed=c->pace ? c->pace : v[SPEED];
    int want=speed*10*(10000-v[SLOW]*amount)/10000;
    /* Reserve steering authority. If a wheel runs out of PWM, lower the
       common speed target; creeping back up is slower than backing off. */
    int cap=v[LIMIT]-8;
    if (c->wheel[0].pwm>=cap || c->wheel[1].pwm>=cap)
        c->ceiling=(int16_t)bounded(c->base-20,100,c->ceiling);
    else if (c->ceiling<speed*10) ++c->ceiling;
    if (want>c->ceiling) want=c->ceiling;
    c->base=(int16_t)bounded(want,c->base-80,c->base+22);
    int delta=c->base*c->turn/1000;
    c->wheel[0].goal=(int16_t)(c->base+delta);
    c->wheel[1].goal=(int16_t)(c->base-delta);
}

static int velocity(Wheel *w, const int16_t *v, int side, int speed)
{
    int d=w->delta;
    if (d<0) w->reverse=(uint16_t)(w->reverse-d);
    else if (d>0) w->reverse=0;
    if (w->reverse>=4) return WRONG_SIGN;
    /* An inner wheel in a hairpin can have a nonzero goal below one
       count/sample. It must still move within a bounded interval. */
    if (!d && w->goal>0) ++w->stopped;
    else w->stopped=0;
    if (w->stopped>=(w->pwm>=45 ? 25 : 50)) return STALLED;
    if (d>12+speed*2/10) ++w->fast;
    else w->fast=0;
    if (w->fast>=4) return OVERSPEED;

    int measured=(w->filter+100*d)/2;
    w->filter=100*d;
    int err=w->goal-measured;
    int ff=v[BIAS_L+side]+(w->goal*v[FEED])/1000;
    int effort=ff+err*v[WHEEL_P]/100;
    /* Integral in milli-permille. Do not keep integrating into a rail. */
    int candidate=bounded(w->sum+v[WHEEL_I]*err,-300000,300000);
    int raw=effort+candidate/1000;
    if ((raw>0 || err>0) && (raw<v[LIMIT] || err<0)) w->sum=candidate;
    int pwm=bounded(raw,0,v[LIMIT]);
    w->pwm=(int16_t)bounded(pwm,0,w->pwm+30);
    return NONE;
}

void car_tick(Car *c, const Config *cfg, uint16_t cnt1, uint16_t cnt2)
{
    const int16_t *v=cfg->v;
    ++c->tick;
    uint32_t age=c->tick-c->start;
    if (c->tick-c->frame_tick>=STALE_MS/TICK_MS) {
        c->good=0;
        if (c->phase==DRIVE || c->phase==COUNTDOWN) car_stop(c,NO_FRAME);
    }
    if (c->phase==COUNTDOWN) {
        if (c->quiet<10) car_stop(c,MOVING);
        else if (!ready(c)) car_stop(c,NOT_READY);
        else if (age>=1000/TICK_MS) {
            c->phase=DRIVE;
            c->start=c->tick;
            c->half=0;
        }
    }
    if (c->phase==DRIVE) {
        if (age>=(c->pace ? PRACTICE_MS : LIMIT_MS)/TICK_MS) car_stop(c,TIMEOUT_STOP);
        else if (c->road==LOST) car_stop(c,NO_ROAD);
        else {
            /* Only sustained good tracking earns a fresh ambiguity budget. */
            if (c->good>=3) c->cross_ticks=c->partial_ticks=c->weak_ticks=c->cross_counts=0;
            else {
                if (c->road!=CROSS || !c->guided) ++c->weak_ticks;
                if (c->road==CROSS) {
                    ++c->cross_ticks;
                    if (!c->half)
                        c->cross_counts+=(unsigned)(abs(c->wheel[0].delta)+abs(c->wheel[1].delta));
                }
                if (c->road==PARTIAL) ++c->partial_ticks;
                /* Each short glimpse of both sides repays only its own
                   duration. The overall four-second limit still applies. */
                else if (c->good && c->partial_ticks) --c->partial_ticks;
            }
            /* Strong paired edges can span most of a slow crossing. Also
               bound elapsed time and total travel independent of evidence. */
            unsigned counts=v[COUNTS_M] ? (unsigned)v[COUNTS_M] : 4000u;
            if (c->cross_ticks>7000/TICK_MS || c->cross_counts>2u*counts ||
                (c->cross_ticks>4000/TICK_MS && c->weak_ticks>4000/TICK_MS)) car_stop(c,LONG_CROSS);
            else if (c->weak_ticks>4000/TICK_MS || c->partial_ticks>2200/TICK_MS ||
                     (c->road==PARTIAL && c->quality<40 && c->partial_ticks>450/TICK_MS))
                car_stop(c,NO_ROAD);
            else steer(c,v);
        }
    }
    if (c->phase==JOG_L || c->phase==JOG_R) {
        int side=c->phase-JOG_L;
        if (age>=250/TICK_MS) {
            int travel=c->jog_counts[side];
            car_stop(c,travel<0 ? WRONG_SIGN : (travel>=3 ? NONE : STALLED));
            if (travel>=3) c->pending=(uint8_t)(1u<<side);
        } else {
            c->wheel[side].pwm=(int16_t)bounded(v[PULSE],0,v[LIMIT]);
        }
    }
    c->half^=1;
    if (c->half) return;
    /* Keep sampling when parked so hand movement never winds up the PI. */
    uint16_t cnt[2]={cnt1,cnt2};
    if (c->quiet<255) ++c->quiet;
    for (int p=0; p<2; ++p) {
        int side=p^v[SWAP];
        int d=change(cnt[p],c->raw[p])*v[E1+p];
        c->raw[p]=cnt[p];
        if (d) c->quiet=0;
        if (abs(d)>250) {
            if (c->phase!=PARK && c->phase!=FAULT) car_stop(c,OVERSPEED);
            d=0;
        }
        c->wheel[side].delta=(int16_t)d;
        /* Keep the signed display total bounded even after weeks of use. */
        c->position[side]=bounded(c->position[side]+d,-2000000000,2000000000);
        if (c->phase==JOG_L || c->phase==JOG_R) {
            c->jog_counts[side]=(int16_t)(c->jog_counts[side]+d);
            if (side!=c->phase-JOG_L && abs(c->jog_counts[side])>=3) car_stop(c,OTHER_WHEEL);
            else if (c->jog_counts[side]<=-3) car_stop(c,WRONG_SIGN);
        }
        if (c->phase==DRIVE) {
            int reason=velocity(&c->wheel[side],v,side,c->pace ? c->pace : v[SPEED]);
            if (reason!=NONE) car_stop(c,reason);
        }
    }
}

int drive_pwm(const Car *c, const Config *cfg, int port)
{
    return c->wheel[port^cfg->v[SWAP]].pwm*cfg->v[M1+port];
}
