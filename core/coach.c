#include "coach.h"
#include <stdlib.h>
#include <string.h>

void supervision_needed(Coach *g)
{
    g->required=1;
    g->armed=0;
    g->request=g->proposal=0;
}

/* A reserve only. Physical centre-key release is the only path into WAIT. */
int coach_stage(Coach *g,const Car *c,const Config *cfg,uint32_t session,
                unsigned ceiling,unsigned laps,unsigned seconds)
{
    unsigned speed=(unsigned)cfg->v[SPEED], scale=(unsigned)cfg->v[COUNTS_M];
    /* Above the cold-start ceiling a previous same-boot result must have
       survived local review and SAVE. Any other parameter change cancels it. */
    int continuation=g->best==speed && !g->required && c->reason==TRIAL_END &&
        g->verdict>=AT_LIMIT && g->verdict<=MARGIN &&
        memcmp(&g->profile,cfg,sizeof(*cfg))==0;
    if (!session || c->verified!=3 || c->quiet<10 || !scale || cfg->v[TRACK]!=PVC ||
        (c->phase!=PARK && c->phase!=FAULT) || speed>ceiling || ceiling>600 ||
        ceiling*10000u>scale*850u || seconds<2 || seconds>PRACTICE_MS/1000u ||
        (speed*10000u>scale*350u && !continuation) ||
        (laps && (laps<2 || laps>24)) ||
        (!laps && (ceiling!=speed || seconds>180))) return 0;
    memset(g,0,sizeof(*g));
    g->session=session;
    g->profile=*cfg;
    g->required=g->armed=1;
    g->staged=g->beat=c->tick;
    g->speed=(uint16_t)speed;
    g->ceiling=(uint16_t)ceiling;
    g->max_laps=(uint8_t)laps;
    g->limit_s=(uint16_t)seconds;
    return 1;
}

int coach_beat(Coach *g,const Car *c,uint32_t session)
{
    if (g->session!=session || !g->armed || c->tick-g->beat>=BEAT_TICKS) return 0;
    g->beat=c->tick;
    return 1;
}

/* The host can request ONE positive step after a qualified pair of passages.
   A request cannot change gains, the predeclared ceiling or the deadline. */
int coach_next(Coach *g,const Car *c,uint32_t session,unsigned lap,unsigned speed)
{
    if (!g->driving || c->phase!=DRIVE || !g->armed || g->session!=session ||
        c->tick-g->beat>=BEAT_TICKS || lap!=g->laps || lap<2 ||
        g->last.flags || g->confirmed<2 || g->finishing || g->stepped ||
        c->tick-g->last_pass>4000u/TICK_MS || !g->max_laps) return 0;
    if (!speed) g->finishing=1; /* Stop at the next clean straight. */
    else {
        if (speed!=g->proposal || speed<=g->speed || speed>g->ceiling || speed*10u>g->speed*11u) return 0;
        g->request=(uint16_t)speed;
    }
    /* This explicit, authenticated approval is also a foreground heartbeat. */
    g->beat=c->tick;
    g->stepped=1;
    return 1;
}

void coach_before(Coach *g,Car *c)
{
    if (!g->required) return;
    if (g->armed && (c->tick-g->beat>=BEAT_TICKS ||
        (!g->driving && c->tick-g->staged>=90000u/TICK_MS))) {
        g->armed=0;
        if (c->phase==DRIVE || c->phase==COUNTDOWN) car_stop(c,BLE_LOST);
    }
    if (c->phase==COUNTDOWN || c->phase==DRIVE) {
        if (!g->armed) car_stop(c,NEED_ARM);
        else c->pace=g->speed;
    }
}

static uint32_t distance_mm(uint32_t sum,int scale)
{
    return (uint32_t)(((uint64_t)sum*500u)/(unsigned)scale);
}

static uint16_t ratio(uint32_t n,uint32_t total)
{
    return (uint16_t)(total ? (n*1000u+total/2)/total : 1000u);
}

static uint16_t next_speed(const Coach *g)
{
    unsigned next=g->speed+g->speed/10u;
    return (uint16_t)(next>g->ceiling ? g->ceiling : next);
}

/* The exact same proposal logic runs in the simulator and in TIM7. It never
   changes the setpoint on its own. A signed host approval is still required. */
static void evaluate(Coach *g,const Car *c)
{
    Lap *l=&g->last;
    g->proposal=0;
    g->verdict=CHECKING;
    if (l->flags&~LAP_MIXED) {
        g->verdict=DISQUALIFIED;
        g->finishing=1;
        return;
    }
    if (g->confirmed>=2) {
        uint32_t a=l->duration,b=g->previous_time,mean=(a+b)/2;
        if ((a>b ? a-b : b-a)*100 > 4*mean) g->verdict=VARIABLE;
        else if (g->best && g->speed!=g->best && mean*100>g->best_time*98)
            g->verdict=NO_GAIN;
        else if (g->best && l->error_p95>g->base_p95+4) g->verdict=MARGIN;
        else {
            if (!g->best) g->base_p95=l->error_p95;
            g->best=g->speed;
            g->profile.v[SPEED]=(int16_t)g->best;
            g->best_time=mean;
            uint32_t remaining=g->limit_s*(1000u/TICK_MS)-(c->tick-g->began);
            uint16_t next=next_speed(g);
            if (next<=g->speed) g->verdict=AT_LIMIT;
            else if (g->laps+3>g->max_laps || remaining<mean*3+1000u) g->verdict=BUDGET;
            else {
                g->verdict=FASTER;
                g->proposal=next;
            }
        }
        if (!g->proposal) g->finishing=1;
    }
    g->previous_time=l->duration;
}

static void split(Coach *g,const Car *c,uint32_t delta)
{
    Survey *w=&g->survey;
    Lap *lap=&g->last;
    lap->duration=c->tick-w->start;
    lap->first_mm=w->first_mm;
    lap->second_mm=delta;
    lap->speed=g->speed;
    lap->flags=w->flags;
    lap->peak=w->peak;
    lap->max_age=w->max_age;
    lap->rail_pm=ratio(w->rail,w->elapsed);
    lap->weak_pm=ratio(w->weak,w->elapsed);
    lap->edge_pm=ratio(w->edge,w->elapsed);
    uint32_t sum=0;
    for (int i=0;i<=80;++i) {
        sum+=w->bins[i];
        if (sum*100>=w->seen*95) { lap->error_p95=(uint16_t)i; break; }
    }
    /* This course has a short loop around the crossing and a much longer
       outside return. Seeing only one passage per lap would otherwise
       produce two equal-length halves and a believable but false split. */
    uint32_t shorter=w->first_mm<delta ? w->first_mm : delta;
    if (lap->duration<8000u/TICK_MS || w->first_mm+delta<7000 || w->first_mm+delta>55000 ||
        shorter*3>w->first_mm+delta) lap->flags|=LAP_GEOMETRY;
    if (!w->seen || lap->error_p95>24 || lap->peak>52 || lap->edge_pm>35)
        lap->flags|=LAP_EDGE;
    if (lap->weak_pm>55) lap->flags|=LAP_QUALITY;
    if (lap->rail_pm>30) lap->flags|=LAP_PWM;
    if (lap->max_age>=80) lap->flags|=LAP_FRAME;
    if (w->guided<8) lap->flags|=LAP_GUIDANCE;
    ++g->laps;
    g->last_pass=c->tick;
    g->stepped=0;
    g->confirmed=lap->flags?0:(uint8_t)(g->confirmed+1);
    evaluate(g,c);
    if (g->laps>=g->max_laps) g->finishing=1;
    memset(w,0,sizeof(*w));
    w->start=c->tick;
}

static void gate(Coach *g,Car *c,uint32_t pos,uint32_t delta)
{
    if (g->synced && delta<1600) return; /* Retrigger on one broad joint. */
    g->last_gate=pos;
    g->request=g->proposal=0;
    ++g->gates;
    Survey *w=&g->survey;
    if (!g->synced) {
        g->synced=1;
        memset(w,0,sizeof(*w));
        w->start=c->tick;
        return;
    }
    unsigned part=g->gates&1u;
    uint32_t expected=g->reference[part];
    if (!expected) g->reference[part]=delta;
    else if (delta*100<expected*93 || delta*100>expected*107) {
        w->flags|=LAP_GEOMETRY;
        car_stop(c,GATE_ERROR);
        return;
    }
    if (part==0) {
        w->first_mm=delta;
        /* A slow radio can miss the short straight before the tight loop.
           Discard the old command at the gate. Only a matching second exit
           can reopen the offer; the PC must approve again. A speed change
           clears confirmed, so there is never a second step in one lap. */
        if (expected && g->stepped && g->confirmed>=2 && g->verdict==FASTER &&
            !g->finishing && !w->flags && !g->missed) {
            g->last_pass=c->tick;
            g->stepped=0;
            g->proposal=next_speed(g);
        }
    } else split(g,c,delta);
}

static void survey(Coach *g,Car *c,const Config *cfg)
{
    Survey *w=&g->survey;
    int err=bounded(abs(c->error),0,80);
    int rail=cfg->v[LIMIT]-8;
    uint32_t age=(c->tick-c->frame_tick)*TICK_MS;
    ++w->elapsed;
    if (age>w->max_age) w->max_age=(uint16_t)age;
    if (c->wheel[0].pwm>=rail || c->wheel[1].pwm>=rail) ++w->rail;
    if (c->road==CROSS) {
        if (c->guided) ++w->guided;
    } else {
        if (c->quality<45 || c->road==PARTIAL) ++w->weak;
        if (err>w->peak) w->peak=(uint16_t)err;
        ++w->bins[err];
        ++w->seen;
        if (abs(c->near_error)*100>cfg->v[WIDTH_N]*24) ++w->edge;
    }

    /* It is a camera proxy, not a measurement under the tyre. Keep the
       independent lost-frame, sign, jam and lane checks in car_tick. */
    int danger=c->road!=CROSS && (err>=45 || abs(c->near_error)*100>cfg->v[WIDTH_N]*35 ||
                 (c->road==PARTIAL && c->quality<40) || abs(c->turn)>=620);
    if (danger) ++g->missed;
    else if (g->missed) --g->missed;
    if (g->missed>=100u/TICK_MS) {
        car_stop(c,EDGE_RISK);
        return;
    }
    if (!g->max_laps) return; /* Timed probes share the same local edge stop. */
    if (g->missed>=50u/TICK_MS && g->speed>cfg->v[SPEED] && !g->finishing) {
        g->speed=(uint16_t)cfg->v[SPEED];
        g->request=0;
        g->finishing=1;
        w->flags|=LAP_EDGE;
        g->verdict=DISQUALIFIED;
        g->last_pass=c->tick;
    }
    if (c->road==TRACKING && c->quality>=65 && err<=9 && c->bend<=14 &&
        abs(c->turn)<=115 && age<65 && !g->missed) {
        if (g->straight<1000) ++g->straight;
    } else g->straight=0;

    /* Reject a course that cannot be recognised, including lost gates.
       position is sampled by the 10 ms encoder loop, not integrated on the PC. */
    uint32_t pos=(uint32_t)c->position[0]+(uint32_t)c->position[1];
    uint32_t travelled=pos-g->last_gate;
    unsigned scale=(unsigned)cfg->v[COUNTS_M];
    if ((int32_t)travelled<0) travelled=0;
    uint32_t expected=g->synced ? g->reference[(g->gates+1)&1] : 0;
    if (travelled>84u*scale || (expected && (uint64_t)travelled*500u>(uint64_t)expected*scale*112/100) ||
        c->tick-w->start>300000u/TICK_MS) {
        car_stop(c,GATE_ERROR);
        return;
    }
    if (c->road==CROSS) {
        ++g->crossing;
        g->exit_ticks=0;
    } else if (g->crossing && ++g->exit_ticks>=120u/TICK_MS) {
        if (g->crossing>=100u/TICK_MS && c->road==TRACKING && c->good>=3)
            gate(g,c,pos,distance_mm(travelled,(int)scale));
        g->crossing=g->exit_ticks=0;
    }
    if (c->phase==DRIVE && g->finishing &&
        (g->straight>=140u/TICK_MS || c->tick-g->last_pass>6000u/TICK_MS))
        car_stop(c,TRIAL_END);
    if (!g->request && c->tick-g->last_pass>4000u/TICK_MS) g->proposal=0;
    if (g->request) {
        if (c->tick-g->last_pass>12000u/TICK_MS) g->request=g->proposal=0;
        else if (!g->finishing && g->straight>=140u/TICK_MS) {
            g->speed=g->request;
            g->proposal=g->request=g->confirmed=0;
            w->flags|=LAP_MIXED;
        }
    }
}

void coach_after(Coach *g,Car *c,const Config *cfg)
{
    if (c->phase==DRIVE && g->armed) {
        if (!g->driving) {
            g->driving=1;
            g->began=g->survey.start=c->tick;
            g->last_gate=(uint32_t)c->position[0]+(uint32_t)c->position[1];
        }
        if (c->tick-g->began>=g->limit_s*(1000u/TICK_MS))
            car_stop(c,g->max_laps?TIMEOUT_STOP:TRIAL_END);
        else survey(g,c,cfg);
    }
    if (c->phase!=DRIVE && c->phase!=COUNTDOWN && (g->driving || c->pace)) {
        g->armed=g->driving=0;
        g->request=g->proposal=0;
        c->pace=0;
    }
}
