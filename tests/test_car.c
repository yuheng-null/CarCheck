#include "car.h"
#include "coach.h"
#include "panel.h"
#include "journal.h"
#include "telemetry.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(test) do { ++checks; if (!(test)) { \
 fprintf(stderr,"%s:%d: %s\n",__FILE__,__LINE__,#test); exit(1); } } while (0)
static int checks;
static Config cfg;
static Car c;
static Lane lane;
static Tracker h;
static Panel p;
static uint8_t im[120][160];
static uint16_t cnt[2];
static int serial;
static FlightMemory mem;
static LogBook book;

static void restart(void)
{
    defaults(&cfg);
    memset(&p,0,sizeof p);
    memset(&h,0,sizeof h);
    memset(&book,0,sizeof book);
    cnt[0]=cnt[1]=0;
    car_init(&c,0,0);
}

static void paint(int w,int offset,int track,int crossing)
{
    uint8_t *f=im[0];
    int black=track==BLACK_TAPE;
    for (int y=0;y<120;y++) {
        int span=(track==PVC ? (62+56*(y-36)/64)*w/160 : 6);
        int x0=w/2+offset-span/2;
        for (int x=0;x<w;x++) {
            int on=(x>=x0 && x<x0+span) || (crossing && y>58 && y<84);
            f[y*w+x]=(uint8_t)((on!=black?195:40)+(x*17+y*7)%13);
        }
    }
    analyze(&h,&cfg,f,w,&lane);
}

static void good(int error)
{
    lane.guided=0; lane.error=(int16_t)error; lane.state=TRACKING; lane.quality=90; lane.bend=0;
    car_frame(&c,&lane,(uint32_t)++serial);
}

static void step(int key,int dl,int dr)
{
    cnt[0]=(uint16_t)(cnt[0]+dl);
    cnt[1]=(uint16_t)(cnt[1]+dr);
    panel_tick(&p,&c,key);
    car_tick(&c,&cfg,cnt[0],cnt[1]);
    record_tick(&book,&mem,&c,&cfg);
}

static void hold(int key, int ticks)
{
    for (int i=0;i<ticks;i++) {
        if (!(i%4)) good(0);
        step(key,0,0);
    }
}

static void armed(void)
{
    restart();
    hold(KEY_NONE,24);
    c.verified=3;
    CHECK(car_start(&c));
    hold(KEY_NONE,200);
    CHECK(c.phase==DRIVE);
}

static void test_vision(void)
{
    restart();
    for (int mode=PVC;mode<=BLACK_TAPE;mode++) {
        cfg.v[TRACK]=(int16_t)mode;
        for (int w=120;w<=160;w+=40) {
            memset(&h,0,sizeof h);
            paint(w,0,mode,0);
            CHECK(lane.state==TRACKING && abs(lane.error)<=1 && lane.quality>=90);
            if (mode==PVC) {
                CHECK(learn_width(&cfg,&lane,w,im[0]));
                CHECK(abs(cfg.v[WIDTH_N]-118)<=2 && abs(cfg.v[WIDTH_F]-62)<=2);
            }
            paint(w,8,mode,0);
            CHECK(lane.error>=7);
            paint(w,-8,mode,0);
            CHECK(lane.error<=-7);
            paint(w,0,mode,1);
            CHECK(lane.state==CROSS && lane.error==0);
            CHECK(!learn_width(&cfg,&lane,w,im[0]));
            paint(w,0,mode,0);
            CHECK(lane.state==TRACKING && lane.error==0);
            memset(im,0,sizeof im);
            analyze(&h,&cfg,im[0],w,&lane);
            CHECK(lane.state==LOST);
            memset(im,255,sizeof im);
            analyze(&h,&cfg,im[0],w,&lane);
            CHECK(lane.state==LOST);
            for (int j=0;j<120*w;j++) ((uint8_t *)im)[j]=(uint8_t)(90+rand()%16);
            analyze(&h,&cfg,im[0],w,&lane);
            CHECK(lane.state==LOST);
        }
    }
    defaults(&cfg);
    paint(160,28,PVC,0);
    CHECK(lane.state!=LOST && lane.error>10 && !learn_width(&cfg,&lane,160,im[0]));
    paint(160,0,PVC,0);
    memset(&im[70][0],4,160);
    analyze(&h,&cfg,im[0],160,&lane);
    CHECK(lane.state==TRACKING);
    /* A far strip can be a glimpse of the road behind a bend. */
    paint(160,0,PVC,0);
    for (int y=48;y<=60;y+=4) memset(im[y],205,160);
    analyze(&h,&cfg,im[0],160,&lane);
    CHECK(lane.wide==4 && lane.state==TRACKING);
    /* Three lit rows alone do not turn a normal road into a junction.
       A confirmed crossing stays continuous until the last wide row. */
    paint(160,0,PVC,0);
    for (int y=64;y<=72;y+=4) memset(im[y],205,160);
    analyze(&h,&cfg,im[0],160,&lane);
    CHECK(lane.wide==3 && lane.state==TRACKING);
    memset(im[76],205,160);
    analyze(&h,&cfg,im[0],160,&lane);
    CHECK(lane.wide==4 && lane.state==TRACKING);
    memset(im[80],205,160);
    analyze(&h,&cfg,im[0],160,&lane);
    CHECK(lane.state==CROSS);
    for (int y=64;y<=76;y+=4) memcpy(im[y],im[y-1],160);
    analyze(&h,&cfg,im[0],160,&lane);
    CHECK(lane.wide==1 && lane.state==CROSS);
    paint(160,0,PVC,0);
    CHECK(lane.state==TRACKING);
    cfg.v[TRACK]=BLACK_TAPE;
    paint(160,0,PVC,0);
    CHECK(lane.state==LOST);
}

static void test_controls(void)
{
    restart();
    hold(CENTER,250); hold(KEY_NONE,30);
    CHECK(c.phase==PARK);
    CHECK(!car_start(&c) && c.reason==UNCHECKED);
    hold(DOWN,8); hold(KEY_NONE,8);
    CHECK(p.page==LIFT);
    hold(LEFT,80);
    CHECK(c.phase==JOG_L && drive_pwm(&c,&cfg,0)==100 && !drive_pwm(&c,&cfg,1));
    for (int i=0;i<130;i++) step(LEFT,i<40,0);
    CHECK(c.verified==0 && c.pending==1 && c.phase==PARK && !drive_pwm(&c,&cfg,0));
    hold(KEY_NONE,12); hold(CENTER,8); hold(KEY_NONE,12);
    CHECK(c.verified==1 && !c.pending);
    hold(KEY_NONE,12);
    hold(RIGHT,80);
    step(KEY_NONE,0,0);
    CHECK(c.phase==PARK && c.verified==1 && !drive_pwm(&c,&cfg,1));
    hold(KEY_NONE,12); hold(RIGHT,80);
    for (int i=0;i<50;i++) step(RIGHT,0,1);
    CHECK(c.verified==1 && c.pending==2);
    hold(KEY_NONE,24); hold(CENTER,8); hold(KEY_NONE,12);
    CHECK(c.verified==3);
    hold(KEY_NONE,12); hold(UP,8); hold(KEY_NONE,24);
    CHECK(p.page==HOME);
    hold(CENTER,140); hold(KEY_NONE,12);
    CHECK(c.phase==COUNTDOWN && !drive_pwm(&c,&cfg,1));
    hold(DOWN,1);
    CHECK(c.phase==PARK && c.reason==USER_STOP);
    hold(CENTER,200); hold(KEY_NONE,50);
    CHECK(c.phase==PARK);
    hold(CENTER,130); hold(KEY_NONE,210);
    CHECK(c.phase==DRIVE);
    step(CENTER,0,0);
    CHECK(c.phase==PARK && c.reason==USER_STOP && c.wheel[0].pwm==0);
    CHECK(!book.active && book.count==2 && mem.rows[1].data[1]==USER_STOP);
}

static void test_distance(void)
{
    restart(); hold(KEY_NONE,24); p.page=ROLL;
    hold(CENTER,8); hold(KEY_NONE,10);
    CHECK(!p.rolling && p.action==ROLL_LOCKED);
    p.action=IDLE; c.verified=3;
    hold(CENTER,8); hold(KEY_NONE,10);
    CHECK(p.rolling && c.phase==PARK);
    for (int i=0;i<400;i++) step(KEY_NONE,7,7);
    hold(KEY_NONE,24); hold(CENTER,8); hold(KEY_NONE,10);
    CHECK(!p.rolling && p.action==SET_SCALE);
    CHECK(learn_distance(&cfg,c.position[0],c.position[1]));
    CHECK(cfg.v[COUNTS_M]==2800 && cfg.v[SPEED]==70);
    CHECK(!learn_distance(&cfg,2600,3100));
    CHECK(!learn_distance(&cfg,24001,24001));
    CHECK(!learn_distance(&cfg,799,799));
    CHECK(!learn_distance(&cfg,-2000,2090));
    CHECK(cfg.v[COUNTS_M]==2800 && cfg.v[SPEED]==70);
    CHECK(learn_distance(&cfg,780,820) && cfg.v[SPEED]==20);
    CHECK(learn_distance(&cfg,24000,24000) && cfg.v[SPEED]==600);
    CHECK(cfg.v[WHEEL_P]==1 && cfg.v[WHEEL_I]==2 && cfg.v[FEED]==12);
    CHECK(learn_distance(&cfg,8000,8000) && cfg.v[WHEEL_P]==4 && cfg.v[WHEEL_I]==5 && cfg.v[FEED]==35);
    CHECK(learn_distance(&cfg,8000,8000) && cfg.v[WHEEL_P]==4 && cfg.v[WHEEL_I]==5 && cfg.v[FEED]==35);
    CHECK(learn_distance(&cfg,2500,2500) && cfg.v[WHEEL_P]==7 && cfg.v[WHEEL_I]==9 && cfg.v[FEED]==70);
    cfg.v[WHEEL_I]=8;
    CHECK(learn_distance(&cfg,8000,8000) && cfg.v[WHEEL_P]==7 && cfg.v[WHEEL_I]==8 && cfg.v[FEED]==70);
    cfg.v[COUNTS_M]=799;
    CHECK(!config_valid(&cfg));
    defaults(&cfg); p.action=IDLE;
    hold(CENTER,8); hold(KEY_NONE,10);
    step(UP,0,0);
    CHECK(!p.rolling && p.action==ROLL_ABORTED && !drive_pwm(&c,&cfg,0));
    p.action=IDLE; hold(KEY_NONE,30);
    hold(CENTER,8); hold(KEY_NONE,6100);
    CHECK(!p.rolling && p.action==ROLL_ABORTED && c.phase==PARK);
}

static void test_speed(void)
{
    armed();
    for (int i=0;i<22;i++) {
        good(13); step(KEY_NONE,2,2);
        CHECK(c.wheel[0].pwm>=0 && c.wheel[0].pwm<=cfg.v[LIMIT]);
    }
    CHECK(c.wheel[0].goal>c.wheel[1].goal && c.turn>0);
    good(-13); step(KEY_NONE,2,2);
    CHECK(c.wheel[0].goal<c.wheel[1].goal && c.turn<0);
    lane.state=CROSS; lane.error=0;
    car_frame(&c,&lane,(uint32_t)++serial);
    step(KEY_NONE,2,2);
    CHECK(c.turn==0 && c.wheel[0].goal==c.wheel[1].goal);
    lane.state=LOST; car_frame(&c,&lane,(uint32_t)++serial);
    CHECK(c.phase==FAULT && c.reason==NO_ROAD && c.wheel[1].sum==0);
    hold(KEY_NONE,50);
    CHECK(c.phase==FAULT && !c.wheel[0].pwm);

    armed();
    good(0);
    for (int i=0;i<19;i++) { car_frame(&c,&lane,(uint32_t)serial); step(KEY_NONE,0,0); }
    CHECK(c.phase==DRIVE);
    step(KEY_NONE,0,0);
    CHECK(c.phase==FAULT && c.reason==NO_FRAME && !c.wheel[0].pwm);
    armed();
    hold(KEY_NONE,100);
    CHECK(c.reason==STALLED && c.verified==0);
    armed();
    for (int i=0;i<10;i++) step(KEY_NONE,1,-1);
    CHECK(c.reason==WRONG_SIGN && c.phase==FAULT && !drive_pwm(&c,&cfg,0));
    armed();
    for (int i=0;i<12;i++) step(KEY_NONE,25,25);
    CHECK(c.reason==OVERSPEED);
    armed();
    for (int i=0;i<805;i++) {
        lane.state=CROSS; car_frame(&c,&lane,(uint32_t)++serial);
        step(KEY_NONE,2,2);
    }
    CHECK(c.reason==LONG_CROSS);
    armed(); lane.guided=1;
    for (int i=0;i<1402;i++) {
        lane.state=CROSS; car_frame(&c,&lane,(uint32_t)++serial);
        step(KEY_NONE,1,1);
        if (i==900) CHECK(c.phase==DRIVE);
    }
    CHECK(c.reason==LONG_CROSS);
    armed(); cfg.v[COUNTS_M]=1800;
    for (int i=0;i<410;i++) {
        lane.guided=1; lane.state=CROSS; car_frame(&c,&lane,(uint32_t)++serial);
        step(KEY_NONE,5,5);
    }
    CHECK(c.reason==LONG_CROSS);
    armed(); lane.quality=39;
    for (int i=0;i<92;i++) {
        lane.state=PARTIAL; car_frame(&c,&lane,(uint32_t)++serial); step(KEY_NONE,1,1);
    }
    CHECK(c.reason==NO_ROAD);
    armed(); lane.quality=50;
    for (int i=0;i<442;i++) {
        lane.state=PARTIAL; car_frame(&c,&lane,(uint32_t)++serial); step(KEY_NONE,1,1);
        if (i==100) CHECK(c.phase==DRIVE);
    }
    CHECK(c.reason==NO_ROAD);
    armed(); cfg.v[SPEED]=230; cfg.v[LIMIT]=150;
    for (int i=0;i<120;i++) { good(3); step(KEY_NONE,2,1); }
    CHECK(c.phase==DRIVE && c.ceiling<2300 && c.base<=c.ceiling);
    CHECK(c.wheel[0].pwm<=150 && c.wheel[1].pwm<=150);
    armed();
    for (int i=0;i<850;i++) {
        lane.state=i%8<4?CROSS:PARTIAL;
        car_frame(&c,&lane,(uint32_t)++serial);
        step(KEY_NONE,1,1);
    }
    CHECK(c.reason==NO_ROAD && c.phase==FAULT);
    armed(); cfg.v[SPEED]=20; cfg.v[SLOW]=75; cfg.v[STEER_P]=30;
    for (int i=0;i<80;i++) { good(45); step(KEY_NONE,1,0); }
    CHECK(c.reason==STALLED && !drive_pwm(&c,&cfg,1));
    restart(); hold(KEY_NONE,24);
    CHECK(car_jog(&c,0));
    for (int i=0;i<6;i++) step(LEFT,-1,0);
    CHECK(c.reason==WRONG_SIGN && !c.verified && !c.pending && !drive_pwm(&c,&cfg,0));
    CHECK(!car_jog(&c,1) && c.reason==MOVING);
    hold(KEY_NONE,24); CHECK(car_jog(&c,1));
    for (int i=0;i<6;i++) step(RIGHT,1,0);
    CHECK(c.reason==OTHER_WHEEL && !c.pending && !drive_pwm(&c,&cfg,1));
    restart();
    car_init(&c,65533,1); cnt[0]=65533;cnt[1]=1;
    step(KEY_NONE,3,-2); step(KEY_NONE,5,-3);
    CHECK(c.position[0]==8 && c.position[1]==-5);
    cfg.v[SWAP]=1; cfg.v[M1]=-1; cfg.v[E2]=-1;
    step(KEY_NONE,1,-3); step(KEY_NONE,1,-3);
    CHECK(c.wheel[0].delta==6 && c.wheel[1].delta==2);
    c.wheel[0].pwm=112; c.wheel[1].pwm=87;
    CHECK(drive_pwm(&c,&cfg,0)==-87 && drive_pwm(&c,&cfg,1)==112);
    restart();
    c.tick=UINT32_MAX-80;
    hold(KEY_NONE,30); c.verified=3;
    CHECK(car_start(&c)); hold(KEY_NONE,200);
    CHECK(c.phase==DRIVE);
}

static Slot slots[4];
static int power;
static int write_test(const uint32_t *dest, uint32_t word)
{
    if (!power--) return 0;
    *(uint32_t *)dest &= word;
    return 1;
}

static void test_storage(void)
{
    Config got;
    for (int cutoff=0;cutoff<16;cutoff++) {
        memset(slots,255,sizeof(slots));
        CHECK(!restore_settings(slots,4,5640,&cfg));
        power=16;
        cfg.v[COUNTS_M]=3160;
        cfg.v[SPEED]=80;
        CHECK(store_settings(slots,4,5640,&cfg,write_test)==SAVED);
        power=cutoff;
        cfg.v[SPEED]=140;
        CHECK(store_settings(slots,4,5640,&cfg,write_test)==IO_ERROR);
        CHECK(restore_settings(slots,4,5640,&got) && got.v[SPEED]==80 && got.v[COUNTS_M]==3160);
        power=16;
        CHECK(store_settings(slots,4,5640,&cfg,write_test)==SAVED);
        CHECK(restore_settings(slots,4,5640,&got) && got.v[SPEED]==140);
        CHECK(!restore_settings(slots,4,7670,&got));
    }
    slots[2].word[2]^=0x1000;
    CHECK(restore_settings(slots,4,5640,&got) && got.v[SPEED]==80 && got.v[COUNTS_M]==3160);
    slots[3].word[2]=3;
    CHECK(store_settings(slots,4,5640,&cfg,write_test)==FOREIGN);
    CHECK(crc16("123456789",9)==0x29b1);
    for (unsigned ms=1;ms<=16;ms++) {
        unsigned n=exposure_lines(ms,1528,82666667);
        CHECK(n>0 && n<=898);
        int actual=(int)(((uint64_t)n*1528000000u+41333333u)/82666667u);
        CHECK(abs(actual-(int)ms*1000)<=10);
    }
    CHECK(exposure_lines(5,1528,82666667)==271);
    CHECK(exposure_lines(10,1528,82666667)==541);
    CHECK(exposure_lines(7,0,82666667)==0);
}

/* Feed synthetic passages and clocks directly to the timing policy.
   The full camera-to-motor path is exercised separately in training.py. */
static Coach g;

static void reserve(void)
{
    restart();
    CHECK(learn_distance(&cfg,4000,4000));
    c.quiet=20;
    c.verified=3;
    c.road=TRACKING;
    c.quality=80;
    c.good=8;
    CHECK(coach_stage(&g,&c,&cfg,77,160,11,1200));
    CHECK(c.phase==PARK);
    CHECK(car_start(&c));
    c.phase=DRIVE;
    coach_before(&g,&c);
    coach_after(&g,&c,&cfg);
}

static void passage(unsigned mm, unsigned ticks)
{
    c.tick+=ticks;
    c.frame_tick=c.tick;
    g.beat=c.tick;
    c.position[0]+=(int32_t)(4*mm);
    c.position[1]=c.position[0];
    g.crossing=24;
    g.exit_ticks=23;
    g.survey.guided=100;
    g.straight=0;
    coach_after(&g,&c,&cfg);
}

static void qualify(void)
{
    reserve();
    passage(6300,5000);
    passage(3200,3200);
    passage(21000,20300);
    CHECK(!g.proposal && !g.best && g.laps==1);
    CHECK(!coach_next(&g,&c,77,1,110));
    passage(3200,3200);
    passage(21000,20300);
    CHECK(g.best==100 && g.laps==2 && g.proposal==110 && g.verdict==FASTER);
}

static void training(void)
{
    restart();
    Coach no={0};
    CHECK(!coach_stage(&no,&c,&cfg,1,100,10,800));
    reserve();
    CHECK(!coach_beat(&g,&c,76));
    c.tick+=BEAT_TICKS;
    coach_before(&g,&c);
    CHECK(c.reason==BLE_LOST && !g.armed && !coach_beat(&g,&c,77));
    qualify();
    CHECK(!coach_next(&g,&c,78,2,110) && !coach_next(&g,&c,77,2,111));
    CHECK(coach_next(&g,&c,77,2,110) && !coach_next(&g,&c,77,2,110));
    CHECK(g.request==110 && g.speed==100);
    c.bend=30;
    for (int k=0;k<32;++k) coach_after(&g,&c,&cfg);
    CHECK(g.speed==100);
    c.bend=0;
    for (int k=0;k<28;++k) coach_after(&g,&c,&cfg);
    CHECK(g.speed==110 && g.survey.flags==LAP_MIXED);
    passage(3200,3200); passage(21000,20300);
    CHECK(!g.confirmed && !g.finishing);
    for (int k=0;k<2;++k) {
        passage(3200,3200); passage(21000,20300);
    }
    CHECK(g.finishing && g.verdict==NO_GAIN && g.best==100);
    qualify();
    CHECK(coach_next(&g,&c,77,2,110));
    c.tick+=12005/TICK_MS;
    g.beat=c.frame_tick=c.tick;
    coach_after(&g,&c,&cfg);
    CHECK(!g.proposal && !g.request && g.speed==100);
    CHECK(!coach_next(&g,&c,77,2,110));
    passage(3200,1000);
    CHECK(g.proposal==110 && !g.request && g.gates==6);
    for (int k=0;k<35;++k) coach_after(&g,&c,&cfg);
    CHECK(g.speed==100 && !g.request);
    CHECK(coach_next(&g,&c,77,2,110) && !coach_next(&g,&c,77,2,110));
    coach_after(&g,&c,&cfg);
    CHECK(g.speed==110 && g.survey.flags==LAP_MIXED && !g.confirmed);
    passage(21000,20300);
    CHECK(!g.proposal && !g.request && g.last.flags==LAP_MIXED);
    qualify();
    CHECK(coach_next(&g,&c,77,2,110));
    passage(3900,3200);
    CHECK(c.reason==GATE_ERROR && !g.request && !g.proposal && g.speed==100);
    qualify();
    c.reason=TRIAL_END; c.phase=PARK;
    g.best=150; g.verdict=BUDGET;
    g.profile.v[SPEED]=cfg.v[SPEED]=150;
    CHECK(!coach_stage(&g,&c,&cfg,77,200,11,1200));
    g.required=0;
    cfg.v[STEER_P]++;
    CHECK(!coach_stage(&g,&c,&cfg,77,200,11,1200));
    cfg.v[STEER_P]--;
    CHECK(coach_stage(&g,&c,&cfg,77,200,11,1200));
    qualify();
    passage(3900,3200);
    CHECK(c.reason==GATE_ERROR && !g.armed);
    reserve();
    passage(6300,5000); passage(20000,18000); passage(20000,18000);
    CHECK(g.verdict==DISQUALIFIED && !g.best && g.last.flags==LAP_GEOMETRY);
    reserve();
    c.error=46;
    for (int k=0;k<20;++k) coach_after(&g,&c,&cfg);
    CHECK(c.reason==EDGE_RISK && !g.armed);
    reserve();
    g.max_laps=0;
    c.error=48;
    for (int k=0;k<20;++k) coach_after(&g,&c,&cfg);
    CHECK(c.reason==EDGE_RISK && !g.armed);
    reserve();
    record_tick(&book,&mem,&c,&cfg);
    c.tick+=20;
    record_tick(&book,&mem,&c,&cfg);
    c.tick+=2;
    c.pace=110;
    record_tick(&book,&mem,&c,&cfg);
    CHECK(book.sections==2 && book.count==1 && book.used.v[SPEED]==110 && !mem.rows[0].ticks);
    c.tick+=36000;
    record_tick(&book,&mem,&c,&cfg);
    CHECK(book.sections==3 && book.count==1 && !mem.rows[0].ticks);
    ++c.tick;
    car_stop(&c,TRIAL_END);
    record_tick(&book,&mem,&c,&cfg);
    CHECK(!book.active && book.count==2 && mem.rows[1].ticks==1);
}

int main(void)
{
    test_vision();test_controls();test_distance();test_speed();test_storage();training();
    printf("host assertions: %d passed\n",checks);
    return 0;
}
