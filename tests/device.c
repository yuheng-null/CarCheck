/* Virtual UART peer for the PC tests. The transport is a pipe; all control,
   serialization, snapshots, log checksums and write parsing are production C. */
#include "telemetry.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <io.h>
#include <fcntl.h>
#endif

static FlightMemory ram;
static Image image;
static Snapshot s;
static Lane lane;
static Tracker history;
static Config view;
static uint8_t gray[160*120];
static unsigned left, right;

static int update(const Config *old, const Config *next)
{
    if (!s.writable || memcmp(&s.cfg,old,sizeof(Config))) return 0;
    s.cfg=*next;
    return 1;
}

static void capture(void)
{
    s.before=history;
    view=s.cfg;
    analyze(&history,&s.cfg,gray,(int)s.width,&lane);
    car_frame(&s.now,&lane,s.now.frame_id+1);
}

static void step(void)
{
    if (!(s.now.tick%4)) capture();
    if (s.now.phase==DRIVE) { left+=3; right+=3; }
    car_tick(&s.now,&s.cfg,(uint16_t)left,(uint16_t)right);
    record_tick(&s.log,&ram,&s.now,&s.cfg);
}

static void initialize(unsigned sensor)
{
    s.sensor=sensor;
    s.serial=0x123ab;
    s.fps=50;
    s.vision_us=243;
    s.width=sensor==5640 ? 160 : 120;
    for (int y=0;y<120;++y) {
        int span=(62+56*(y-36)/64)*(int)s.width/160;
        int first=((int)s.width-span)/2+5;
        for (int x=0;x<(int)s.width;++x)
            gray[y*s.width+x]=(uint8_t)((x>=first && x<first+span?205:37)+y%5);
    }
    defaults(&s.cfg);
    car_init(&s.now,0,0);
    s.current=&image; s.pixels=gray; s.lane=&lane; s.view_cfg=&view;
    for (int i=0;i<32;i++) step();
    s.now.verified=3;
    if (!car_start(&s.now)) exit(3);
    for (int i=0;i<475;i++) step();
    if (s.now.phase!=DRIVE) exit(4);
    car_stop(&s.now,USER_STOP);
    step();
    photograph(&ram.stop,gray,(int)s.width,&s.before,&lane,&view,s.log.token);
    s.writable=1;
}

int main(int argc,char **argv)
{
    char line[REQUEST_BYTES+1], answer[REPLY_BYTES];
#ifdef _WIN32
    _setmode(_fileno(stdin),_O_BINARY);
    _setmode(_fileno(stdout),_O_BINARY);
#endif
    initialize(argc>1 ? (unsigned)atoi(argv[1]) : 5640);
    while (fgets(line,sizeof(line),stdin)) {
        line[strcspn(line,"\n")]=0;
        for (int i=0;i<8;i++) step();
        int n=respond(line,answer,&s,&ram,update);
        if (n>0) fwrite(answer,1,(size_t)n,stdout);
        else putchar('\n'); /* test harness signal for discarded frame */
        fflush(stdout);
    }
    return 0;
}
