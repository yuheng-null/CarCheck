#include "board.h"
#include "bmi160.h"
#include "delay.h"
#include "encoder.h"
#include "journal.h"
#include "lcd_fonts.h"
#include "motor.h"
#include <stdio.h>
#include <string.h>

#if CAMERA_FRAME_HEIGHT!=120 || (CAMERA_FRAME_WIDTH!=120 && CAMERA_FRAME_WIDTH!=160)
#error Check scan line calibration for this sensor
#endif

/* CCM is CPU-only. No DCMI or SPI DMA vector points into this section. */
#if defined(__CC_ARM)
__attribute__((section(".ccm"),zero_init))
#else
__attribute__((section(".ccm")))
#endif
FlightMemory memory;
static Car car;
static Config cfg;
static Panel keys;
static LogBook book;
static Lane lane;
static Tracker tracker, before;
static Config view_cfg;
static Image current;
static uint32_t identity;
static uint8_t imu, camera_uncertain;
static const char *notice;
static uint32_t clear_at;
static uint32_t fps, vision_us;
static uint8_t *const pixels=&camera_frame_buffer[0][0];

static int parked(void)
{
    return car.phase==PARK || car.phase==FAULT;
}

static int tuning(void)
{
    return keys.page==LINK && parked();
}

void snapshot(Snapshot *out)
{
    __disable_irq();
    out->now=car;
    out->cfg=cfg;
    out->log=book;
    out->writable=(uint8_t)tuning();
    __enable_irq();
    out->serial=identity;
    out->camera_errors=camera_capture_errors;
    out->fps=fps;
    out->vision_us=vision_us;
    out->sensor=SENSOR_ID;
    out->current=&current;
    out->before=before;
    out->pixels=camera_uncertain?NULL:pixels;
    out->width=CAMERA_FRAME_WIDTH;
    out->lane=&lane;
    out->view_cfg=&view_cfg;
}

static void freeze_stop(void)
{
    /* The last analyzed CPU frame is stable until the next camera poll.
       No DMA or ISR writes pixels. The stop image survives later tuning. */
    __disable_irq();
    uint32_t id=book.token;
    int done=car.phase!=DRIVE && car.frame_id && id && id!=memory.stop.id;
    __enable_irq();
    if (done) photograph(&memory.stop,pixels,CAMERA_FRAME_WIDTH,&before,&lane,&view_cfg,id);
}

int apply_tune(const Config *old,const Config *next)
{
    __disable_irq();
    int ok=tuning() && memcmp(old,&cfg,sizeof(cfg))==0;
    if (ok) cfg=*next;
    __enable_irq();
    return ok;
}

void TIM7_IRQHandler(void)
{
    static uint32_t last_cycles;
    TIM7->SR=0;
    uint32_t cycles=DWT->CYCCNT;
    if (!parked() && (uint32_t)(cycles-last_cycles)>SystemCoreClock/125u) {
        car_stop(&car,BAD_TICK);
        keys.block=1;
    }
    last_cycles=cycles;
    panel_tick(&keys,&car,raw_key());
    car_tick(&car,&cfg,(uint16_t)TIM5->CNT,(uint16_t)TIM1->CNT);
    if (keys.rolling && keys.page==ROLL && parked()) {
        Motor_Coast(MOTOR_1);
        Motor_Coast(MOTOR_2);
    } else {
        Motor_SetDuty(MOTOR_1,drive_pwm(&car,&cfg,0));
        Motor_SetDuty(MOTOR_2,drive_pwm(&car,&cfg,1));
    }
    record_tick(&book,&memory,&car,&cfg);
}

static void message(const char *s)
{
    notice=s;
    clear_at=car.tick+400;
}

static void new_view(void)
{
    memset(&tracker,0,sizeof(tracker));
    __disable_irq();
    /* Invalidate the last frame as well. ALIGN and CC1 must wait for
       pixels processed with the new orientation, contrast or exposure. */
    car.good=car.quality=0;
    car.frame_id=0;
    car.road=LOST;
    __enable_irq();
}

static int exposure(int ms)
{
#if CAM_SENSOR == CAM_SENSOR_OV5640
    /* Only entered at boot or with the car parked on the exposure page. */
    if (Camera_StopCaptureForSensorUpdate()!=STATUS_OK) return 0;
    if (ov5640_set_exposure_time(1000u*(uint32_t)ms)) return 0;
    for (int attempt=0; attempt<2; ++attempt) {
        ov5640_exposure_state state;
        if (attempt) Delay_ms(22);
        if (CAM_ReadExposureState(&state)!=STATUS_OK) continue;
        unsigned lines=exposure_lines((unsigned)ms,state.hts,CAM_SENSOR_SCLK_NOM_HZ);
        if ((state.manual_flags&1) && lines && state.vts>=lines+CAM_SENSOR_EXPOSURE_MARGIN
            && state.exposure_x16==16u*lines && ov5640_get_exposure_lines()==lines) return 1;
    }
    return 0;
#else
    (void)ms;
    return 0;
#endif
}

static void set_field(int field, int amount)
{
    Config next=cfg;
    const Range *r=&ranges[field];
    next.v[field]=(int16_t)bounded(next.v[field]+amount*r->step,r->lo,r->hi);
    if (!config_valid(&next)) { message("CHECK NEAR/FAR WIDTH"); return; }
    if (field==EXPOSURE) {
#if CAM_SENSOR == CAM_SENSOR_OV7670
        message("ONLY FOR OV5640");
        return;
#else
        if (!exposure(next.v[field])) {
            /* A partial SCCB transaction could have left mixed registers. */
            camera_uncertain=(uint8_t)!exposure(cfg.v[field]);
            new_view();
            message("EXPOSURE NOT SET");
            return;
        }
        camera_uncertain=0;
#endif
    }
    __disable_irq();
    cfg=next;
    if (field>=SWAP && field<=E2) {
        cfg.v[COUNTS_M]=0;
        car.verified=car.pending=0;
        car.position[0]=car.position[1]=0;
    }
    __enable_irq();
    if ((field>=TRACK && field<=FLIP) || field==EXPOSURE || field==CONTRAST) new_view();
    notice=NULL;
}

void operate_panel(void)
{
    /* An action freezes the menu until the foreground acknowledges it.
       Starting, braking and limiting jog duration never wait for the UI. */
    __disable_irq();
    Panel p=keys;
    __enable_irq();
    if (!p.action) return;
    switch (p.action) {
        case ZERO_TOTALS:
            __disable_irq();
            car.position[0]=car.position[1]=0;
            __enable_irq();
            message("COUNTERS ZEROED");
            break;
        case CALIBRATE: {
            Config next=cfg;
            if (!camera_uncertain && car.frame_id && car.tick-car.frame_tick<STALE_MS/TICK_MS &&
                learn_width(&next,&lane,CAMERA_FRAME_WIDTH,pixels)) {
                __disable_irq();
                cfg=next;
                __enable_irq();
                new_view();
                message("WIDTH OK - USE SAVE");
            } else message("SHOW BOTH EDGES");
            break;
        }
        case ROLL_LOCKED: message("TEST BOTH, STOP WHEELS"); break;
        case ROLL_ABORTED: message("ROLL CANCELLED"); break;
        case SET_SCALE: {
            Config next=cfg;
            __disable_irq();
            int32_t l=car.position[0], r=car.position[1];
            __enable_irq();
            if (learn_distance(&next,l,r)) {
                int adjusted=next.v[WHEEL_P]!=cfg.v[WHEEL_P] || next.v[WHEEL_I]!=cfg.v[WHEEL_I]
                             || next.v[FEED]!=cfg.v[FEED];
                __disable_irq();
                cfg=next;
                __enable_irq();
                message(adjusted?"250 mm/s + PI/FF - USE SAVE":"250 mm/s SET - USE SAVE");
            } else message("CHECK COUNTS - RETRY 1m");
            break;
        }
        case WRITE_FLASH: {
            static const char *const result[]={"SAVED","FULL","SECTOR IN USE","FLASH ERROR"};
            message(result[save_board(&cfg)]);
            break;
        }
        case GO_HOME: notice=NULL; break;
        case NEW_VALUE: set_field(p.field,p.direction); break;
        case SHORT_PRESS: message("HOLD CENTER LONGER"); break;
        default: break;
    }
    __disable_irq();
    keys.action=IDLE;
    __enable_irq();
}

static void orient(void)
{
    /* Transform the completed CPU frame only, never a DMA target. */
    int w=CAMERA_FRAME_WIDTH;
    if (cfg.v[FLIP]) {
        for (int y=0; y<FRAME_ROWS/2; ++y) {
            uint8_t *a=pixels+y*w, *b=pixels+(119-y)*w;
            for (int x=0; x<w; ++x) {
                uint8_t temp=a[x]; a[x]=b[x]; b[x]=temp;
            }
        }
    }
    if (cfg.v[MIRROR]) {
        for (int y=0; y<FRAME_ROWS; ++y) {
            uint8_t *a=pixels+y*w;
            for (int x=0; x<w/2; ++x) {
                uint8_t temp=a[x]; a[x]=a[w-1-x]; a[w-1-x]=temp;
            }
        }
    }
}

static void text(unsigned x,unsigned y,unsigned color,const char *s,int width)
{
    char line[31];
    int i=0;
    while (i<width && s[i]) { line[i]=s[i]; ++i; }
    while (i<width) line[i++]=' ';
    line[i]=0;
    LCD_SetColor(color);
    LCD_DisplayString((uint16_t)x,(uint16_t)y,line);
}

static void paint(void)
{
    static const char *const states[]={"STOP","WAIT","RUN","TEST L","TEST R","FAULT"};
    static const char *const tracks[]={"PVC","TAPE W","TAPE B"};
    static const char *const pages[]={"1 DRIVE","2 LIFT","3 ALIGN","4 LINK","5 SAVE","6 ROLL"};
    Car c;
    Panel p;
    char line[48];
    __disable_irq();
    c=car; p=keys;
    __enable_irq();
    LCD_SetAsciiFont(&ASCII_Font16);
    LCD_SetBackColor(LCD_BLACK);
    text(164,0,c.phase==DRIVE?LCD_GREEN:LCD_YELLOW,states[c.phase],9);
    if (c.phase==DRIVE) {
        snprintf(line,sizeof(line),"%lus",(unsigned long)((c.tick-c.start)/200));
        text(164,16,LCD_WHITE,line,9);
        text(164,32,LCD_CYAN,road_name(c.road),9);
        text(164,48,LCD_YELLOW,"IMG HELD",9);
        snprintf(line,sizeof(line),"T%+d",c.turn);
        text(164,64,LCD_WHITE,line,9);
        snprintf(line,sizeof(line),"L%d R%d",c.wheel[0].delta,c.wheel[1].delta);
        text(0,140,LCD_WHITE,line,30);
        text(0,224,LCD_YELLOW,"RUN - ANY KEY STOP",30);
        return;
    }
    if (c.phase==JOG_L || c.phase==JOG_R) return;
    if (!camera_uncertain && c.frame_id && c.tick-c.frame_tick<20) {
        LCD_DisplayGray8Lines(0,0,CAMERA_FRAME_WIDTH,120,pixels,lane.left,lane.right,lane.mid,
                             0xf800,0x07e0,0xffe0,1);
    }
    text(164,16,LCD_WHITE,tracks[cfg.v[TRACK]],9);
    text(164,32,c.road==LOST?LCD_RED:LCD_CYAN,c.tick-c.frame_tick>=20?"NO FRAME":road_name(c.road),9);
    snprintf(line,sizeof(line),"E%+d",c.error);
    text(164,48,LCD_WHITE,line,9);
    snprintf(line,sizeof(line),"Q%u",(unsigned)c.quality);
    text(164,64,LCD_WHITE,line,9);
    snprintf(line,sizeof(line),"%lu fps",(unsigned long)fps);
    text(164,80,LCD_CYAN,line,9);
    snprintf(line,sizeof(line),"OV%u",SENSOR_ID);
    text(164,96,LCD_WHITE,line,9);
    snprintf(line,sizeof(line),"TH%3u C%3u N%3u F%3u %3luus",(unsigned)lane.threshold,
             (unsigned)lane.contrast,(unsigned)lane.span_n,(unsigned)lane.span_f,(unsigned long)vision_us);
    text(0,124,LCD_CYAN,line,30);
    snprintf(line,sizeof(line),"L%+7ld R%+7ld Z%+4d",(long)c.position[0],(long)c.position[1],(int)c.yaw);
    text(0,140,LCD_WHITE,line,30);
    snprintf(line,sizeof(line),"V%d.%d CAP%d L%c R%c %s",cfg.v[SPEED]/10,cfg.v[SPEED]%10,
             cfg.v[LIMIT],c.verified&1?'+':'-',c.verified&2?'+':'-',imu?"IMU":"NO IMU");
    text(0,156,LCD_WHITE,line,30);
    if (notice && (int32_t)(c.tick-clear_at)>=0) notice=NULL;
    snprintf(line,sizeof(line),"%s  %s",p.page<TWEAK?pages[p.page]:"SET",reason_name(c.reason));
    text(0,176,c.phase==FAULT?LCD_RED:LCD_YELLOW,line,30);
    const char *help;
    switch (p.page) {
        case HOME:
            help=c.verified==3?"Hold C 0.6s, release to go":"Lift wheels. DOWN to test";
            if (cfg.v[COUNTS_M])
                snprintf(line,sizeof(line),"%ld mm/s set  Log %u",
                    (long)cfg.v[SPEED]*10000/cfg.v[COUNTS_M],(unsigned)book.count);
            else snprintf(line,sizeof(line),"L/R speed  Log %u",(unsigned)book.count);
            break;
        case LIFT:
            if (c.pending) {
                help="C YES / UP or DOWN cancel";
                snprintf(line,sizeof(line),"%s wheel ONLY forward?",c.pending==1?"LEFT":"RIGHT");
            } else {
                help="Hold L or R. C zero counts";
                snprintf(line,sizeof(line),"Lift car! Test PWM %d",cfg.v[PULSE]);
            }
            break;
        case ALIGN:
            help="C learn on straight PVC";
            snprintf(line,sizeof(line),"Near %d Far %d Mid %+d",cfg.v[WIDTH_N],cfg.v[WIDTH_F],cfg.v[OFFSET]);
            break;
        case LINK:
            help="C locks writes and exits";
            snprintf(line,sizeof(line),"USB tune ON  115200 8N1");
            break;
        case ROLL:
            if (p.rolling) {
                help="Still? C sets 250 mm/s";
                snprintf(line,sizeof(line),"COAST %us Push 1m, UP abort",(unsigned)(p.rolling+199)/200);
            } else {
                help="C begin 1m free roll";
                snprintf(line,sizeof(line),"%d counts/m  V=%d",cfg.v[COUNTS_M],cfg.v[SPEED]);
            }
            break;
        case SAVE:
            help="Hold C 1s, release to save";
            snprintf(line,sizeof(line),"Flash settings only");
            break;
        default: {
            int i=p.page-TWEAK;
            help="L/R edit   C home";
            snprintf(line,sizeof(line),"%02d %s = %d",i+1,ranges[i].label,cfg.v[i]);
            break;
        }
    }
    if (camera_uncertain) text(0,192,LCD_RED,"CAM ERROR - RETRY OR RESET",30);
    else text(0,192,LCD_GREEN,notice && !c.pending && !p.rolling?notice:line,30);
    text(0,208,LCD_WHITE,help,30);
    text(0,224,LCD_CYAN,c.phase==COUNTDOWN?"STARTING - ANY KEY STOP":"UP/DOWN page  Any key stop",30);
}

int main(void)
{
    uint32_t last_tick=0, display=0, last_frames=0, next_rate=0, last_imu=0;
    uint32_t errors=0;
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);
    SystemCoreClockUpdate();
    Delay_Init();
    Delay_us_Init();
    Motor_Init();
    motors_off();
    SPI_LCD_Init();
    LCD_SetDirection(CAMERA_LCD_DIRECTION);
    LCD_SetAsciiFont(&ASCII_Font16);
    if (SystemCoreClock!=168000000u || RCC_GetSYSCLKSource()!=0x08u) {
        text(0,0,LCD_RED,"CLOCK FAIL - CHECK HSE",30);
        for (;;) {}
    }
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_CCMDATARAMEN,ENABLE);
    memory.stop.id=0;
    /* Use a board-local tag. Never export the 96-bit hardware ID. */
    const volatile uint32_t *uid=(const volatile uint32_t *)0x1fff7a10u;
    identity=(uid[0]*16777619u ^ uid[1])*16777619u ^ uid[2];
    int restored=restore_board(&cfg);
    keys_init();
    Encoder_Init();
    car_init(&car,(uint16_t)TIM5->CNT,(uint16_t)TIM1->CNT);
    imu=(uint8_t)(BMI160_Init()==STATUS_OK);
    text(0,0,LCD_WHITE,SENSOR_ID==5640?"Camera OV5640":"Camera OV7670",30);
    CameraApp_Init();
    Camera_ShowReady();
    if (SENSOR_ID==5640 && !exposure(cfg.v[EXPOSURE])) {
        text(0,0,LCD_RED,"EXPOSURE SETUP FAILED",30);
        for (;;) {}
    }
    links_init();
    message(restored?"LOADED - RETEST L/R":"DEFAULTS - RETEST L/R");
    timer_init();
    watchdog_start();
    for (;;) {
        freeze_stop();
        Camera_PollCapture();
        if (camera_capture_errors!=errors) {
            errors=camera_capture_errors;
            __disable_irq();
            car.good=0;
            if (car.phase==DRIVE || car.phase==COUNTDOWN) car_stop(&car,CABLE);
            __enable_irq();
        }
        if (camera_uncertain) camera_finish_flag=0;
        if (camera_finish_flag) {
            uint32_t start=DWT->CYCCNT;
            orient();
            before=tracker;
            view_cfg=cfg;
            analyze(&tracker,&cfg,pixels,CAMERA_FRAME_WIDTH,&lane);
            vision_us=(DWT->CYCCNT-start)/168u;
            __disable_irq();
            car_frame(&car,&lane,camera_frame_id);
            __enable_irq();
            camera_finish_flag=0;
        }
        freeze_stop();
        operate_panel();
        links_poll();
        __disable_irq();
        uint32_t tick=car.tick;
        int live=(car.phase==DRIVE);
        __enable_irq();
        if (tick!=last_tick) {
            IWDG->KR=0xaaaa;
            last_tick=tick;
        }
        if (tick-last_imu>=2 && imu) {
            int32 rates[3];
            if (BMI160_ReadGyroMdps(rates)==STATUS_OK) car.yaw=(int16_t)(rates[2]/1000);
            else { imu=0; car.yaw=INT16_MIN; }
            last_imu=tick;
        }
        if ((int32_t)(tick-next_rate)>=0) {
            fps=camera_frame_id-last_frames;
            last_frames=camera_frame_id;
            next_rate=tick+200;
        }
        if ((int32_t)(tick-display)>=0) {
            paint();
            display=tick+(live?50:28);
        }
    }
}
