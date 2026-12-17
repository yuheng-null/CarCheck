#ifndef BOARD_H
#define BOARD_H
#include "car.h"
#include "telemetry.h"
#include "camera_app.h"
#include "clock.h"
#if CLOCK_XCLK_MODE != CLOCK_XCLK_MODE_MCO1
#error TIM1 is the second encoder. Keep camera XCLK on PA8 MCO1.
#endif
#if CAM_SENSOR == CAM_SENSOR_OV5640
#define SENSOR_ID 5640u
#else
#define SENSOR_ID 7670u
#endif

#include "panel.h"
int raw_key(void);
void keys_init(void);
void links_init(void);
void links_poll(void);
void snapshot(Snapshot *s);
int apply_tune(const Config *old, const Config *next);
int radio_writable(void);
int apply_radio(const Config *old, const Config *next);
const char *assist(const uint32_t *args,int n,uint32_t session,char *data,int *len);
void boot_wait(unsigned state,unsigned ms);
int restore_board(Config *cfg);
int save_board(const Config *cfg);
void timer_init(void);
void motors_off(void);
void watchdog_start(void);
extern FlightMemory memory;

#endif
