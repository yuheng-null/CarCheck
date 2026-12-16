#ifndef PANEL_H
#define PANEL_H
#include "car.h"

enum { KEY_NONE, UP, DOWN, LEFT, RIGHT, CENTER, MULTIPLE };
enum { HOME, LIFT, ALIGN, LINK, SAVE, ROLL, TWEAK, PAGES=TWEAK+COUNTS_M };
enum { IDLE, ZERO_TOTALS, CALIBRATE, WRITE_FLASH, NEW_VALUE, SHORT_PRESS, GO_HOME, SET_SCALE, ROLL_LOCKED, ROLL_ABORTED };
typedef struct {
    uint16_t held, rolling;
    uint8_t candidate, stable, repeats, released, block, page, action;
    int8_t field, direction;
} Panel;
void panel_tick(Panel *p, Car *c, int key);
#endif
