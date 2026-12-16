#include "panel.h"

static void operate(Panel *p, int key)
{
    if (key==DOWN || key==UP) {
        p->page=(uint8_t)((p->page+PAGES+(key==UP?-1:1))%PAGES);
    } else if (key==LEFT || key==RIGHT) {
        if (p->page==HOME || p->page>=TWEAK) {
            p->field=(int8_t)(p->page==HOME ? SPEED : p->page-TWEAK);
            p->direction=(int8_t)(key==RIGHT ? 1 : -1);
            p->action=NEW_VALUE;
        }
    }
}

/* 200 Hz, independent of camera and LCD. A key held through reset cannot
   start motion. A key that stops the car is consumed until full release. */
void panel_tick(Panel *p, Car *c, int key)
{
    if (p->rolling) {
        if (key!=KEY_NONE && key!=CENTER) {
            p->rolling=0;
            p->action=ROLL_ABORTED;
            p->block=1;
        } else if (!--p->rolling) {
            p->action=ROLL_ABORTED;
            p->block=1;
        }
    }
    if (c->phase==DRIVE || c->phase==COUNTDOWN) {
        if (key!=KEY_NONE) {
            car_stop(c,USER_STOP);
            p->block=1;
        }
    } else if (c->phase==JOG_L || c->phase==JOG_R) {
        if (key!=(c->phase==JOG_L ? LEFT : RIGHT)) car_stop(c,USER_STOP);
        p->block=1;
    }
    if (key!=p->candidate) {
        p->candidate=(uint8_t)key;
        p->repeats=0;
        return;
    }
    if (p->repeats<4) ++p->repeats;
    if (p->repeats<4) return;
    if (key==MULTIPLE) p->block=1;
    if (!p->released || p->block) {
        if (key==KEY_NONE) {
            p->released=1; p->block=0; p->stable=0; p->held=0;
        }
        return;
    }
    if (c->phase!=PARK && c->phase!=FAULT) return;
    if (p->action!=IDLE) return;
    if (key!=p->stable) {
        uint8_t previous=p->stable;
        p->stable=(uint8_t)key;
        if (key==KEY_NONE && previous==CENTER) {
            switch (p->page) {
                case HOME:
                    if (p->held>=120) car_start(c);
                    else p->action=SHORT_PRESS;
                    break;
                case LIFT:
                    if (c->pending) {
                        c->verified|=c->pending;
                        c->pending=0;
                    } else p->action=ZERO_TOTALS;
                    break;
                case ALIGN: p->action=CALIBRATE; break;
                case ROLL:
                    if (p->rolling) {
                        p->rolling=0;
                        p->action=c->quiet>=10?SET_SCALE:ROLL_ABORTED;
                    } else if (c->verified!=3 || c->quiet<10) {
                        p->action=ROLL_LOCKED;
                    } else {
                        c->position[0]=c->position[1]=0;
                        p->rolling=30000/TICK_MS;
                    }
                    break;
                case SAVE: p->action=p->held>=200 ? WRITE_FLASH : SHORT_PRESS; break;
                default: p->page=HOME; p->action=GO_HOME; break;
            }
        } else if (previous!=KEY_NONE && key!=KEY_NONE) p->block=1;
        else {
            if (key!=KEY_NONE && key!=CENTER) c->pending=0;
            operate(p,key);
        }
        p->held=0;
    }
    if (!key) return;
    if (p->held<60000) ++p->held;
    if (p->page==LIFT && (key==LEFT || key==RIGHT) && p->held==70) {
        car_jog(c,key==RIGHT);
        p->block=1;
    } else if (p->held>=100 && !(p->held%24)) operate(p,key);
}
