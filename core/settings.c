#include "car.h"

const Range ranges[SETTING_COUNT] = {
    /* Tuning order is part of the wire protocol. */
    {"Speed x0.1",   20, 600,  5, 65},
    {"Steer P",       1,  30,  1,  9},
    {"Steer D",       0,  30,  1,  3},
    {"Slow %",        0,  75,  5, 50},
    {"Wheel P",       1,  80,  1,  7},
    {"Wheel I x.1",   0, 100,  1,  9},
    {"FF x0.1",       0, 800,  5, 70},
    {"Bias L",        0, 250,  5, 45},
    {"Bias R",        0, 250,  5, 45},
    {"PWM cap",     100, 850, 25,250},
    {"Course",        0,   2,  1,PVC},
    {"Center px",   -25,  25,  1,  0},
    {"Width Y100",   40, 220,  2,118},
    {"Width Y36",    16, 140,  2, 62},
    {"Mirror",        0,   1,  1,  0},
    {"Flip Y",        0,   1,  1,  0},
    {"Swap ports",    0,   1,  1,  0},
    {"Motor 1",      -1,   1,  2,  1},
    {"Motor 2",      -1,   1,  2,  1},
    {"Encoder 1",    -1,   1,  2,  1},
    {"Encoder 2",    -1,   1,  2,  1},
    {"Test PWM",     50, 200, 10,100},
    {"OV56 exp ms",   1,  16,  1, 10},
    {"Contrast",     10, 100,  2, 26},
    {"Counts/m",      0,24000, 1,  0} /* zero denotes uncalibrated */
};

int bounded(int x, int lo, int hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

void defaults(Config *cfg)
{
    for (int i=0; i<SETTING_COUNT; ++i) cfg->v[i] = ranges[i].initial;
}

int config_valid(const Config *cfg)
{
    for (int i=0; i<SETTING_COUNT; ++i) {
        int v = cfg->v[i];
        if (v < ranges[i].lo || v > ranges[i].hi) return 0;
        if (i >= M1 && i <= E2 && !v) return 0;
    }
    return cfg->v[WIDTH_N] >= cfg->v[WIDTH_F] &&
           (!cfg->v[COUNTS_M] || cfg->v[COUNTS_M]>=800);
}

static int wheel_default(int field, int counts_m)
{
    if (counts_m<=4000) return ranges[field].initial;
    return (ranges[field].initial*4000+counts_m/2)/counts_m;
}

/* One measured metre, no motor command. Reject reverse, implausible scale,
   or >8% left-right disagreement. The first setpoint is 250 mm/s. */
int learn_distance(Config *cfg, int32_t left, int32_t right)
{
    if (left<1 || right<1 || left>26000 || right>26000) return 0;
    int mean=(left+right+1)/2;
    if (mean<800 || mean>24000 || 100*(left-right)>8*mean || 100*(right-left)>8*mean) return 0;
    /* A high encoder resolution multiplies the error expressed in counts.
       Scale only an intact factory group. Preserve manual tuning as a unit. */
    int stock=1;
    for (int f=WHEEL_P; f<=FEED; ++f)
        if (cfg->v[f]!=wheel_default(f,cfg->v[COUNTS_M])) stock=0;
    if (stock) {
        for (int f=WHEEL_P; f<=FEED; ++f) cfg->v[f]=(int16_t)wheel_default(f,mean);
    }
    cfg->v[COUNTS_M]=(int16_t)mean;
    cfg->v[SPEED]=(int16_t)((mean+20)/40);
    return 1;
}

/* The OV5640 manual exposure register encodes whole line periods here. */
unsigned exposure_lines(unsigned ms, unsigned hts, unsigned sclk_hz)
{
    if (!hts || !sclk_hz || ms<1 || ms>16) return 0;
    uint64_t den=1000u*(uint64_t)hts;
    return (unsigned)(((uint64_t)ms*sclk_hz+den/2)/den);
}

const char *road_name(int road)
{
    static const char *const text[] = {"LOST","GOOD","CROSS","EDGE"};
    return text[road];
}

const char *reason_name(int reason)
{
    static const char *const text[] = {
        "STOP","KEY STOP","FRAME OLD","LOST","REVERSE","NO TICKS","TOO FAST",
        "CROSS LONG","TIME LIMIT","ALIGN CAR","TEST L/R","TIMER","CAM ERROR","WHEEL MOVING","OTHER WHEEL",
        "BT TIMEOUT","TRIAL END","HOST STOP","ARM ON PC","GATE ERROR","EDGE RISK"
    };
    return text[reason];
}
