#include "journal.h"
#include "telemetry.h"
#include <string.h>

#define COOKIE 0x31474343u
#define COMMIT 0x51eaf43cu
typedef char ConfigFits[(sizeof(Config)==50 && COUNTS_M==24)?1:-1];

/* Append-only. Never erase flash or reuse a partially programmed slot. */
static int blank(const Slot *s)
{
    for (int j=0; j<16; ++j) if (s->word[j]!=UINT32_MAX) return 0;
    return 1;
}

int restore_settings(const Slot *slots, int count, unsigned sensor, Config *cfg)
{
    for (int i=count-1; i>=0; --i) {
        const uint32_t *p=slots[i].word;
        if (p[0]!=COOKIE || p[15]!=COMMIT || (p[1]&0xffffu)!=sensor ||
            p[14]!=crc16(p,14*4)) continue;
        Config recovered;
        memcpy(recovered.v,p+2,48);
        recovered.v[COUNTS_M]=(int16_t)(p[1]>>16);
        if (!config_valid(&recovered)) continue;
        *cfg=recovered;
        return 1;
    }
    defaults(cfg);
    return 0;
}

int store_settings(const Slot *slots, int count, unsigned sensor, const Config *cfg,
                   int (*write_word)(const uint32_t *, uint32_t))
{
    int next=0;
    if (!config_valid(cfg)) return IO_ERROR;
    for (int i=0; i<count; ++i) {
        if (blank(&slots[i])) continue;
        if (slots[i].word[0]!=COOKIE || i!=next) return FOREIGN;
        next=i+1;
    }
    if (next>=count) return FULL;
    Slot s;
    s.word[0]=COOKIE;
    /* Pack counts/metre above the sensor ID to preserve 64 byte slots. */
    s.word[1]=sensor|((uint32_t)cfg->v[COUNTS_M]<<16);
    memcpy(s.word+2,cfg->v,48);
    s.word[14]=crc16(&s,14*4);
    s.word[15]=COMMIT;
    for (int j=0; j<16; ++j) {
        const uint32_t *p=&slots[next].word[j];
        if (!write_word(p,s.word[j]) || *(volatile const uint32_t *)p!=s.word[j]) return IO_ERROR;
    }
    return SAVED;
}
