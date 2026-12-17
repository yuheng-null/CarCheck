#include "telemetry.h"
#include <stdio.h>
#include <string.h>

static uint16_t extend(unsigned c, const void *bytes, size_t n)
{
    const unsigned char *p=bytes;
    while (n--) {
        c^=(unsigned)*p++<<8;
        for (int j=0; j<8; ++j) c=((c<<1)^((c&0x8000)?0x1021:0))&65535;
    }
    return (uint16_t)c;
}

uint16_t crc16(const void *bytes, size_t n)
{
    return extend(0xffff,bytes,n);
}

static void sample(Sample *r, const Car *c)
{
    r->ticks=(uint16_t)(c->tick-c->start);
    int16_t *d=r->data;
    d[0]=c->phase; d[1]=c->reason; d[2]=c->road; d[3]=c->error;
    d[4]=c->turn; d[5]=c->wheel[0].goal; d[6]=c->wheel[1].goal;
    d[7]=c->wheel[0].delta; d[8]=c->wheel[1].delta;
    d[9]=c->wheel[0].pwm; d[10]=c->wheel[1].pwm;
    d[11]=c->quality; d[12]=c->yaw;
    uint32_t age=c->tick-c->frame_tick;
    d[13]=age>6000?30000:(int16_t)(age*TICK_MS);
    d[14]=c->verified;
}

void record_tick(LogBook *b, FlightMemory *mem, const Car *c, const Config *cfg)
{
    /* Preserve one exact, constant-speed section in CCM. A long supervised
       session is also streamed on the host and has per-lap aggregates. */
    int active_speed=c->pace ? c->pace : cfg->v[SPEED];
    if (c->phase==DRIVE && (!b->active || b->used.v[SPEED]!=active_speed ||
        c->tick-b->section_start>=LIMIT_MS/TICK_MS)) {
        b->sections=b->active?(uint16_t)(b->sections+1):1;
        b->section_start=c->tick;
        b->active=1;
        b->count=0;
        b->digest=0xffff;
        b->used=*cfg;
        b->used.v[SPEED]=(int16_t)active_speed;
        if (++b->token==0) ++b->token;
    }
    if (!b->active) return;
    if ((c->tick-b->section_start)%LOG_INTERVAL==0 || c->phase!=DRIVE) {
        if (b->count<LOG_ROWS) {
            sample(&mem->rows[b->count],c);
            mem->rows[b->count].ticks=(uint16_t)(c->tick-b->section_start);
            b->digest=extend(b->digest,&mem->rows[b->count],sizeof(Sample));
            ++b->count;
        }
    }
    if (c->phase!=DRIVE) b->active=0;
}

void photograph(Image *im, const uint8_t *gray, int w, const Tracker *before,
                const Lane *lane, const Config *cfg, uint32_t id)
{
    im->width=(uint16_t)w;
    im->before=*before;
    im->cfg=*cfg;
    im->error=lane->error;
    im->road=lane->state;
    im->threshold=lane->threshold;
    for (int i=0;i<ROWS;++i) {
        int y=SCAN_Y(i);
        im->markers[3*i]=(uint8_t)lane->left[y];
        im->markers[3*i+1]=(uint8_t)lane->right[y];
        im->markers[3*i+2]=(uint8_t)lane->mid[y];
    }
    for (int y=0; y<30; ++y) memcpy(im->lines+y*w,gray+4*y*w,(size_t)w);
    im->id=id;
}

static int hex(char *to, const void *src, int count)
{
    static const char digits[]="0123456789ABCDEF";
    const uint8_t *p=src;
    for (int i=0; i<count; ++i) {
        *to++=digits[p[i]>>4];
        *to++=digits[p[i]&15];
    }
    *to=0;
    return 2*count;
}

/* Strict bounded decimal tokens. No partial writes on a malformed command. */
static int number(const char **p, uint32_t *v)
{
    const char *s=*p;
    uint32_t n=0;
    if (*s<'0' || *s>'9') return 0;
    do {
        unsigned digit=(unsigned)(*s-'0');
        if (n>(UINT32_MAX-digit)/10u) return 0;
        n=n*10u+digit;
        ++s;
    } while (*s>='0' && *s<='9');
    *p=s;
    *v=n;
    return 1;
}

static int part(char *dst, const void *ptr, uint32_t index, int n, int elements)
{
    int len=snprintf(dst,40,"%lu %d ",(unsigned long)index,n);
    return len+hex(dst+len,ptr,n*elements);
}

/* LF removed by the UART reader. Request and reply have CRC-16/CCITT-FALSE.
   J is available only inside an authenticated radio envelope. Nothing
   on either UART starts the vehicle or writes Flash. */
int respond(const char *request, char *reply, const Snapshot *s, const FlightMemory *ram,
            int (*apply)(const Config *, const Config *))
{
    const char *end=strchr(request,'*');
    if (!end || request[0]!='@' || strlen(end)!=5) return 0;
    uint16_t crc=crc16(request,(size_t)(end-request));
    char check[5];
    snprintf(check,sizeof(check),"%04X",(unsigned)crc);
    if (strcmp(check,end+1)!=0) return 0;
    const char *p=request+1;
    uint32_t seq=0, arg[TUNE_COUNT+1];
    if (!number(&p,&seq) || *p++!=' ' || p>=end) return 0;
    char op=*p++;
    int n=0;
    while (p<end) {
        if (n>=TUNE_COUNT+1 || *p++!=' ' || !number(&p,&arg[n])) return 0;
        ++n;
    }
    int base=snprintf(reply,32,"@%lu OK ",(unsigned long)seq);
    int len=0;
    char *data=reply+base;
    const char *error=NULL;
    const LogBook *b=&s->log;
    if (op=='H' && !n) {
        len=snprintf(data,64,"CC1 F407VE %u %u %08lX",CAR_VERSION,s->sensor,(unsigned long)s->serial);
    } else if (op=='T' && !n) {
        Sample t;
        sample(&t,&s->now);
        len=snprintf(data,48,"%lu %u %u ",(unsigned long)s->now.tick,
                     (unsigned)crc16(&s->cfg,sizeof(s->cfg)),(unsigned)s->writable);
        len+=hex(data+len,t.data,sizeof(t.data));
    } else if (op=='D' && !n) {
        /* Fixed-width little-endian counters; the first two are signed. */
        uint32_t diag[6]={(uint32_t)s->now.position[0],(uint32_t)s->now.position[1],
                          s->now.frame_id,s->camera_errors,s->fps,s->vision_us};
        uint8_t image[4]={s->lane->threshold,s->lane->contrast,s->lane->span_n,s->lane->span_f};
        len=hex(data,diag,sizeof(diag));
        len+=hex(data+len,image,sizeof(image));
    } else if (op=='R' && !n) {
        len=snprintf(data,32,"%u ",(unsigned)crc16(&s->cfg,sizeof(s->cfg)));
        len+=hex(data+len,&s->cfg,sizeof(s->cfg));
    } else if (op=='W' && n==TUNE_COUNT+1) {
        Config next=s->cfg;
        if (!s->writable || !apply) error="LOCKED";
        else if (arg[0]!=crc16(&s->cfg,sizeof(s->cfg))) error="CHANGED";
        else {
            for (int i=0; i<TUNE_COUNT; ++i) {
                if (arg[i+1]>(uint32_t)ranges[i].hi) { error="RANGE"; break; }
                next.v[i]=(int16_t)arg[i+1];
            }
            if (!error && !config_valid(&next)) error="RANGE";
            if (!error && !apply(&s->cfg,&next)) error="BUSY";
            if (!error) len=snprintf(data,32,"%u",(unsigned)crc16(&next,sizeof(next)));
        }
    } else if (op=='J' && n) {
        if (!s->service || !s->radio_session) error="LOCKED";
        else error=s->service(arg,n,s->radio_session,data,&len);
    } else if (op=='S' && !n) {
        if (b->active) error="RUNNING";
        else if (!b->count) error="EMPTY";
        else {
            len=snprintf(data,48,"%lu %u %u ",(unsigned long)b->token,(unsigned)b->count,(unsigned)b->digest);
            len+=hex(data+len,&b->used,sizeof(b->used));
        }
    } else if (op=='F' && n==2) {
        if (b->active || b->token!=arg[0] || arg[1]>=b->count) error="STALE";
        else len=part(data,&ram->rows[arg[1]],arg[1],bounded(b->count-(int)arg[1],1,6),sizeof(Sample));
    } else if (op=='I' && (!n || (n==1 && arg[0]==1))) {
        const Image *im=n ? &ram->stop : s->current;
        if (b->active || (s->now.phase!=PARK && s->now.phase!=FAULT)) error="RUNNING";
        else if (n && (!b->count || im->id!=b->token)) error="EMPTY";
        else if (!n && (!im || !s->pixels || !s->now.frame_id ||
                        s->now.tick-s->now.frame_tick>=STALE_MS/TICK_MS)) error="EMPTY";
        else {
            if (!n) {
                uint32_t serial=im->id+1;
                photograph(s->current,s->pixels,(int)s->width,&s->before,s->lane,
                           s->view_cfg,serial?serial:1);
            }
            len=snprintf(data,96,"%lu %u 30 %d %u %u %u %d %u ",
                         (unsigned long)im->id,(unsigned)im->width,(int)im->before.seed,
                         (unsigned)im->before.trusted,(unsigned)im->before.crossing,
                         (unsigned)im->road,(int)im->error,(unsigned)im->threshold);
            len+=hex(data+len,&im->cfg,sizeof(im->cfg));
            data[len++]=' ';
            len+=hex(data+len,im->markers,sizeof(im->markers));
        }
    } else if (op=='P' && (n==2 || (n==3 && arg[2]==1))) {
        const Image *im=n==3 ? &ram->stop : s->current;
        if (!im || !im->id || im->id!=arg[0] || (n==3 && (b->active || im->id!=b->token)) ||
            arg[1]>=(unsigned)im->width*30) error="STALE";
        else len=part(data,im->lines+arg[1],arg[1],bounded(im->width*30-(int)arg[1],1,192),1);
    } else error="OP";
    int pos=error ? snprintf(reply,64,"@%lu ERR %s",(unsigned long)seq,error) : base+len;
    unsigned checkword=crc16(reply,(size_t)pos);
    return pos+snprintf(reply+pos,REPLY_BYTES-pos,"*%04X\n",checkword);
}
