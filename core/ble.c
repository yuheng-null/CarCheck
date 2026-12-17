#include "ble.h"
#include <stdio.h>
#include <string.h>

static void encode(char *dst,const uint8_t *data,int n)
{
    static const char digits[]="0123456789ABCDEF";
    for (int i=0;i<n;++i) {
        *dst++=digits[data[i]>>4];
        *dst++=digits[data[i]&15];
    }
    *dst=0;
}

void radio_init(Radio *r,const uint8_t key[32],const uint32_t seed[4])
{
    memset(r,0,sizeof(*r));
    if (!seed) return;
    encode(r->boot,(const uint8_t *)seed,16);
    memcpy(r->key,key,32);
    r->enabled=1;
}

/* Separate the request, response and handshake domains. */
static void tag(char out[33],const Radio *r,char direction,const char *wire,size_t n)
{
    uint8_t buf[REPLY_BYTES+1], digest[32];
    buf[0]=(uint8_t)direction;
    memcpy(buf+1,wire,n);
    keyed_digest(digest,r->session,buf,n+1);
    encode(out,digest,16);
}

static int seal(const Radio *r,char *reply,int n,char direction)
{
    if (n<1 || n+33>=REPLY_BYTES || reply[n-1]!='\n') return 0;
    reply[n-1]='!';
    tag(reply+n,r,direction,reply,(size_t)n-1);
    reply[n+32]='\n';
    reply[n+33]=0;
    return n+33;
}

static int negotiate(Radio *r,const char *line,const char *body,uint32_t seq,
                     char *reply,const Snapshot *s)
{
    const char *host=body+2;
    if (strlen(host)!=37 || host[32]!='*' || strspn(host,"0123456789ABCDEF")!=32) return 0;
    char crc[5];
    snprintf(crc,sizeof(crc),"%04X",(unsigned)crc16(line,(size_t)(host+32-line)));
    if (strcmp(crc,host+33)!=0) return 0;
    int n;
    if (!r->enabled || r->epoch==UINT32_MAX) {
        n=snprintf(reply,40,"@%lu ERR RNG",(unsigned long)seq);
        return n+snprintf(reply+n,8,"*%04X\n",(unsigned)crc16(reply,(size_t)n));
    }
    /* Even a repeated client nonce creates a different session. */
    char context[128];
    n=snprintf(context,sizeof(context),"BT1 %.32s %s %08lX %08lX %u",host,r->boot,
               (unsigned long)++r->epoch,(unsigned long)s->serial,s->sensor);
    keyed_digest(r->session,r->key,context,(size_t)n);
    r->last=s->now.tick;
    r->high=seq;
    n=snprintf(reply,144,"@%lu OK %s",(unsigned long)seq,context);
    n+=snprintf(reply+n,8,"*%04X\n",(unsigned)crc16(reply,(size_t)n));
    return seal(r,reply,n,'=');
}

int radio_request(Radio *r,char *line,char *reply,Snapshot *s,const FlightMemory *mem,
                  int (*apply)(const Config *,const Config *))
{
    if (line[0]!='@') return 0;
    uint32_t seq=0;
    const char *p=line+1;
    for (;*p>='0' && *p<='9';++p) {
        unsigned d=(unsigned)(*p-'0');
        if (seq>(UINT32_MAX-d)/10) return 0;
        seq=10*seq+d;
    }
    if (p==line+1 || *p!=' ') return 0;
    if (p[1]=='K' && p[2]==' ') return negotiate(r,line,p+1,seq,reply,s);
    char *sig=strchr(line,'!');
    if (!sig) {
        s->writable=0;
        s->service=NULL;
        return respond(line,reply,s,mem,NULL);
    }
    size_t n=(size_t)(sig-line);
    if (!r->epoch || seq<=r->high || strlen(sig+1)!=32 ||
        s->now.tick-r->last>10000u/TICK_MS || n>=REQUEST_BYTES) return 0;
    char expected[33];
    tag(expected,r,'>',line,n);
    volatile unsigned diff=0;
    for (int i=0;i<32;++i) diff|=(unsigned)(expected[i]^sig[1+i]);
    if (diff) return 0;
    *sig=0;
    r->high=seq;
    r->last=s->now.tick;
    s->radio_session=r->epoch;
    return seal(r,reply,respond(line,reply,s,mem,apply),'<');
}
