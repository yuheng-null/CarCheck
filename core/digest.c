/* Fixed profile of keyed BLAKE2s, RFC 7693 sections 2-3.
   Fanout/depth 1, 32-byte key, 32-byte output, short inputs only. */
#include "ble.h"
#include <string.h>

static const uint32_t iv[8]={
    0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,
    0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19
};
static const uint8_t schedule[10][16]={
    {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15},
    {14,10,4,8,9,15,13,6,1,12,0,2,11,7,5,3},
    {11,8,12,0,5,2,15,13,10,14,3,6,7,1,9,4},
    {7,9,3,1,13,12,11,14,2,6,5,10,4,0,15,8},
    {9,0,5,7,2,4,10,15,14,1,11,12,6,8,3,13},
    {2,12,6,10,0,11,8,3,4,13,7,5,15,14,1,9},
    {12,5,1,15,14,13,4,10,0,7,6,3,9,2,8,11},
    {13,11,7,14,12,1,3,9,5,0,15,4,8,6,2,10},
    {6,15,14,9,11,3,0,8,12,2,13,7,1,4,10,5},
    {10,2,8,4,7,6,1,5,15,11,9,14,3,12,13,0}
};

static uint32_t rotate(uint32_t x, unsigned n) { return (x>>n)|(x<<(32-n)); }

static void mix(uint32_t *v,int a,int b,int c,int d,uint32_t x,uint32_t y)
{
    v[a]+=v[b]+x; v[d]=rotate(v[a]^v[d],16);
    v[c]+=v[d];   v[b]=rotate(v[b]^v[c],12);
    v[a]+=v[b]+y; v[d]=rotate(v[a]^v[d],8);
    v[c]+=v[d];   v[b]=rotate(v[b]^v[c],7);
}

static void compress(uint32_t *h,const uint32_t *block,uint32_t count,int final)
{
    uint32_t v[16];
    memcpy(v,h,32);
    memcpy(v+8,iv,32);
    v[12]^=count;
    if (final) v[14]=~v[14];
    for (int r=0;r<10;++r) {
        const uint8_t *s=schedule[r];
        for (int j=0;j<4;++j)
            mix(v,j,j+4,j+8,j+12,block[s[j*2]],block[s[j*2+1]]);
        for (int j=0;j<4;++j)
            mix(v,j,4+(j+1)%4,8+(j+2)%4,12+(j+3)%4,block[s[8+j*2]],block[s[9+j*2]]);
    }
    for (int j=0;j<8;++j) h[j]^=v[j]^v[j+8];
}

void keyed_digest(uint8_t digest[32],const uint8_t key[32],const void *bytes,size_t n)
{
    /* CC1 and both supported target architectures are little endian. */
    uint32_t h[8], block[16]={0};
    const uint8_t *input=bytes;
    uint32_t count=64;
    memcpy(h,iv,sizeof(h));
    h[0]^=0x01012020u;
    memcpy(block,key,32);
    compress(h,block,count,n==0);
    while (n) {
        size_t take=n>64?64:n;
        memset(block,0,sizeof(block));
        memcpy(block,input,take);
        count+=(uint32_t)take;
        n-=take;
        input+=take;
        compress(h,block,count,n==0);
    }
    memcpy(digest,h,32);
}
