/* Only used by the freestanding, offline WebAssembly simulator. */
#include <string.h>
void *memset(void *p,int c,size_t n)
{
    unsigned char *d=p;
    for (size_t i=0;i<n;++i) d[i]=(unsigned char)c;
    return p;
}

void *memcpy(void *dst,const void *src,size_t n)
{
    unsigned char *d=dst;
    const unsigned char *s=src;
    for (size_t i=0;i<n;++i) d[i]=s[i];
    return dst;
}

int memcmp(const void *left,const void *right,size_t n)
{
    const unsigned char *a=left, *b=right;
    for (size_t i=0;i<n;++i)
        if (a[i]!=b[i]) return (int)a[i]-(int)b[i];
    return 0;
}
