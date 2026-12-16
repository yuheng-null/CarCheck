#include "car.h"
#include <stdlib.h>
#include <string.h>

/* Find the two intensity classes, then cut halfway across the gap. Only
   the road ROI participates. Dark and bright uniform frames are invalid. */
static int split(const uint8_t *im, int w, int min_contrast, Lane *lane, int *alternate)
{
    uint16_t hist[64] = {0};
    int total=0, sum=0, count=0, low=0, gap=0, threshold=0;
    int64_t best=0;
    for (int i=0; i<ROWS; ++i) {
        const uint8_t *row=im+SCAN_Y(i)*w;
        for (int x=i&1; x<w; x+=2) {
            int k=row[x]>>2;
            ++hist[k];
            ++total;
            sum+=k;
        }
    }
    for (int k=0; k<63; ++k) {
        if (!hist[k]) continue;
        count+=hist[k];
        low+=hist[k]*k;
        int high=total-count;
        if (count<total/50 || high<total/50) continue;
        int a=low*4/count, b=(sum-low)*4/high;
        int64_t score=(int64_t)count*high*(b-a)*(b-a);
        if (score>best) {
            best=score;
            gap=b-a;
            threshold=(a+b)/2+2;
        }
    }
    if (gap>=min_contrast) {
        /* A shadow can split the road into two bright classes. When the
           global cut would discard the darker half, anchor it to the floor
           and road percentiles. Do not follow isolated salt or pepper. */
        int low_bin=0, high_bin=63;
        for (int n=0; low_bin<63 && n+hist[low_bin]<total/14; ++low_bin)
            n+=hist[low_bin];
        for (int n=0; high_bin>0 && n+hist[high_bin]<total/14; --high_bin)
            n+=hist[high_bin];
        /* Use the deeper cut only when a substantial band of shadow
           pixels actually lies between the two modes. Each bin spans
           four gray levels, so the cuts are at 1/4 and 3/8 of the gap. */
        int gap_bins=high_bin-low_bin, band=0;
        for (int k=low_bin+gap_bins/4; k<low_bin+gap_bins/2; ++k) band+=hist[k];
        int floor_cut=2+4*low_bin+(band>=total/50 ? gap_bins : 3*gap_bins/2);
        if (threshold>floor_cut+4 && high_bin-low_bin>=12) *alternate=floor_cut;
    }
    lane->contrast=(uint8_t)gap;
    lane->threshold=(uint8_t)threshold;
    return gap>=min_contrast;
}

typedef struct {
    int l, r, center, cost, kind;
} Segment;

enum { INVALID, EDGES, CLIPPED, WIDE };

static Segment select_run(const uint8_t *row, int w, int t, int mode, int ref, int span)
{
    Segment best={0,0,0,10000,INVALID};
    int tape=(mode!=PVC), dark=(mode==BLACK_TAPE);
    int hole=tape?1:bounded(span/14+1,3,10);
    int x=0;
    while (x<w) {
        if ((row[x]<t)!=dark) { ++x; continue; }
        int l=x, r=x;
        /* Bridge a tiny hole caused by a seam, a specular point or dust. */
        for (++x; x<w; ++x) {
            if ((row[x]<t)==dark) r=x;
            else if (x-r>hole) {
                /* Diagonal tape may span many pixels on one scan. Bridge
                   only inside the center of the predicted road. */
                if (tape || abs(x-ref)>span/3 || abs(r-ref)>span/3 || x-r>span/5) break;
            }
        }
        int size=r-l+1;
        if (size<(tape?2:span*32/100)) continue;
        int left=(l<=1), right=(r>=w-2);
        int mid=(l+r+1)/2;
        int kind=EDGES;
        if ((tape && size>w/3 && l<ref-span && r>ref+span) ||
            (!tape && left && right && size>span*115/100)) {
            kind=WIDE;
            mid=ref;
        } else if (!tape && (left||right)) {
            if (left&&right) continue;
            kind=CLIPPED;
            mid=left ? r+1-span/2 : l+span/2;
            if (left && mid>span/2+3) mid=span/2;
            if (right && mid<w-span/2-3) mid=w-span/2;
        } else if (!tape && (size<span*52/100 || size>span*190/100)) {
            /* A bend viewed obliquely spans more pixels than a straight
               at the same row. Preserve visible pairs out to about 58 deg. */
            continue;
        } else if (tape && size>w/4) continue;
        int cost=abs(mid-ref)+(tape?0:abs(span-size)/5);
        if (cost<best.cost && abs(mid-ref)<(tape?w/4:w/3)) {
            best.l=l; best.r=r; best.center=mid; best.kind=kind; best.cost=cost;
        }
    }
    return best;
}

static int norm(int px, int width)
{
    return (px*160+(px>=0 ? width/2 : -width/2))/width;
}

static void clear_lane(Lane *out)
{
    memset(out,0,sizeof(*out));
    memset(out->left,-1,sizeof(out->left));
    memset(out->mid,-1,sizeof(out->mid));
    memset(out->right,-1,sizeof(out->right));
}

static void scan(Tracker *h, const Config *cfg, const uint8_t *gray, int w, Lane *out)
{
    const int16_t *v=cfg->v;
    int target=w/2+v[OFFSET]*w/160;
    int pred=h->trusted ? h->seed : target;
    int sums[3]={0}, n[3]={0};
    int left=0, right=0, entry_edges=0, entry_error=0;
    int exit_edges=0, exit_error=0;
    int two=0, near=0, far=0, wide_run=0, widest=0, gaps=0, first_wide=ROWS;
    for (int i=0; i<ROWS; ++i) {
        int y=SCAN_Y(i), band=(i<7)?0:(i<14?1:2);
        int expected=v[WIDTH_F]+(v[WIDTH_N]-v[WIDTH_F])*(y-36)/64;
        int span=v[TRACK]==PVC ? bounded(expected*w/160,12,2*w) : w/16;
        Segment s=select_run(gray+y*w,w,out->threshold,v[TRACK],pred,span);
        if (s.kind==WIDE) {
            if (!out->wide) first_wide=i;
            if (i<10) pred=target;
            ++out->wide;
            if (++wide_run>widest) widest=wide_run;
            out->left[y]=(int16_t)s.l;
            out->right[y]=(int16_t)s.r;
            continue;
        }
        if (wide_run>=2 && (h->crossing || two>=3) && s.kind==CLIPPED && s.r-s.l+1>span) continue;
        wide_run=0;
        /* A diagonal seam can mimic a clipped edge, but not a plausible
           near-field centerline. A rejected row must not steer prediction. */
        if (h->trusted && i<6 && s.kind==CLIPPED &&
            (abs(s.center-pred)>w/6 || abs(s.center-h->seed)>w/5))
            s.kind=INVALID;
        /* On flat PVC a bend broadens a horizontal cut through the road.
           Two very close "edges" at the wheels usually frame only one
           piece of a road split by a dark strip. */
        if (v[TRACK]==PVC && i<7 && s.kind==EDGES && (s.r-s.l+1)*4<span*3)
            s.kind=INVALID;
        if (s.kind==INVALID) {
            /* Just before a crossing there may be several oblique rows
               between the paired entrance and the full-width opening. */
            int aligned=v[TRACK]==PVC && h->trusted && two>=3 && abs(h->seed-target)<=w/8;
            if (++gaps>=(aligned?7:4) && out->rows>=4 && !out->wide) break;
            continue;
        }
        gaps=0;
        if (s.kind==EDGES) {
            ++two;
            if (!out->wide) {
                ++entry_edges;
                entry_error+=norm(s.center-target,w);
            } else if (v[TRACK]==PVC && (s.r-s.l+1)*4>=span*3 && (s.r-s.l+1)*4<=span*5) {
                ++exit_edges;
                exit_error+=norm(s.center-target,w);
            }
            if (i==2) out->span_n=(uint8_t)norm(s.r-s.l+1,w);
            if (i==18) out->span_f=(uint8_t)norm(s.r-s.l+1,w);
        }
        out->left[y]=s.l>1?(int16_t)s.l:-1;
        out->right[y]=s.r<w-2?(int16_t)s.r:-1;
        left+=(out->left[y]>=0);
        right+=(out->right[y]>=0);
        out->mid[y]=(int16_t)bounded(s.center,0,w-1);
        pred=s.center;
        int weight=(i<20 || out->wide) ? (s.kind==EDGES ? 2 : 1) : 0;
        sums[band]+=weight*norm(pred-target,w);
        n[band]+=weight;
        ++out->rows;
        if (i<10) ++near;
        if (i>=10) ++far;
    }
    /* Require a sustained opening to enter. At the edges of a distorted
       frame the number of fully lit rows can fluctuate during one pass. */
    int entrance=widest>=(v[TRACK]==PVC ? 5 : 2) && (v[TRACK]!=PVC || entry_edges>=3) &&
                 first_wide<16 && n[0] && abs(sums[0]/n[0])<=20;
    int cross=(entrance || (h->crossing && out->wide)) && out->rows>=2 &&
              (two>=3 || h->crossing) && (near>=2 || h->trusted);
    if (v[TRACK]==PVC && !cross && h->trusted && widest>=6 && first_wide<=6 &&
        two>=3 && abs(norm(h->seed-target,w))<=20) cross=1;
    if ((!cross && (near<3 || out->rows<5)) || (cross && !h->trusted && !near)) {
        h->trusted=0;
        h->crossing=0;
        return;
    }
    if (!n[0] && !n[1] && !n[2]) { h->trusted=h->crossing=0; return; }
    int a=n[0]?sums[0]/n[0]:(n[1]?sums[1]/n[1]:sums[2]/n[2]);
    int b=n[1]?sums[1]/n[1]:a;
    int c=n[2]?sums[2]/n[2]:b;
    out->near_error=(int16_t)a;
    out->far_error=(int16_t)c;
    out->error=(int16_t)((12*a+7*b+c)/20);
    out->bend=(int16_t)abs(c-a);
    out->quality=(uint8_t)((out->rows*3+two*2)*100/(ROWS*5));
    if (cross) {
        out->state=CROSS;
        /* A bend can end just before the junction. Align with the last
           reliable entrance segment. Keep equal wheel goals over a white
           gap unless several paired rows of the expected width show that
           the far continuation is off-axis. Ignore single side edges. */
        out->guided=(uint8_t)(entry_edges>=4 || exit_edges>=4);
        out->error=0;
        if (entry_edges>=3) out->error=(int16_t)(2*entry_error/entry_edges);
        else if (exit_edges>=4) {
            int dx=exit_error/exit_edges;
            out->error=(int16_t)(dx-bounded(dx,-5,5));
        }
    } else if (left<3 || right<3 || !far || out->rows<10) {
        if (h->crossing && two<3) {
            /* A lone side edge at the exit cannot establish a new heading. */
            out->state=CROSS;
            out->error=0;
            cross=1;
        } else out->state=PARTIAL;
    } else out->state=TRACKING;
    h->crossing=(uint8_t)cross;
    /* An oblique joint can split the very first scan line. Use the
       near-band consensus to seed the next image, not a single edge. */
    h->seed=(int16_t)(!near || cross ? target : target+a*w/160);
    h->trusted=1;
}

/* Compare two feasible segmentations near the wheels. Count paired edges
   by their perspective fit; a verified junction may legitimately have no
   edges in its interior. Isolated distant floor glare carries little weight. */
static int support(const Lane *lane, const Config *cfg, int w)
{
    if (lane->state==LOST) return 0;
    int total=0;
    for (int i=0; i<20; ++i) {
        int y=SCAN_Y(i), l=lane->left[y], r=lane->right[y];
        int weight=i<7?4:(i<14?2:1);
        if (lane->mid[y]<0) {
            if (l==0 && r==w-1) total+=weight*(lane->state==CROSS ? 70 : 20);
        } else if (l>=0 && r>=0) {
            int target=cfg->v[WIDTH_F]+(cfg->v[WIDTH_N]-cfg->v[WIDTH_F])*(y-36)/64;
            int width=bounded(target*w/160,12,w*2);
            total+=weight*bounded(100-180*abs(r-l+1-width)/width,20,100);
        } else total+=weight*40;
    }
    return total;
}

void analyze(Tracker *h, const Config *cfg, const uint8_t *gray, int w, Lane *out)
{
    int threshold=0;
    clear_lane(out);
    if (!split(gray,w,cfg->v[CONTRAST],out,&threshold)) {
        h->trusted=h->crossing=0;
        return;
    }
    int was_cross=h->crossing;
    Tracker initial=*h;
    scan(h,cfg,gray,w,out);
    if (cfg->v[TRACK]!=PVC || !threshold || out->quality>=90) return;
    /* Keep a plausible shadow in the lane. Prefer the original cut when
       the lowered cut loses substantial support to floor glare. */
    Lane alternate;
    clear_lane(&alternate);
    alternate.contrast=out->contrast;
    alternate.threshold=(uint8_t)threshold;
    scan(&initial,cfg,gray,w,&alternate);
    int score=support(out,cfg,w), recovered=support(&alternate,cfg,w);
    /* Fewer edge pairs are expected across a real intersection. Require
       a gap across several rows plus a plausible entrance, even there. */
    int junction=alternate.state==CROSS && alternate.wide>=3 && recovered*3>=score*2;
    /* A low cut can merge glare and adjacent lanes. To overrule a tracked
       road, require a guided junction and agreement near the wheels. */
    if (out->state==TRACKING && alternate.state==CROSS && !was_cross &&
        (!alternate.guided || abs(out->near_error-alternate.near_error)>10)) return;
    if (alternate.state!=LOST && (recovered+120>=score || junction)) {
        *out=alternate;
        *h=initial;
    }
}

/* Fit the perspective on a centered straight. Require visible, roughly
   symmetric edges at BOTH reference heights. Never learn from a junction. */
static int measure(const uint8_t *frame, int w, int y, int threshold, int *center)
{
    int span=0, offset=0;
    for (int j=-2; j<=2; ++j) {
        const uint8_t *p=frame+(y+j)*w;
        int l=w/2, r=l;
        while (l>0 && p[l-1]>=threshold) --l;
        while (r<w && p[r]>=threshold) ++r;
        if (l<2 || r>w-2 || r-l<8) return 0;
        int m=norm(r-l,w);
        if (j!=-2 && abs(m-span/(j+2))>9) return 0;
        span+=m;
        offset+=norm((r+l)/2-w/2,w);
    }
    *center=offset/5;
    return span/5;
}

int learn_width(Config *cfg, const Lane *lane, int w, const uint8_t *gray)
{
    if (cfg->v[TRACK]!=PVC || lane->state!=TRACKING || lane->wide || lane->contrast<cfg->v[CONTRAST]) return 0;
    int lc=0,fc=0;
    int n=measure(gray,w,100,lane->threshold,&lc);
    int f=measure(gray,w,36,lane->threshold,&fc);
    if (n<40 || f<16 || f>140 || f>n || abs(lc-fc)>8 || abs(lc)>20) return 0;
    cfg->v[WIDTH_N]=(int16_t)n;
    cfg->v[WIDTH_F]=(int16_t)f;
    cfg->v[OFFSET]=(int16_t)((lc+fc)/2);
    return 1;
}
