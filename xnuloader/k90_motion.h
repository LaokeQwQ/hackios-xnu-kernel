/* K90 / Aurora. Original integer-only drawing for the xnuloader framebuffer.
 * No filesystem, no slot operations, no device protocol. Included just above
 * ui_boot_progress, after UI_BOOT, ui_fill and ui_blend. */
#ifndef K90_MOTION_H
#define K90_MOTION_H
#include "k90_art.h"
/* 0: the AITO silhouette with custom AIOS lettering. 1: stock AITO mark.
 * The offline viewer may bind this to its own selector instead. */
#ifndef K90_USE_AITO
#define K90_USE_AITO 0
#endif

enum { K90_W = 1000, K90_H = 736, K90_INTRO_MS = 4100, K90_FPS = 40 };
#define K90_DARK 0x00050910u
#define K90_ICE  0x0089e3ffu
#define K90_SUN  0x00ffbd91u
#define K90_FOG  0x0096a5bau
/* One dirty rectangle in BSS, shared by intro, cards, orbit and progress.
 * Rendering never swaps GOP pointers and never reads back the live panel. */
static uint32_t k90_buf[K90_H][K90_W] __attribute__((aligned(64)));
static int k90_watch;

static int k90_supported(void)
{
    return SCREEN.base != 0 && (SCREEN.base & 3u) == 0 && (SCREEN.stride & 3u) == 0 &&
        SCREEN.width == 1156 && SCREEN.height == 2510 && SCREEN.stride >= 1156*4 &&
        SCREEN.stride <= 8192;
}
static int k90_limit(int v,int cap) { return v<0?0:v>cap?cap:v; }
static int k90_sin(int angle) { return k90_trig[(unsigned)angle & 1023u]; }
static int k90_cos(int angle) { return k90_sin(angle+256); }
static int k90_mix(int x,int y,int a) { return x+(y-x)*a/256; }
static int k90_curve(int t, int start, int end)
{
    int a=k90_limit((t-start)*256/(end-start),256);
    return (a*a*(768-2*a)+32768)/65536;
}
static void k90_clear(int height,uint32_t color)
{
    for (int y=0;y<height;y++)
        for (int x=0;x<K90_W;x++) k90_buf[y][x]=color;
}
static void k90_copy(int left,int top,int wide,int high,int destx,int desty)
{
    if (destx<0 || desty<0 || destx+wide>(int)SCREEN.width || desty+high>(int)SCREEN.height ||
        left<0 || top<0 || left+wide>K90_W || top+high>K90_H || !SCREEN.base) return;
    for (int y=0;y<high;y++) {
        volatile uint32_t *line = (volatile uint32_t *)(uintptr_t)
            (SCREEN.base + (uint64_t)(desty+y)*SCREEN.stride) + destx;
        const uint32_t *src = &k90_buf[top+y][left];
        for (int x=0;x<wide;x++) line[x]=src[x];
    }
}
static void k90_px(int x,int y,uint32_t color,int a)
{
    if ((unsigned)x<K90_W && (unsigned)y<K90_H && a>0)
        k90_buf[y][x]=ui_blend(k90_buf[y][x],color,(uint32_t)a);
}
/* Subpixel additive strokes use 8.8 coordinates. */
static void k90_splat(int sx,int sy,uint32_t c,int a)
{
    if ((unsigned)sx >= (K90_W-1)*256u || (unsigned)sy >= (K90_H-1)*256u || a<=0) return;
    int x=sx/256,y=sy/256,dx=sx%256,dy=sy%256;
    k90_px(x,  y,  c,(a*(256-dx)*(256-dy)+32768)/65536);
    k90_px(x+1,y,  c,(a*dx*(256-dy)+32768)/65536);
    k90_px(x,  y+1,c,(a*(256-dx)*dy+32768)/65536);
    k90_px(x+1,y+1,c,(a*dx*dy+32768)/65536);
}
static void k90_stroke(int x0,int y0,int x1,int y1,uint32_t c,int a)
{
    int dx=x1-x0,dy=y1-y0;
    int ax=dx<0?-dx:dx,ay=dy<0?-dy:dy;
    int n=1+(ax>ay?ax:ay)/218;
    for(int j=0;j<n;j++) k90_splat(x0+dx*j/n,y0+dy*j/n,c,a);
}
static void k90_glow(int x,int y,int radius,uint32_t color,int alpha)
{
    if(alpha<=0 || radius<1) return;
    int r2=radius*radius;
    for(int ry=-radius;ry<=radius;ry++){
        int v=r2-ry*ry;
        for(int rx=-radius;rx<=radius;rx++){
            int d=v-rx*rx;
            if(d<=0)continue;
            int a=(d*256)/r2;
            k90_px(x+rx,y+ry,color,((a*a>>8)*a>>8)*alpha>>8);
        }
    }
}
static void k90_bead(int x,int y,int r,uint32_t color,int a)
{
    for(int v=-r;v<=r;v++)for(int u=-r;u<=r;u++){
        int e=k90_limit((r*r-u*u-v*v)*128/r+128,256);
        k90_px(x+u,y+v,color,a*e/256);
    }
}
static void k90_box(int x0,int y0,int w,int h,int r,int thick,
                    uint32_t fill,uint32_t edge,uint32_t right)
{
    /* Continuous corners, a two-tone horizontal surface and one AA border. */
    for(int y=0;y<h;y++){
        int ry=y<r?r-1-y:y>=h-r?y-(h-r):0;
        for(int x=0;x<w;x++){
            int rx=x<r?r-1-x:x>=w-r?x-(w-r):0;
            int dd=r*r-ry*ry-rx*rx;
            if(dd<0)continue;
            int aa=k90_limit(dd*128/r,256);
            int inside=k90_limit((dd-thick*(2*r-thick))*128/r,256);
            uint32_t base=ui_blend(fill,right,(uint32_t)(x*256/w));
            k90_px(x0+x,y0+y,thick?ui_blend(edge,base,inside):base,aa);
        }
    }
}
static void k90_stamp(const struct k90_mask *m,int cx,int cy,uint32_t tint,int opacity,int shine)
{
    if(opacity<=0)return;
    const uint16_t *p=m->data;
    int x0=cx-m->w/2, y0=cy-m->h/2, len=m->w*m->h;
    for(int pos=0;pos<len;){
        unsigned code=*p++;
        int n=code&4095,alpha=((int)(code>>12)*opacity+7)/15;
        if(alpha){
            int x=pos%m->w,y=pos/m->w;
            for(int i=0;i<n;i++){
                uint32_t c=tint;
                if(shine>=0){
                    int h=256*y/m->h, v=shine-(x0+x-371)-h*3/4;
                    if(v<0)v=-v;
                    int hot=k90_limit(256-v*3,256);
                    c=ui_blend(0xe3eeff,0xffffff,k90_limit((shine-270)*2,256));
                    c=ui_blend(c,0xffffff,hot);
                }
                k90_px(x0+x,y0+y,c,alpha);
                if(++x==m->w){x=0;y++;}
            }
        }
        pos+=n;
    }
}
static void k90_mark(const struct k90_mask *m,int cx,int cy,uint32_t color,int a)
{
    k90_stamp(m,cx,cy,color,a,-1);
}
/* A rolling digit lives in its own soft-edged window. Adjacent numerals
 * never overlap, even when the renderer misses the start of a second. */
static void k90_digit(const struct k90_mask *m,int cx,int cy,int offset)
{
    const uint16_t *p=m->data;
    int ox=cx-m->w/2,oy=cy-m->h/2+offset;
    int len=m->w*m->h;
    for(int pos=0;pos<len;){
        int code=*p++,count=code&4095,a=((code>>12)*256+7)/15;
        if(a){
            int x=pos%m->w,y=pos/m->w;
            for(int i=0;i<count;i++){
                int v=oy+y-cy;
                if(v<0)v=-v;
                int weight=k90_limit((89-v)*12,256);
                k90_px(ox+x,oy+y,0xf3f7ff,a*weight/256);
                if(++x==m->w){x=0;y++;}
            }
        }
        pos+=count;
    }
}
static void k90_arc(int cx,int cy,int radius,int start,int count,int thickness,uint32_t c,int a)
{
    /* Clockwise tick zero is at the top. */
    for(int r=radius;r<radius+thickness;r++){
        int x=cx*256+k90_sin(start)*r/16, y=cy*256-k90_cos(start)*r/16;
        for(int i=1;i<=count;i++){
            int xx=cx*256+k90_sin(start+i)*r/16,yy=cy*256-k90_cos(start+i)*r/16;
            k90_stroke(x,y,xx,yy,c,a); x=xx;y=yy;
        }
    }
}
/* The same family of travelling, deformed closed curves is used in the dial
 * and in the OS wordmark. Each strand has its own wave phase and hue. */
static void k90_ribbons(int cx,int cy,int radius,int depth,int t,int warm,int opacity,int count)
{
    if(opacity<=0)return;
    int theta=t*11/64;
    for(int j=0;j<count;j++){
        int layer=256*j/(count-1), phase=theta+layer*2;
        int ox=0,oy=0;
        for(int i=0;i<=512;i++){
            int a=i*2;
            int bend=k90_sin(3*a+phase)+k90_sin(2*a-2*theta+layer)/2+
                k90_cos(5*a+theta-layer)/3;
            int r=radius*256+bend*depth/16;
            int x=cx*256+k90_sin(a)*r/4096;
            int y=cy*256-k90_cos(a)*r/4096;
            int v=(k90_sin(a+theta+layer)+4096)/32;
            int lit=(k90_cos(2*a-phase+3*layer)+4096)/32;
            uint32_t blue=ui_blend(0x6854ff,0x23e7fd,v);
            uint32_t fire=ui_blend(0xe8448e,0xffbe53,v);
            uint32_t c=ui_blend(blue,fire,warm);
            int front=(j%9==0 || j==count-1);
            if(front)c=ui_blend(c,0xf6ffff,lit/2);
            int alpha=(front?103+lit/2:31+lit/5)*opacity/256;
            if(i)k90_stroke(ox,oy,x,y,c,alpha);
            if(i && front){
                k90_stroke(ox,oy+201,x,y+201,c,alpha*2/3);
                if(lit>140)k90_stroke(ox+209,oy,x+209,y,c,alpha/3);
            }
            ox=x;oy=y;
        }
    }
}
/* Two samples on each path form a tiny variable-length motion trail.
 * Use the same time parameter for particle phase, curvature and luminosity. */
static void k90_particle(const int16_t src[2],const int16_t dst[2],
                         int phase,int q,int *px,int *py)
{
    int f=q*(256-q)/64;
    int x=k90_mix(src[0],dst[0],q),y=k90_mix(src[1],dst[1],q);
    int a=(phase+q*2)&1023;
    *px=500+x+f*(k90_cos(a)/64+40-y/3)/256;
    *py=368+y+f*(k90_sin(a)/74-26+x/4)/256;
}
static void k90_swarm(const int16_t src[][2],const int16_t dst[][2],int t,int sweep)
{
    if(t<=0 || t>=256)return;
    int power=t*(256-t)/64;
    uint32_t core=sweep==0?0x3352cf:sweep==1?0x127beb:0x4797ff;
    k90_glow(500,365,325,core,power/5);
    for(int i=0;i<960;i++){
        int q=k90_curve(t,(i*47)%52,204+(i*23)%52);
        int f=q*(256-q)/64;
        if(!f)continue;
        int phase=i*311+sweep*97,px,py;
        k90_particle(src[i],dst[i],phase,q,&px,&py);
        uint32_t c=ui_blend(0x67bdff,0xffffff,(i*73)%256);
        if(i%3!=0){
            int tailx,taily;
            k90_particle(src[i],dst[i],phase,q>7?q-7:0,&tailx,&taily);
            k90_stroke(tailx*256,taily*256,px*256,py*256,c,f/(3+i%3));
        }
        if(i%9==0)k90_glow(px,py,11,c,f/2);
        k90_bead(px,py,(i%7==0)?2:1,c,f);
    }
}
static void k90_intro(int ms)
{
    /* 0.00–0.94 WC, 0.94–1.56 dissolve into AIOS, 2.06–2.75
     * Harmony light cue, interrupted at the midpoint by the apple reveal. */
    int t=k90_limit(ms,K90_INTRO_MS);
    int u=k90_curve(t,900,1560),v=k90_curve(t,2070,2780),w=k90_curve(t,3200,4060);
    int a=k90_curve(t,125,415)-k90_curve(t,952,1300);
    int b=k90_curve(t,1160,1540)-k90_curve(t,2110,2500);
    int c=k90_curve(t,2350,2780)-k90_curve(t,3200,3620);
    int d=k90_curve(t,3460,4020);
    k90_clear(K90_H,0);
    /* Carry the orange selector down to the splash centre. Erase only
     * the exposed rows when a frame drops or a second press skips ahead. */
    static int prior_top=887;
    int land=k90_curve(t,0,405);
    int top=291+596*land/256;
    if(top>prior_top)ui_fill(178,prior_top,800,top-prior_top,UI_BLACK);
    prior_top=top;
    if(land<256){
        int vis=256-land;
        k90_glow(500,368,355,0xff6626,vis/3);
        k90_ribbons(500,368,250-land/5,44-land/8,t+2570,vis,vis,42);
        k90_arc(500,368,176+land/4,0,1024-4*land,4,0xffc99e,vis);
    }
    if(a>0){
        int dy=(256-k90_curve(t,0,510))/7-u/6;
        k90_mark(&k_restroom,500,302+dy,0xf3f8ff,a);
        k90_mark(&k_wc,500,542+dy,0xffffff,k90_limit(2*a-70,256));
    }
    if(b>0){
        int dy=(256-u)/11-v/14;
        int shine=(t-1160)*3/5;
        int light=k90_curve(t,1250,1580)-k90_curve(t,1700,2040);
        int sx=371+shine-96;
        if(light>0)k90_glow(sx,368+dy,165,0x265fc6,light/6);
        k90_stamp(K90_USE_AITO?&k_aito:&k_aios,500,368+dy,0xffffff,b,shine);
    }
    int light=k90_curve(t,2150,2810)-k90_curve(t,3230,4080);
    if(light>0){
        int r=k90_mix(65,257,v)-w*3/5;
        k90_glow(500,368,344,0x0c50eb,light/4);
        k90_ribbons(500,368,r,9+(256-v)/6+w/8,t*2,0,light,21);
        int ang=(t-2130)*11/10;
        for(int i=0;i<5;i++){
            int p=ang-i*8;
            int x=500+k90_sin(p)*r/4096,y=368-k90_cos(p)*r/4096;
            k90_glow(x,y,63,0x2574ff,light/(2+i));
            k90_glow(x,y,19,0x90ffff,light/(1+i));
            if(!i)k90_bead(x,y,5,0xffffff,light);
        }
    }
    if(c>0){
        int gap=(256-v)/3+w/2;
        k90_mark(&k_harmony,435-gap,368,0xffffff,c);
        k90_mark(&k_os,666+gap,361,0xffffff,c);
        int half=28*k90_curve(t,2650,3000)/256;
        for(int i=-half;i<=half;i++) for(int j=0;j<6;j++) k90_px(644+i+gap,412+j,0x347cff,c);
        k90_glow(644+gap,415,72,0x136bff,c/3);
    }
    if(d>0){
        k90_glow(500,368,241,0x79b8ff,d*(256-d)/144);
        k90_mark(&k_fruit,500,368+(256-d)/13,0xffffff,d);
    }
    const int16_t (*badge)[2]=K90_USE_AITO?pts_aito:pts_aios;
    k90_swarm(pts_wc,badge,u,0);
    k90_swarm(badge,pts_harmony,v,1);
    k90_swarm(pts_harmony,pts_apple,w,2);
    k90_copy(100,0,800,736,178,top);
}
/* Called by the existing log/milestone watcher. No false home screen and no
 * writes once the display has been handed to WindowServer. */
static void k90_progress(int pct,const char *stage,const char *log,uint32_t len)
{
    if(!UI_BOOT.active){
        UI_BOOT.active=1; UI_BOOT.pct=-1;
        UI_BOOT.t0=READ_SYSREG(CNTVCT_EL0);
        UI_BOOT.last_tick=UI_BOOT.t0;
        UI_BOOT.last_len=~0u;
    }
    if(log)UI_BOOT.last_len=len;
    UI_BOOT.stage=stage;
    pct=k90_limit(pct,100);
    if(pct<=UI_BOOT.pct)return;
    UI_BOOT.pct=pct;
    if(pct>=100)return;
    int fill=4*pct;
    ui_round_rect(378,1550,400,10,5,0,0x27292e,0x27292e,0);
    if(fill>=10)ui_round_rect(378,1550,fill,10,5,0,0xfafafa,0xfafafa,0x27292e);
}
#endif
