#include "cal.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
static Cal c;
static uint32_t now;
static int32_t l,r;
static void tick(uint8_t m,bool clear,bool kill)
{
    now+=5;
    step(&c,now,m,clear,kill,l,r);
    if(c.phase!=RUN) assert(!c.left&&!c.right);
}
static void hold(uint8_t m,int ms)
{
    for(int t=0;t<ms;t+=5) tick(m,true,false);
}
static void prepare(Mode mode)
{
    c=(Cal){.mode=mode}; l=12432; r=-340; now=0;
    hold(255,6000); assert(c.phase==WHITE);
    hold(0,1300); assert(c.phase==CONFIRM && c.mode==mode);
    hold(15,2100); assert(c.phase==CONFIRM && c.mode==mode);
    hold(255,650); assert(c.phase==RELEASE);
    hold(0,850); assert(c.phase==COUNTDOWN);
}
static void launch(Mode mode)
{
    prepare(mode);
    hold(0,4900); assert(c.phase==COUNTDOWN);
    while(c.phase==COUNTDOWN) tick(0,true,false);
    assert(c.phase==RUN);
}
static void stopped(const char *why)
{
    if(!c.reason || strcmp(c.reason,why)) fprintf(stderr,"mode %d expected %s got %s\n",c.mode,why,c.reason?c.reason:"none");
    assert(c.phase==SETTLE && !strcmp(c.reason,why));
    l+=4; hold(0,500); assert(c.phase==LOCKED && c.l==l-c.base_l);
    int32_t saved=c.l; l+=300; hold(15,2100); hold(255,900); hold(0,8000);
    assert(c.phase==LOCKED && c.l==saved);
}
int main(void)
{
    hold(0,1300); assert(c.phase==SETTLE && !strcmp(c.reason,"MODE"));
    const int a[]={-210,210,200,300}, b[]={210,-210,300,200};
    for(int i=0;i<4;i++) {
        launch((Mode)(i+1));
        assert(c.left==a[i] && c.right==b[i]);
        while(c.phase==RUN) { l+=a[i]/20; r+=b[i]/20; tick(0,true,false); }
        stopped("TARGET");
    }
    prepare(ARC_L); tick(1,true,false); assert(!strcmp(c.reason,"MASK"));
    prepare(PIVOT_L); tick(0,false,false); assert(!strcmp(c.reason,"RANGE"));
    launch(PIVOT_L); tick(0,true,true); stopped("ESTOP");
    launch(PIVOT_L); tick(0,false,false); stopped("RANGE");
    launch(PIVOT_L); hold(0,400); stopped("STALL");
    launch(PIVOT_L); l+=100; tick(0,true,false); stopped("RATE");
    launch(PIVOT_L); l+=35; tick(0,true,false); stopped("DIRECTION");
    launch(PIVOT_L); now+=60; tick(0,true,false); stopped("DEADLINE");
    launch(PIVOT_L);
    while(c.phase==RUN) { l-=10; r+=4; tick(0,true,false); }
    stopped("ASYMMETRY");
    launch(ARC_L);
    while(c.phase==RUN) { l+=3; r+=3; tick(0,true,false); }
    stopped("LIMIT");
    prepare(ARC_L); tick(0,true,true); assert(c.phase==SETTLE);
    puts("PASS 4 modes, fixed mode, interlocks, lockout and fault stops");
}
