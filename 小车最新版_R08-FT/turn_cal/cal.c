#include "cal.h"

static void enter(Cal *c,Phase p,uint32_t now)
{
    c->phase=p;
    c->held=c->since=now;
}
static void end(Cal *c,uint32_t now,const char *why)
{
    c->left=c->right=0;
    c->reason=why;
    enter(c,SETTLE,now);
}
static int32_t mag(int32_t x) { return x<0 ? -x : x; }

void step(Cal *c,uint32_t now,uint8_t mask,bool clear,bool abort_run,int32_t l,int32_t r)
{
    if(c->phase==LOCKED) return;
    uint32_t dt=now-c->last;
    c->last=now;
    if(mask!=c->pattern) { c->pattern=mask; c->held=now; }
    uint32_t held=now-c->held, age=now-c->since;
    if(c->phase>=RUN) {
        c->l=(int32_t)((uint32_t)l-(uint32_t)c->base_l);
        c->r=(int32_t)((uint32_t)r-(uint32_t)c->base_r);
    }
    if(c->phase==SETTLE) {
        if(age>=500) enter(c,LOCKED,now);
        return;
    }
    if(abort_run) { end(c,now,"ESTOP"); return; }
    if(c->phase>=COUNTDOWN && (!clear || mask!=0 || dt>50)) {
        end(c,now,!clear?"RANGE":mask?"MASK":"DEADLINE");
        return;
    }
    if(c->phase>=CONFIRM && c->phase<=RELEASE && age>=12000) {
        end(c,now,"CANCEL"); return;
    }
    switch(c->phase) {
    case WHITE:
        if(!clear || dt>50) c->held=now;
        else if(!mask && held>=1200) {
            if(c->mode<PIVOT_L || c->mode>ARC_R) { end(c,now,"MODE"); break; }
            enter(c,CONFIRM,now);
        }
        break;
    case CONFIRM:
        if(mask==255 && held>=600) enter(c,RELEASE,now);
        break;
    case RELEASE:
        if(!clear) c->held=now;
        else if(!mask && held>=800) enter(c,COUNTDOWN,now);
        break;
    case COUNTDOWN:
        if(age>=5000) {
            bool left=c->mode==PIVOT_L || c->mode==ARC_L;
            bool pivot=c->mode==PIVOT_L || c->mode==PIVOT_R;
            int16_t inner=pivot?-210:200, outer=pivot?210:300;
            c->left=left?inner:outer;
            c->right=left?outer:inner;
            c->base_l=l; c->base_r=r; c->window=now;
            enter(c,RUN,now);
        }
        break;
    case RUN: {
        int32_t limit=(int32_t)dt*12+4;
        if(c->l < -9000 || c->l > 9000 || c->r < -9000 || c->r > 9000 ||
           mag(c->l-c->prev_l)>limit || mag(c->r-c->prev_r)>limit) {
            end(c,now,"RATE"); break;
        }
        c->prev_l=c->l; c->prev_r=c->r;
        int32_t a=c->left<0?-c->l:c->l, b=c->right<0?-c->r:c->r;
        int32_t diff=(c->mode==PIVOT_L || c->mode==ARC_L)?c->r-c->l:c->l-c->r;
        if(a < -25 || b < -25 || diff < -120) end(c,now,"DIRECTION");
        else if(c->mode<=PIVOT_R && mag(a-b)>350) end(c,now,"ASYMMETRY");
        else if(age>=6000 || a>=8000 || b>=8000) end(c,now,"LIMIT");
        else if(diff>=(c->mode<=PIVOT_R?2900:2000) && a>100 && b>100) end(c,now,"TARGET");
        else if(now-c->window>=400) {
            if(a-c->win_l<40 || b-c->win_r<40) end(c,now,"STALL");
            c->window=now; c->win_l=a; c->win_r=b;
        }
        break;
    }
    default: break;
    }
}
