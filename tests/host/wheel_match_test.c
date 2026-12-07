#include <assert.h>
#include <stdio.h>
#include "wheel_match.h"
static int four(WheelMatch *s,int cmd,int l,int r){
 int trim=0;*s=(WheelMatch){0};for(int i=0;i<4;i++){
 trim=WheelMatch_Update(s,cmd,cmd,l,r);if(i<3)assert(trim==0);}
 return trim;
}
static int start_tick(WheelStartAssist *s, int prev, int cmd, int16_t dl, int16_t dr,
                      int expect_left, int expect_right)
{
    int left = cmd, right = cmd;
    int boost = WheelStartAssist_Apply(s, prev, cmd, dl, dr, &left, &right);
    assert(left == cmd + expect_left && right == cmd + expect_right);
    assert(boost == expect_left + expect_right);
    return boost;
}

static void test_start_assist(int sign, int left_still)
{
    WheelStartAssist s = {0};
    int cmd = sign * 600;
    int dl = left_still ? 0 : sign * 80;
    int dr = left_still ? -sign * 80 : 0;
    for (int tick = 1; tick <= 30; ++tick) {
        int boost = 0;
        if (tick >= 4 && tick < 20) {
            boost = (tick - 3) * 40;
            if (boost > 200) boost = 200;
        }
        start_tick(&s, cmd, cmd, dl, dr, left_still ? sign * boost : 0,
                   left_still ? 0 : sign * boost);
        assert(s.budget_limited == (tick >= 20));
    }
    /* Brief loss of evidence or a PWM dip cannot restart an exhausted pulse. */
    start_tick(&s, cmd, 200 * sign, dl, dr, 0, 0);
    assert(!s.budget_limited);
    start_tick(&s, cmd, cmd, 0, 0, 0, 0);
    for (int i = 0; i < 8; ++i) start_tick(&s, cmd, cmd, dl, dr, 0, 0);
    start_tick(&s, cmd, cmd, sign * 80, -sign * 80, 0, 0);
    for (int i = 0; i < 3; ++i) start_tick(&s, cmd, cmd, dl, dr, 0, 0);
    start_tick(&s, cmd, cmd, dl, dr, left_still ? 40 * sign : 0, left_still ? 0 : 40 * sign);
    /* First meaningful motion removes the boost, even below re-arm speed. */
    start_tick(&s, cmd, cmd, sign * 6, -sign * 6, 0, 0);
    start_tick(&s, cmd, -cmd, dl, dr, 0, 0);
    assert(s.wheel == WHEEL_START_IDLE && s.used_ticks == 0);
    for (int i = 0; i < 6; ++i) {
        start_tick(&s, cmd, cmd, -dl, -dr, 0, 0);
        start_tick(&s, cmd, cmd, 0, 0, 0, 0);
        start_tick(&s, cmd, cmd, sign * 5, 0, 0, 0);
        start_tick(&s, cmd, sign * 1801, dl, dr, 0, 0);
        start_tick(&s, sign * 299, cmd, dl, dr, 0, 0);
        start_tick(&s, cmd, 0, dl, dr, 0, 0);
        assert(s.qualifying_ticks == 0);
    }
}

static void test_start_effort_window(int sign, int left_still)
{
    const int efforts[] = {300, 524, 1001, 1330, 1682, 1800};
    const int dl = left_still ? 0 : sign * 50;
    const int dr = left_still ? -sign * 50 : 0;
    for (unsigned i = 0; i < sizeof(efforts) / sizeof(efforts[0]); ++i) {
        WheelStartAssist s = {0};
        int cmd = sign * efforts[i];
        for (int tick = 0; tick < 3; ++tick) start_tick(&s, cmd, cmd, dl, dr, 0, 0);
        start_tick(&s, cmd, cmd, dl, dr, left_still ? 40 * sign : 0, left_still ? 0 : 40 * sign);
        start_tick(&s, cmd, 1801 * sign, dl, dr, 0, 0);
        start_tick(&s, 1801 * sign, cmd, dl, dr, 0, 0);
        assert(s.qualifying_ticks == 0);
    }
}

static void test_start_reserve(int sign, int left_still)
{
    WheelStartAssist s = {0};
    const int low = sign * 549, high = sign * 550;
    const int dl = left_still ? 0 : sign * 80;
    const int dr = left_still ? -sign * 80 : 0;
    for (int tick = 1; tick <= 18; ++tick) {
        int boost = (tick >= 4 && tick <= 11) ? (tick - 3) * 40 : 0;
        if (boost > 200) boost = 200;
        start_tick(&s, low, low, dl, dr, left_still ? sign * boost : 0,
                   left_still ? 0 : sign * boost);
        assert(s.reserve_held == (tick > 11) && !s.budget_limited);
    }
    /* Crossing the threshold for one command cannot release the second half. */
    start_tick(&s, low, high, dl, dr, 0, 0);
    assert(s.reserve_held && s.used_ticks == 8);
    for (int i = 0; i < 3; ++i) start_tick(&s, high, high, dl, dr, 0, 0);
    assert(!s.reserve_held && !s.budget_limited);
    start_tick(&s, high, high, dl, dr, left_still ? sign * 40 : 0,
               left_still ? 0 : sign * 40);
    start_tick(&s, high, low, dl, dr, 0, 0);
    assert(s.reserve_held && s.used_ticks == 9);
    for (int tick = 1; tick <= 11; ++tick) {
        int boost = (tick >= 4 && tick <= 10) ? (tick - 3) * 40 : 0;
        if (boost > 200) boost = 200;
        start_tick(&s, high, high, dl, dr, left_still ? sign * boost : 0,
                   left_still ? 0 : sign * boost);
    }
    assert(s.used_ticks == 16 && s.budget_limited && !s.reserve_held);
}

static void test_same_direction_restart(int sign, int left_still)
{
    WheelStartAssist s = {0};
    const int drive = sign * 600, low = sign * 299;
    const int dl = left_still ? 0 : sign * 80;
    const int dr = left_still ? -sign * 80 : 0;
    /* Start with all 16 ticks spent. The other tests exercise the pulse ramp. */
    s.wheel = left_still ? WHEEL_START_LEFT : WHEEL_START_RIGHT;
    s.used_ticks = 16;
    for (int i = 0; i < 40; ++i) {
        start_tick(&s, drive, drive, dl, dr, 0, 0);
        assert(s.budget_limited && !s.rearmed_at_rest);
        start_tick(&s, drive, drive, 0, 0, 0, 0);
        start_tick(&s, low, low, dl, dr, 0, 0);
        assert(s.rest_ticks == 0 && s.used_ticks == 16);
    }
    for (int i = 0; i < 29; ++i) start_tick(&s, low, low, 0, 0, 0, 0);
    assert(s.rest_ticks == 29 && s.used_ticks == 16);
    start_tick(&s, low, low, left_still ? 3 : 0, left_still ? 0 : -3, 0, 0);
    assert(s.rest_ticks == 0 && s.used_ticks == 16);
    start_tick(&s, sign * 300, low, 0, 0, 0, 0);
    assert(s.rest_ticks == 0);
    for (int i = 1; i <= 30; ++i) {
        start_tick(&s, low, low, 2, -2, 0, 0);
        assert(s.rearmed_at_rest == (i == 30));
    }
    assert(s.used_ticks == 0 && s.wheel == WHEEL_START_IDLE);
    for (int i = 0; i < 40; ++i) {
        start_tick(&s, low, low, 0, 0, 0, 0);
        assert(!s.rearmed_at_rest);
    }
    start_tick(&s, low, drive, dl, dr, 0, 0);
    for (int i = 0; i < 3; ++i) start_tick(&s, drive, drive, dl, dr, 0, 0);
    start_tick(&s, drive, drive, dl, dr, left_still ? sign * 40 : 0,
               left_still ? 0 : sign * 40);
}

static void test_running_trim(int sign, int fast_left)
{
    WheelMatch s = {0};
    const int cmd = sign * 1400;
    int side = fast_left ? 1 : -1;
    int dl = fast_left ? sign * 100 : 0;
    int dr = fast_left ? 0 : -sign * 100;
    assert(four(&s, cmd, dl, dr) == side * 112);

    dl = sign * (fast_left ? 100 : 80);
    dr = -sign * (fast_left ? 80 : 100);
    for (int tick = 1; tick <= 4; ++tick) {
        int trim = WheelMatch_Update(&s, cmd, cmd, dl, dr);
        assert(trim == side * (tick < 4 ? 56 : 84));
    }
    dl = sign * (fast_left ? 100 : 75);
    dr = -sign * (fast_left ? 75 : 100);
    int trim = WheelMatch_Update(&s, cmd, cmd, dl, dr);
    assert(trim == side * 112);
    int left, right;
    WheelMatch_Mix(cmd, trim, s.both_ticks, &left, &right);
    assert(left == cmd - sign * trim && right == cmd + sign * trim);
}

int main(void){
 WheelMatch s={0};
 for(int k=-1;k<=1;k+=2){
 test_start_assist(k, 0);
 test_start_assist(k, 1);
 test_start_effort_window(k, 0);
 test_start_effort_window(k, 1);
 test_start_reserve(k, 0);
 test_start_reserve(k, 1);
 test_same_direction_restart(k, 0);
 test_same_direction_restart(k, 1);
 test_running_trim(k, 0);
 test_running_trim(k, 1);
 int left,right;
 for(int side=0;side<2;side++){
   int trim=four(&s,k*600,k*(side?15:50),-k*(side?50:15));
   WheelMatch_Mix(k*600,trim,s.both_ticks,&left,&right);
   assert(left+right==2*k*600 && left==k*(side?648:552) && right==k*(side?552:648));
 }
 for(int i=0;i<5;i++){
   int trim=i==0?four(&s,k*600,k*50,0):WheelMatch_Update(&s,k*600,k*600,k*50,-k*15);
   WheelMatch_Mix(k*600,trim,s.both_ticks,&left,&right);
   assert(left==552*k && right==(i<4?600:648)*k);
 }
 int trim=WheelMatch_Update(&s,k*600,-k*600,k*50,-k*15);
 WheelMatch_Mix(-k*600,trim,s.both_ticks,&left,&right);assert(left==-k*600 && right==left && !s.both_ticks);
 WheelMatch_Mix(k*2250,120,4,&left,&right);assert(left==k*2130 && right==k*2310);
 WheelMatch_Mix(k*2500,120,4,&left,&right);assert(left==k*2380 && right==k*2500);
 assert(four(&s,k*600,k*50,0)==48);
 assert(WheelMatch_Update(&s,k*600,-k*600,k*50,0)==0 && !s.ticks);
 assert(four(&s,k*600,k*15,-k*50)==-48);
 assert(WheelMatch_Update(&s,k*600,k*600,k*50,-k*15)==0 && s.ticks==1);
 assert(four(&s,k*3000,k*200,-k*10)==80);
 assert(four(&s,k*600,k*100,-k*95)==0); /* 5% boundary */
 assert(four(&s,k*600,k*100,-k*91)==9); /* 9%: used to reset the counter */
 assert(four(&s,k*600,k*91,-k*100)==-9);
 assert(four(&s,k*500,-k*50,-k*10)==0);
 assert(four(&s,k*500,k*4,0)==0);
 assert(four(&s,k*4000,k*50,0)==0);
 assert(four(&s,k*200,k*50,0)==0);
 assert(four(&s,k*2000,k*200,-k*10)==120);
 assert(WheelMatch_Update(&s,k*2000,0,k*20,-k*2)==0 && !s.ticks);
 }
 puts("PASS: gated wheel match (both directions, either wheel, limits, release and reversal)");
}
