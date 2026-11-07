/* 电脑独立测试：只链接Algorithm，不需要HAL/FreeRTOS/CAN替身，不加入Keil。 */
#include "trapezoid_profile.h"
#include <math.h>
#include <stdio.h>

static unsigned checks, failures;
static void check(int ok, const char *name)
{
    checks++;
    if (!ok) { failures++; printf("FAIL %s\n", name); }
}

/* 拆分前Runmap_PlanSpeed的公式快照：只用于证明迁移前后逐步输出一致。
 * 用独立速度/时间状态，不调用新模块；生产工程中不保留第二份算法。
 */
static float original_update(float *speed, uint32_t *last, const TrapezoidProfileConfig *p,
                              float remaining, float max_rpm, float diameter, uint32_t now)
{
    float dt=(float)(uint32_t)(now-*last)*0.001f;
    float unit=3.1415926536f*diameter/60.0f;
    float maximum=max_rpm*unit, creep=p->approach_rpm*unit;
    float distance=remaining-p->arrival_mm, target, change;
    *last=now;
    if(dt>0.05f)dt=0.05f;
    if(distance<0.0f)distance=0.0f;
    target=sqrtf(2.0f*p->decel_mm_s2*distance);
    if(target>maximum)target=maximum;
    if(creep>maximum)creep=maximum;
    if(target<creep)target=creep;
    if(*speed<target){
        change=p->accel_mm_s2*dt;*speed+=change;
        if(*speed>target)*speed=target;
    }else{
        change=p->decel_mm_s2*dt;*speed-=change;
        if(*speed<target)*speed=target;
    }
    return *speed/unit;
}

static void equivalence_tests(void)
{
    const uint32_t intervals[]={0,1,2,10,20,31,50,51,100,250};
    const float limits[]={70,30,3,100};
    for(unsigned scenario=0;scenario<8;scenario++)
    {
        TrapezoidProfile state;
        TrapezoidProfileConfig config={scenario<4?200.0f:90.0f,scenario<4?200.0f:350.0f,5,5,0};
        float previous_speed=0, max_rpm=limits[scenario%4], diameter=scenario<4?80.0f:65.0f;
        uint32_t now=scenario<4?0U:UINT32_MAX-40U, previous_tick=now;
        TrapezoidProfile_Reset(&state,now);
        for(unsigned i=0;i<400;i++)
        {
            now+=intervals[i%10];
            /* 覆盖加速、巡航、制动、末端，及距离反馈跳变/恢复。 */
            float remaining=i<100?1700.0f:(i<250?(250.0f-i)*2.0f:(i<300?5.1f:900.0f));
            float expected=original_update(&previous_speed,&previous_tick,&config,remaining,max_rpm,diameter,now);
            float actual=TrapezoidProfile_Update(&state,&config,remaining,max_rpm,diameter,now);
            check(fabsf(actual-expected)<0.000001f,"extracted profile matches original per-step output");
            check(actual>=0 && actual<=max_rpm+0.00001f,"output remains an unsigned RPM magnitude within this leg ceiling");
        }
    }
}

static void interface_tests(void)
{
    TrapezoidProfile a,b;
    const TrapezoidProfileConfig config={200,200,5,5,0};
    const float unit=3.1415926536f*80.0f/60.0f;
    TrapezoidProfile_Reset(&a,100);
    check(a.speed_mm_s==0 && a.last_tick_ms==100,"reset initializes speed and caller-provided time");
    check(TrapezoidProfile_Update(&a,&config,1000,70,80,100)==0,"same-tick update does not invent elapsed time");
    float rpm=TrapezoidProfile_Update(&a,&config,1000,70,80,120);
    check(fabsf(rpm*unit-4.0f)<0.00001f,"20ms at 200mm/s2 gives the original 4mm/s increment");
    TrapezoidProfile_Reset(&b,120);
    TrapezoidProfile_Update(&b,&config,1000,30,80,140);
    check(a.last_tick_ms==120 && fabsf(a.speed_mm_s-4)<0.00001f,"second instance cannot overwrite the first planner state");
    TrapezoidProfile_Update(&a,&config,1000,70,80,1000);
    check(fabsf(a.speed_mm_s-14)<0.00001f,"late update retains original 50ms slew step, not a motion timeout");
    TrapezoidProfile_Reset(&a,1000);
    rpm=TrapezoidProfile_Update(&a,&config,1000,70,80,1020);
    check(fabsf(rpm*unit-4)<0.00001f,"reset after pause restarts from zero rather than old cruise speed");
    for(unsigned i=0;i<200;i++)rpm=TrapezoidProfile_Update(&a,&config,5.1f,70,80,1040+i*20);
    check(fabsf(rpm-5)<0.00001f,"end approach keeps original five-RPM creep instead of claiming automatic arrival");
    TrapezoidProfile_Reset(&b,UINT32_MAX-9U);
    rpm=TrapezoidProfile_Update(&b,&config,1000,70,80,10);
    check(fabsf(rpm*unit-4)<0.00001f,"uint32 millisecond wrap retains correct elapsed time");
}

/* 在相同距离下验证带延迟的速度上限，覆盖刹车距离和延迟距离的合计。 */
static void braking_delay_test(void)
{
    TrapezoidProfile a = {0.0f, 0U}, b = {0.0f, 0U};
    TrapezoidProfileConfig config = {250.0f, 250.0f, 5.0f, 8.0f, 0.0f};
    for (uint32_t now = 20U; now <= 2000U; now += 20U)
        TrapezoidProfile_Update(&a, &config, 80.0f, 100.0f, 80.0f, now);
    config.brake_delay_s = 0.12f;
    for (uint32_t now = 20U; now <= 2000U; now += 20U)
        TrapezoidProfile_Update(&b, &config, 80.0f, 100.0f, 80.0f, now);
    check(b.speed_mm_s < a.speed_mm_s &&
          fabsf(b.speed_mm_s * config.brake_delay_s +
                b.speed_mm_s * b.speed_mm_s / (2.0f * config.decel_mm_s2) - 72.0f) < 0.01f,
          "braking speed leaves distance for the configured response delay");
}

int main(void)
{
    equivalence_tests();interface_tests();braking_delay_test();
    printf("%u independent profile checks, %u failures; no HAL/RTOS dependency\n",checks,failures);
    return failures?1:0;
}
