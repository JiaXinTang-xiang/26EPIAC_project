#include "chassis_odometry.h"
#include <math.h>
#include <stdio.h>

static unsigned failures;
static void check(int ok, const char *name)
{
    if (!ok) { ++failures; printf("FAIL %s\n", name); }
}
static void add_motion(int32_t p[4], float forward_mm, float left_mm)
{
    const float scale=51200.0f/(80.0f*3.1415926536f);
    int32_t plus=(int32_t)lroundf((forward_mm+left_mm)*scale);
    int32_t minus=(int32_t)lroundf((forward_mm-left_mm)*scale);
    p[0]-=plus;p[1]-=minus;p[2]+=plus;p[3]+=minus;
}

int main(void)
{
    ChassisOdometry o={0};
    int32_t p[4]={0};
    float f,l;
    ChassisOdometry_Reset(&o,1200.0f,400.0f,0.0f,30.0f,p);
    add_motion(p,1000.0f,0.0f);
    ChassisOdometry_Update(&o,p,30.0f,80.0f,51200.0f);
    check(fabsf(o.x_mm-1200.0f)<0.01f&&fabsf(o.y_mm-1400.0f)<0.01f,
          "forward at map north updates Y but not X");
    add_motion(p,0.0f,100.0f);
    ChassisOdometry_Update(&o,p,30.0f,80.0f,51200.0f);
    check(fabsf(o.x_mm-1100.0f)<0.01f&&fabsf(o.y_mm-1400.0f)<0.01f,
          "left shift at map north updates negative X");
    ChassisOdometry_Update(&o,p,120.0f,80.0f,51200.0f);
    add_motion(p,200.0f,0.0f);
    ChassisOdometry_Update(&o,p,120.0f,80.0f,51200.0f);
    check(fabsf(o.x_mm-900.0f)<0.01f&&fabsf(o.y_mm-1400.0f)<0.01f&&
          fabsf(o.heading_deg-90.0f)<0.01f,
          "CCW quarter turn makes subsequent forward motion move toward map west");
    ChassisOdometry_TargetError(&o,800.0f,1420.0f,90.0f,&f,&l);
    check(fabsf(f-100.0f)<0.01f&&fabsf(l+20.0f)<0.01f,
          "map target projects to forward and left corrections with correct signs");
    ChassisOdometry_Reset(&o,2250.0f,2250.0f,180.0f,-20.0f,p);
    add_motion(p,100.0f,0.0f);
    ChassisOdometry_Update(&o,p,-20.0f,80.0f,51200.0f);
    check(fabsf(o.y_mm-2150.0f)<0.01f,
          "start1 south-facing forward motion decreases map Y");
    ChassisOdometry_Reset(&o,0.0f,0.0f,0.0f,179.0f,p);
    ChassisOdometry_Update(&o,p,-179.0f,80.0f,51200.0f);
    check(fabsf(o.heading_deg-2.0f)<0.01f,
          "JY62 heading crosses plus/minus 180 without a false full rotation");
    check(fabsf(ChassisOdometry_ImuTarget(&o, 2.0f) + 179.0f) < 0.01f &&
          fabsf(ChassisOdometry_MapHeading(&o, -179.0f) - 2.0f) < 0.01f,
          "map and IMU heading conversions are inverse across the wrap");
    f = 10.0f; l = 0.0f;
    ChassisOdometry_ToBody(0.0f, 30.0f, &f, &l);
    check(fabsf(f - 8.660254f) < 0.01f && fabsf(l + 5.0f) < 0.01f,
          "northbound motion includes a body-right component when the chassis points northwest");
    printf("odometry checks: %u failures; encoder-only translation is not ground truth\n",failures);
    return failures ? 1 : 0;
}
