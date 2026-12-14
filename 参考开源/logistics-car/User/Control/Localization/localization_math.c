#include "localization_math.h"

#include <math.h>

#define LOCALIZATION_MATH_PI 3.14159265358979323846f

void LocalizationMath_MecanumBodyDelta(const float wheel_delta_mm[4],
                                        float *dx_body_mm,
                                        float *dy_body_mm)
{
    if ((wheel_delta_mm == 0) || (dx_body_mm == 0) || (dy_body_mm == 0))
    {
        return;
    }

    *dx_body_mm = (wheel_delta_mm[0] + wheel_delta_mm[1] +
                   wheel_delta_mm[2] + wheel_delta_mm[3]) * 0.25f;
    *dy_body_mm = (-wheel_delta_mm[0] + wheel_delta_mm[1] +
                   wheel_delta_mm[2] - wheel_delta_mm[3]) * 0.25f;
}

void LocalizationMath_IntegrateBodyDelta(float *x_mm,
                                          float *y_mm,
                                          float yaw_deg,
                                          float dx_body_mm,
                                          float dy_body_mm)
{
    float yaw_rad;
    float cos_yaw;
    float sin_yaw;

    if ((x_mm == 0) || (y_mm == 0))
    {
        return;
    }

    yaw_rad = yaw_deg * LOCALIZATION_MATH_PI / 180.0f;
    cos_yaw = cosf(yaw_rad);
    sin_yaw = sinf(yaw_rad);
    *x_mm += dx_body_mm * cos_yaw - dy_body_mm * sin_yaw;
    *y_mm += dx_body_mm * sin_yaw + dy_body_mm * cos_yaw;
}

float LocalizationMath_UnwrapAngleDeg(float previous_deg,
                                       float current_deg)
{
    float delta = current_deg - previous_deg;

    while (delta > 180.0f)
    {
        delta -= 360.0f;
    }
    while (delta <= -180.0f)
    {
        delta += 360.0f;
    }
    return delta;
}
