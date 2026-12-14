#ifndef LOCALIZATION_MATH_H
#define LOCALIZATION_MATH_H

void LocalizationMath_MecanumBodyDelta(const float wheel_delta_mm[4],
                                        float *dx_body_mm,
                                        float *dy_body_mm);
void LocalizationMath_IntegrateBodyDelta(float *x_mm,
                                          float *y_mm,
                                          float yaw_deg,
                                          float dx_body_mm,
                                          float dy_body_mm);
float LocalizationMath_UnwrapAngleDeg(float previous_deg,
                                       float current_deg);

#endif
