#include "ring_target_mapper.h"
#include <math.h>

static float RingTargetMapper_ClampFloat(float value, float low, float high)
{
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

static uint32_t RingTargetMapper_ClampPulse(float value, uint32_t low, uint32_t high)
{
  if (value <= (float)low) return low;
  if (value >= (float)high) return high;
  return (uint32_t)lroundf(value);
}

static bool RingTargetMapper_ValidateVisionSample(uint8_t ring,
                                                  const RingTargetVisionSample_t *sample,
                                                  uint32_t now,
                                                  const RingTargetMapperConfig_t *config)
{
  int32_t age;

  if ((sample == NULL) || (config == NULL) || ring < 1U || ring > 3U ||
      !sample->valid || sample->confidence < config->min_confidence ||
      sample->stability_01px > config->max_stability_01px)
  {
    return false;
  }
  age = (int32_t)(now - sample->tick);
  return age >= 0 && (uint32_t)age <= config->max_age_ms;
}

bool RingTargetMapper_Compute(uint8_t ring,
                              const RingTargetVisionSample_t *sample,
                              uint32_t now,
                              const RingTargetMapperConfig_t *config,
                              float fixed_dm,
                              uint32_t fixed_extend,
                              RingTargetMechanicalTarget_t *target)
{
  int index;
  int32_t age;
  float dx;
  float dy;
  float dm;
  float extend;

  if ((sample == NULL) || (config == NULL) || (target == NULL) ||
      !config->enabled || ring < 1U || ring > 3U || !sample->valid ||
      sample->confidence < config->min_confidence ||
      sample->stability_01px > config->max_stability_01px ||
      !isfinite(fixed_dm) || fixed_extend < config->extend_min ||
      fixed_extend > config->extend_max || config->dm_min > config->dm_max ||
      config->extend_min > config->extend_max)
  {
    return false;
  }
  age = (int32_t)(now - sample->tick);
  if (age < 0 || (uint32_t)age > config->max_age_ms) return false;
  index = (int)ring - 1;
  dx = (float)sample->x_px[index] - (float)config->reference_x_px[index];
  dy = (float)sample->y_px[index] - (float)config->reference_y_px[index];
  dm = fixed_dm + dx * config->dm_per_x_px + dy * config->dm_per_y_px;
  extend = (float)fixed_extend + dx * config->extend_per_x_px + dy * config->extend_per_y_px;
  if (!isfinite(dm) || !isfinite(extend)) return false;
  target->dm = RingTargetMapper_ClampFloat(dm, config->dm_min, config->dm_max);
  target->extend = RingTargetMapper_ClampPulse(extend, config->extend_min,
                                                config->extend_max);
  return true;
}

bool RingTargetMapper_ComputeDirect(uint8_t ring,
                                    const RingTargetVisionSample_t *sample,
                                    uint32_t now,
                                    const RingTargetMapperConfig_t *config,
                                    RingTargetMechanicalTarget_t *target)
{
  int index;
  float dm;
  float extend;

  if ((config == NULL) || !config->enabled || !config->direct_enabled ||
      !RingTargetMapper_ValidateVisionSample(ring, sample, now, config) ||
      (target == NULL) || config->dm_min > config->dm_max ||
      config->extend_min > config->extend_max)
  {
    return false;
  }
  index = (int)ring - 1;
  dm = config->dm_bias[index] +
       (float)sample->x_px[index] * config->dm_per_x_px_direct[index] +
       (float)sample->y_px[index] * config->dm_per_y_px_direct[index];
  extend = config->extend_bias[index] +
           (float)sample->x_px[index] * config->extend_per_x_px_direct[index] +
           (float)sample->y_px[index] * config->extend_per_y_px_direct[index];
  if (!isfinite(dm) || !isfinite(extend)) return false;
  target->dm = RingTargetMapper_ClampFloat(dm, config->dm_min, config->dm_max);
  target->extend = RingTargetMapper_ClampPulse(extend, config->extend_min,
                                                config->extend_max);
  return true;
}
