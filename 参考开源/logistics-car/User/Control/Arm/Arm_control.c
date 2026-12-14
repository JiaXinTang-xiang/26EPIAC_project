#include "Arm_control.h"
#include "Emm_Transport.h"
#include <stdio.h>
#include <math.h>

#if ARM_LIFT_ACCELERATION < 1 || ARM_LIFT_ACCELERATION > 255
#error "Lift acceleration must enable the EMM V5 ramp (1..255)"
#endif
#if ARM_LIFT_SPEED_RPM < 1 || ARM_LIFT_SPEED_RPM > 5000
#error "Lift speed must be within the EMM V5 range (1..5000 RPM)"
#endif
#if ARM_EXTEND_ACCELERATION < 1 || ARM_EXTEND_ACCELERATION > 255
#error "Extend acceleration must enable the EMM V5 ramp (1..255)"
#endif
#if ARM_EXTEND_SPEED_RPM < 1 || ARM_EXTEND_SPEED_RPM > 5000
#error "Extend speed must be within the EMM V5 range (1..5000 RPM)"
#endif

static uint32_t arm_extend_position;
static uint32_t arm_lift_position;
static bool arm_position_valid;
static bool lift_motion_wait_active;
static uint32_t lift_motion_ready_tick;
static bool extend_motion_wait_active;
static uint32_t extend_motion_ready_tick;
static Arm_Lift_Result_t lift_result = ARM_LIFT_FAILED;
static uint32_t lift_target, lift_start_tick, lift_query_tick, lift_ack_tick;
static uint32_t lift_feedback_log_tick;
static bool lift_accepted;
static bool lift_feedback_logged;
static unsigned lift_arrived_samples;
/* Per-move diagnostics only; these counters never authorize motion. */
static uint32_t lift_response_count, lift_feedback_count;
static uint32_t lift_query_ok_count, lift_query_fail_count;
static uint32_t lift_response_log_tick;
static bool lift_response_logged;

static void Arm_Lift_Start_Profile_Wait(uint32_t distance_pulses)
{
  const float step_seconds = (256U - ARM_LIFT_ACCELERATION) * 0.00005f;
  const float speed = ARM_LIFT_SPEED_RPM * ARM_LIFT_PULSES_PER_REVOLUTION / 60.0f;
  const float acceleration = ARM_LIFT_PULSES_PER_REVOLUTION / (60.0f * step_seconds);
  const float ramp_distance = speed * speed / acceleration;
  float seconds;
  if (distance_pulses == 0U) return;
  if ((float)distance_pulses >= ramp_distance)
    seconds = distance_pulses / speed + speed / acceleration;
  else
    seconds = 2.0f * sqrtf(distance_pulses / acceleration);
  lift_motion_ready_tick = HAL_GetTick() + (uint32_t)ceilf(seconds * 1000.0f) +
      ARM_LIFT_PROFILE_SETTLE_MS;
  lift_motion_wait_active = true;
}

bool Arm_Lift_Is_Motion_Pending(void)
{
  if (lift_motion_wait_active &&
      (int32_t)(HAL_GetTick() - lift_motion_ready_tick) >= 0)
    lift_motion_wait_active = false;
  return lift_motion_wait_active || lift_result == ARM_LIFT_PENDING;
}

static void Arm_Extend_Start_Profile_Wait(uint32_t distance_pulses)
{
  const float speed = ARM_EXTEND_SPEED_RPM * ARM_EXTEND_PULSES_PER_REVOLUTION / 60.0f;
  float seconds = distance_pulses / speed;
  if (distance_pulses == 0U) return;
  if (ARM_EXTEND_ACCELERATION != 0U)
  {
    const float step_seconds = (256U - ARM_EXTEND_ACCELERATION) * 0.00005f;
    const float acceleration = ARM_EXTEND_PULSES_PER_REVOLUTION / (60.0f * step_seconds);
    seconds = (float)distance_pulses >= speed * speed / acceleration
        ? seconds + speed / acceleration
        : 2.0f * sqrtf(distance_pulses / acceleration);
  }
  extend_motion_ready_tick = HAL_GetTick() + (uint32_t)ceilf(seconds * 1000.0f) +
      ARM_EXTEND_PROFILE_SETTLE_MS;
  extend_motion_wait_active = true;
}

bool Arm_Extend_Is_Motion_Pending(void)
{
  if (extend_motion_wait_active &&
      (int32_t)(HAL_GetTick() - extend_motion_ready_tick) >= 0)
    extend_motion_wait_active = false;
  return extend_motion_wait_active;
}

bool Arm_Control_Init(void)
{
  arm_extend_position = 0U;
  arm_lift_position = 0U;
  arm_position_valid = true;
  lift_result = ARM_LIFT_FAILED;
  lift_motion_wait_active = false;
  extend_motion_wait_active = false;

  Emm_V5_Reset_CurPos_To_Zero(ARM_EXTEND_MOTOR_ID);
  Emm_V5_Reset_CurPos_To_Zero(ARM_LIFT_MOTOR_ID);
  
  Emm_V5_En_Control(ARM_EXTEND_MOTOR_ID, true, false);
  Emm_V5_En_Control(ARM_LIFT_MOTOR_ID, true, false);

  return true;
}
/*======================================================相对位置移动========================================================*/
static uint8_t Arm_Reverse_Direction(uint8_t direction)
{
  return (direction == ARM_DIR_CW) ? ARM_DIR_CCW : ARM_DIR_CW;
}

static bool Arm_Move_By(uint8_t motor_id,uint8_t forward_direction,uint16_t speed_rpm,uint32_t max_pulses,uint32_t *current_position,int32_t pulse_delta)
{
  uint8_t direction;
  uint32_t magnitude;
  uint32_t next_position;

  if (!arm_position_valid || (current_position == NULL) ||
      (*current_position > max_pulses))
  {
    return false;
  }

  if (pulse_delta == 0)
  {
    return true;
  }

  if (pulse_delta > 0)
  {
    direction = forward_direction;
    magnitude = (uint32_t)pulse_delta;
    if (magnitude > (max_pulses - *current_position))
    {
      return false;
    }
    next_position = *current_position + magnitude;
  }
  else
  {
    direction = Arm_Reverse_Direction(forward_direction);
    magnitude = (uint32_t)(-(pulse_delta + 1)) + 1U;
    if (magnitude > *current_position)
    {
      return false;
    }
    next_position = *current_position - magnitude;
  }

  uint8_t acceleration = motor_id == ARM_LIFT_MOTOR_ID
      ? ARM_LIFT_ACCELERATION : ARM_EXTEND_ACCELERATION;
  if (!Emm_V5_Pos_Control(motor_id,direction,speed_rpm,acceleration,magnitude,ARM_POSITION_MODE_RELATIVE_TARGET,false))
  {
    return false;
  }

  if (motor_id == ARM_LIFT_MOTOR_ID) Arm_Lift_Start_Profile_Wait(magnitude);
  if (motor_id == ARM_EXTEND_MOTOR_ID) Arm_Extend_Start_Profile_Wait(magnitude);
  *current_position = next_position;
  return true;
}
/*======================================================绝对位置移动========================================================*/
static bool Arm_Move_To(uint8_t motor_id,uint8_t forward_direction,uint16_t speed_rpm,uint32_t max_pulses,uint32_t *current_position,uint32_t target_pulses)
{
  int32_t pulse_delta;

  if ((current_position == NULL) || (target_pulses > max_pulses))
  {
    return false;
  }

  if (target_pulses >= *current_position)
  {
    pulse_delta = (int32_t)(target_pulses - *current_position);
  }
  else
  {
    pulse_delta = -(int32_t)(*current_position - target_pulses);
  }

  return Arm_Move_By(motor_id,forward_direction,speed_rpm,max_pulses,current_position,pulse_delta);
}
/*======================================================机械臂位置移动========================================================*/
bool Arm_Extend_To(uint32_t target_pulses)
{
  return Arm_Move_To(ARM_EXTEND_MOTOR_ID,ARM_EXTEND_FORWARD_DIR,ARM_EXTEND_SPEED_RPM,ARM_EXTEND_MAX_PULSES,&arm_extend_position,target_pulses);
}

bool Arm_Extend_Move(int32_t pulse_delta)
{
  return Arm_Move_By(ARM_EXTEND_MOTOR_ID,ARM_EXTEND_FORWARD_DIR,ARM_EXTEND_SPEED_RPM,ARM_EXTEND_MAX_PULSES,&arm_extend_position,pulse_delta);
}

bool Arm_Lift_To(uint32_t target_pulses)
{
  if (lift_result == ARM_LIFT_PENDING) return false;
  return Arm_Move_To(ARM_LIFT_MOTOR_ID,ARM_LIFT_FORWARD_DIR,ARM_LIFT_SPEED_RPM,ARM_LIFT_MAX_PULSES,&arm_lift_position,target_pulses);
}

bool Arm_Lift_Move(int32_t pulse_delta)
{
  if (lift_result == ARM_LIFT_PENDING) return false;
  return Arm_Move_By(ARM_LIFT_MOTOR_ID,ARM_LIFT_FORWARD_DIR,ARM_LIFT_SPEED_RPM,ARM_LIFT_MAX_PULSES,&arm_lift_position,pulse_delta);
}

bool Arm_Emergency_Stop(void)
{
  bool extend_stop_sent = Emm_V5_Stop_Now(ARM_EXTEND_MOTOR_ID, false);
  bool lift_stop_sent = Emm_V5_Stop_Now(ARM_LIFT_MOTOR_ID, false);

  arm_position_valid = false;
  lift_result = ARM_LIFT_FAILED;
  lift_motion_wait_active = false;
  extend_motion_wait_active = false;
  return extend_stop_sent && lift_stop_sent;
}

bool Arm_Lift_Start_Confirmed(uint32_t target_pulses)
{
  Emm_Motor_Response_t response;
  Emm_Motor_Feedback_t feedback;
  if (!arm_position_valid || lift_result == ARM_LIFT_PENDING ||
      target_pulses > ARM_LIFT_MAX_PULSES) return false;
  /* Consume old observations before sending a new absolute target. */
  (void)Emm_Transport_Take_Response(ARM_LIFT_MOTOR_ID, &response);
  (void)Emm_Transport_Take_Feedback(ARM_LIFT_MOTOR_ID, &feedback);
  if (!Emm_V5_Pos_Control(ARM_LIFT_MOTOR_ID, ARM_LIFT_FORWARD_DIR,
      ARM_LIFT_SPEED_RPM, ARM_LIFT_ACCELERATION, target_pulses, 1U, false))
  {
    printf("[LIFT] command_tx_failed target=%lu\r\n",
           (unsigned long)target_pulses);
    (void)Arm_Emergency_Stop();
    return false;
  }
  Arm_Lift_Start_Profile_Wait(target_pulses >= arm_lift_position
      ? target_pulses - arm_lift_position : arm_lift_position - target_pulses);
  lift_target = target_pulses;
  lift_start_tick = HAL_GetTick();
  lift_query_tick = lift_start_tick - 100U;
  lift_accepted = false;
  lift_arrived_samples = 0U;
  lift_feedback_logged = false;
  lift_response_logged = false;
  lift_response_count = lift_feedback_count = 0U;
  lift_query_ok_count = lift_query_fail_count = 0U;
  lift_result = ARM_LIFT_PENDING;
  /* software_pos is a commanded pulse position, NOT a measurement. */
  printf("[LIFT] start target=%lu software_pos=%lu tx_ok=1 mode=absolute\r\n",
         (unsigned long)lift_target, (unsigned long)arm_lift_position);
  return true;
}

static int64_t Arm_Abs_Counts(int64_t value)
{
  return value < 0 ? -value : value;
}

Arm_Lift_Result_t Arm_Lift_Poll_Confirmed(void)
{
  Emm_Motor_Response_t response;
  Emm_Motor_Feedback_t feedback;
  uint32_t now = HAL_GetTick();
  int64_t expected = (int64_t)lift_target * 65536 / ARM_LIFT_PULSES_PER_REVOLUTION;
  if (ARM_LIFT_FORWARD_DIR == ARM_DIR_CCW) expected = -expected;
  if (lift_result != ARM_LIFT_PENDING) return lift_result;
  if ((uint32_t)(now - lift_start_tick) >= ARM_LIFT_CONFIRM_TIMEOUT_MS)
  {
    const char *reason = !lift_accepted
        ? (lift_feedback_count == 0U ? "missing_ack_and_feedback" : "missing_ack")
        : (lift_feedback_count == 0U ? "missing_feedback" : "arrival_unconfirmed");
    printf("[LIFT] timeout target=%lu ack=%u samples=%u responses=%lu feedback=%lu "
           "query_ok=%lu query_fail=%lu reason=%s\r\n",
           (unsigned long)lift_target, lift_accepted, lift_arrived_samples,
           (unsigned long)lift_response_count, (unsigned long)lift_feedback_count,
           (unsigned long)lift_query_ok_count, (unsigned long)lift_query_fail_count,
           reason);
    (void)Arm_Emergency_Stop();
    return ARM_LIFT_FAILED;
  }
  if (Emm_Transport_Take_Response(ARM_LIFT_MOTOR_ID, &response) && response.valid)
  {
    bool fresh = (int32_t)(response.update_tick - lift_start_tick) >= 0;
    if (fresh) ++lift_response_count;
    if (!lift_response_logged || (uint32_t)(now - lift_response_log_tick) >= 1000U)
    {
      printf("[LIFT] response fn=%02X status=%02X fresh=%u age_ms=%lu\r\n",
             response.function_code, response.status, (unsigned)fresh,
             (unsigned long)(now - response.update_tick));
      lift_response_log_tick = now;
      lift_response_logged = true;
    }
    if (fresh && response.function_code == 0xFDU)
    {
      if (response.status != 0x02U && response.status != 0x9FU)
      {
        printf("[LIFT] rejected status=%02X\r\n", response.status);
        (void)Arm_Emergency_Stop();
        return ARM_LIFT_FAILED;
      }
      if (!lift_accepted)
      {
        lift_accepted = true;
        lift_ack_tick = now;
        printf("[LIFT] accepted status=%02X\r\n", response.status);
      }
    }
  }
  if (Emm_Transport_Take_Feedback(ARM_LIFT_MOTOR_ID, &feedback) &&
      feedback.valid)
  {
    bool fresh = (int32_t)(feedback.update_tick - lift_start_tick) >= 0;
    bool eligible = lift_accepted &&
        (int32_t)(feedback.update_tick - lift_ack_tick) > 0;
    if (fresh) ++lift_feedback_count;
    /* Observe feedback even before ACK, without weakening the arrival gate. */
    if (!lift_feedback_logged || (uint32_t)(now - lift_feedback_log_tick) >= 1000U)
    {
      printf("[LIFT] feedback expected=%lld target=%lld actual=%lld rpm=%ld "
             "fresh=%u ack=%u eligible=%u age_ms=%lu state=%02X\r\n",
             (long long)expected, (long long)feedback.target_position_counts,
             (long long)feedback.position_counts, (long)feedback.velocity_rpm,
             (unsigned)fresh, (unsigned)lift_accepted, (unsigned)eligible,
             (unsigned long)(now - feedback.update_tick), feedback.motor_status);
      lift_feedback_log_tick = now;
      lift_feedback_logged = true;
    }
    /* Fresh full-system feedback must match OUR target as well as actual
     * position; a stationary motor at the previous target is not success. */
    if (eligible)
    {
      if (Arm_Abs_Counts(feedback.target_position_counts - expected) <= 128 &&
          Arm_Abs_Counts(feedback.position_counts - expected) <= 128 &&
          feedback.velocity_rpm >= -2 && feedback.velocity_rpm <= 2)
        ++lift_arrived_samples;
      else lift_arrived_samples = 0U;
      if (lift_arrived_samples >= 2U)
      {
        arm_lift_position = lift_target;
        lift_result = ARM_LIFT_SUCCEEDED;
        lift_motion_wait_active = false;
        printf("[LIFT] arrived target=%lu actual=%lld\r\n",
               (unsigned long)lift_target, (long long)feedback.position_counts);
        return lift_result;
      }
    }
  }
  if ((uint32_t)(now - lift_query_tick) >= 100U)
  {
    const uint8_t query[] = {ARM_LIFT_MOTOR_ID, 0x43U, 0x7AU, 0x6BU};
    if (Emm_Transport_Send(query, sizeof(query)))
    {
      lift_query_tick = now;
      ++lift_query_ok_count;
    }
    else
    {
      if (lift_query_fail_count == 0U)
        printf("[LIFT] query_tx_failed fn=43\r\n");
      ++lift_query_fail_count;
    }
  }
  return ARM_LIFT_PENDING;
}
