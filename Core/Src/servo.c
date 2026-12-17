#include "servo.h"

static float clamp_f(float val, float min_v, float max_v)
{
  if (val < min_v) return min_v;
  if (val > max_v) return max_v;
  return val;
}

void Servo_Init(Servo_t *servo, TIM_HandleTypeDef *htim, uint32_t channel, int8_t direction, float trim_deg)
{
  servo->htim = htim;
  servo->channel = channel;
  servo->direction = (direction >= 0) ? 1 : -1;
  servo->trim_deg = trim_deg;
  servo->last_us = (uint16_t)SERVO_CENTER_US;

  __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, servo->last_us);
  HAL_TIM_PWM_Start(servo->htim, servo->channel);
}

uint16_t Servo_SetAngle(Servo_t *servo, float angle_deg)
{
  /* 1. Yazilimsal aci sinirlama (Software Clamping) */
  float clamped_deg = clamp_f(angle_deg, SERVO_MIN_ANGLE_DEG, SERVO_MAX_ANGLE_DEG);

  /* 2. Yon + trim uygula ve mikrosaniyeye cevir */
  float effective_deg = (clamped_deg * (float)servo->direction) + servo->trim_deg;
  float pulse_f = SERVO_CENTER_US + (effective_deg * SERVO_US_PER_DEG);

  /* 3. Darbe genisligi icin ikinci guvenlik katmani */
  pulse_f = clamp_f(pulse_f, (float)SERVO_MIN_US, (float)SERVO_MAX_US);
  uint16_t pulse_us = (uint16_t)(pulse_f + 0.5f);

  servo->last_us = pulse_us;
  __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, pulse_us);
  return pulse_us;
}

void Servo_SetNeutral(Servo_t *servo)
{
  /* Fail-Safe: Servolari guvenli merkez acisina (0 deg) al */
  Servo_SetAngle(servo, 0.0f);
}

void Servo_Disable(Servo_t *servo)
{
  /* E-Stop: PWM sinyalini tamamen keserek torku serbest birak */
  __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, 0U);
  HAL_TIM_PWM_Stop(servo->htim, servo->channel);
}
