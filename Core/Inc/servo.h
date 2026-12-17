#ifndef INC_SERVO_H_
#define INC_SERVO_H_

#include "main.h"

/* SG-90 PWM ve guvenli mekanik aci sinirlari (Software Clamping) */
#define SERVO_CENTER_US       (1500.0f)  /* 0 derece (orta nokta) */
#define SERVO_MIN_US          (600U)     /* Donanimsal alt darbe limiti */
#define SERVO_MAX_US          (2400U)    /* Donanimsal ust darbe limiti */
#define SERVO_US_PER_DEG      (10.0f)    /* ~900 us = -60 deg, ~2100 us = +60 deg */

#define SERVO_MIN_ANGLE_DEG   (-60.0f)   /* Mekanik carpmayi onleyen alt aci */
#define SERVO_MAX_ANGLE_DEG   (60.0f)    /* Mekanik carpmayi onleyen ust aci */

typedef struct
{
  TIM_HandleTypeDef *htim;
  uint32_t channel;
  float trim_deg;      /* Mekanik sifir ince ayari */
  int8_t direction;    /* +1 veya -1 (eksen yonu tersse -1 yap) */
  uint16_t last_us;
} Servo_t;

void Servo_Init(Servo_t *servo, TIM_HandleTypeDef *htim, uint32_t channel, int8_t direction, float trim_deg);
uint16_t Servo_SetAngle(Servo_t *servo, float angle_deg);
void Servo_SetNeutral(Servo_t *servo);
void Servo_Disable(Servo_t *servo);

#endif /* INC_SERVO_H_ */
