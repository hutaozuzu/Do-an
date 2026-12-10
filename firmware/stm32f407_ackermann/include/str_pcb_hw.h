#pragma once

#include <Arduino.h>

#include "robot_config.h"

namespace str_pcb {

/** Force all 3 STR_PCB motor driver pins (TIM1 CH1..3 + DIR PD0..5) to OUTPUT LOW. */
inline void forceAllMotorsLow() {
  const uint32_t pins[] = {
      PWM_STEER_PIN, DIR_STEER_POS_PIN, DIR_STEER_NEG_PIN,
      PWM_LEFT_PIN,  DIR_LEFT_POS_PIN,  DIR_LEFT_NEG_PIN,
      PWM_RIGHT_PIN, DIR_RIGHT_POS_PIN, DIR_RIGHT_NEG_PIN,
  };
  for (uint32_t p : pins) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }
}

/** Force only rear drive motor pins (J_M2 / J_M3) to OUTPUT LOW. */
inline void forceDriveMotorsLow() {
  const uint32_t pins[] = {
      PWM_LEFT_PIN,  DIR_LEFT_POS_PIN,  DIR_LEFT_NEG_PIN,
      PWM_RIGHT_PIN, DIR_RIGHT_POS_PIN, DIR_RIGHT_NEG_PIN,
  };
  for (uint32_t p : pins) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }
}

/** Configure GPIO alternate function pull mode without resetting the timer counter. */
inline void setEncoderPullMode(uint32_t pull_mode) {
  auto cfg = [pull_mode](GPIO_TypeDef* port, uint32_t pins, uint8_t af) {
    GPIO_InitTypeDef gpio = {};
    gpio.Pin = pins;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = pull_mode;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = af;
    HAL_GPIO_Init(port, &gpio);
  };
  cfg(GPIOA, GPIO_PIN_0 | GPIO_PIN_1, GPIO_AF1_TIM2);  // J_ENC1
  cfg(GPIOC, GPIO_PIN_6 | GPIO_PIN_7, GPIO_AF2_TIM3);  // J_ENC2
  cfg(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_AF2_TIM4);  // J_ENC3
}

/** Initialize a single hardware timer in TI12 quadrature encoder mode. */
inline void initEncoderTimer(TIM_HandleTypeDef& htim, TIM_TypeDef* instance,
                             GPIO_TypeDef* port, uint32_t pin_a, uint32_t pin_b,
                             uint8_t af, uint32_t period, uint32_t pull_mode) {
  GPIO_InitTypeDef gpio = {};
  gpio.Pin = pin_a | pin_b;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = pull_mode;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  gpio.Alternate = af;
  HAL_GPIO_Init(port, &gpio);

  htim.Instance = instance;
  htim.Init.Prescaler = 0;
  htim.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim.Init.Period = period;
  htim.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim.Init.RepetitionCounter = 0;
  htim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  TIM_Encoder_InitTypeDef enc = {};
  enc.EncoderMode = TIM_ENCODERMODE_TI12;
  enc.IC1Polarity = TIM_ICPOLARITY_RISING;
  enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  enc.IC1Prescaler = TIM_ICPSC_DIV1;
  enc.IC1Filter = 6;
  enc.IC2Polarity = TIM_ICPOLARITY_RISING;
  enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  enc.IC2Prescaler = TIM_ICPSC_DIV1;
  enc.IC2Filter = 6;

  HAL_TIM_Encoder_Init(&htim, &enc);
  HAL_TIM_Encoder_Start(&htim, TIM_CHANNEL_ALL);
}

/** Initialize all 3 STR_PCB quadrature encoder timers (TIM2, TIM3, TIM4). */
inline void initAllEncoders(TIM_HandleTypeDef& htim2_enc1,
                            TIM_HandleTypeDef& htim3_enc2,
                            TIM_HandleTypeDef& htim4_enc3,
                            uint32_t pull_mode = GPIO_PULLUP) {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();
  __HAL_RCC_TIM4_CLK_ENABLE();

  initEncoderTimer(htim2_enc1, TIM2, GPIOA, GPIO_PIN_0, GPIO_PIN_1,
                   GPIO_AF1_TIM2, 0xFFFFFFFFU, pull_mode);
  initEncoderTimer(htim3_enc2, TIM3, GPIOC, GPIO_PIN_6, GPIO_PIN_7,
                   GPIO_AF2_TIM3, 0xFFFFU, pull_mode);
  initEncoderTimer(htim4_enc3, TIM4, GPIOB, GPIO_PIN_6, GPIO_PIN_7,
                   GPIO_AF2_TIM4, 0xFFFFU, pull_mode);
}

/** Initialize TIM1 (APB2 168 MHz, PSC=1, ARR=4200 -> 20 kHz) PWM on requested channels. */
inline void initTim1MotorPwm(TIM_HandleTypeDef& htim1,
                             bool ch1_steer, bool ch2_left, bool ch3_right) {
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_TIM1_CLK_ENABLE();

  forceAllMotorsLow();

  uint32_t af_pins = 0;
  if (ch1_steer) af_pins |= GPIO_PIN_9;
  if (ch2_left)  af_pins |= GPIO_PIN_11;
  if (ch3_right) af_pins |= GPIO_PIN_13;

  if (af_pins != 0U) {
    GPIO_InitTypeDef gpio = {};
    gpio.Pin = af_pins;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOE, &gpio);
  }

  // TIM1 clock on APB2 is 168 MHz -> PSC=1 gives 84 MHz counter; ARR=4200 gives 20 kHz PWM
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = static_cast<uint32_t>(PWM_MAX_DUTY);
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  HAL_TIM_PWM_Init(&htim1);

  TIM_OC_InitTypeDef oc = {};
  oc.OCMode = TIM_OCMODE_PWM1;
  oc.Pulse = 0;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  oc.OCFastMode = TIM_OCFAST_DISABLE;
  oc.OCIdleState = TIM_OCIDLESTATE_RESET;
  oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;

  TIM_BreakDeadTimeConfigTypeDef bdtr = {};
  bdtr.OffStateRunMode = TIM_OSSR_DISABLE;
  bdtr.OffStateIDLEMode = TIM_OSSI_DISABLE;
  bdtr.LockLevel = TIM_LOCKLEVEL_OFF;
  bdtr.DeadTime = 0;
  bdtr.BreakState = TIM_BREAK_DISABLE;
  bdtr.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  bdtr.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  HAL_TIMEx_ConfigBreakDeadTime(&htim1, &bdtr);

  if (ch1_steer) {
    HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  }
  if (ch2_left) {
    HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  }
  if (ch3_right) {
    HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  }
}

}  // namespace str_pcb
