#pragma once

#include <Arduino.h>

// ============================================================================
// STM32F407G-DISC1 Pinout Matching Nvinh5148/STR_PCB (f4_v2.kicad_pcb)
// and Nvinh5148/microros_ws channel assignment
// ============================================================================

// --- 3 Quadrature Encoders (Hardware Timer Encoder Mode, 220R series on PCB) ---
// J_ENC1: Front Steering (TIM2_CH1/CH2, 32-bit) -> PA0 (PhaseA_1), PA1 (PhaseB_1)
#define ENC_STEER_TIM        TIM2
#define ENC_STEER_PIN_A      PA0
#define ENC_STEER_PIN_B      PA1

// J_ENC2: Rear Left Wheel (TIM3_CH1/CH2, 16-bit) -> PC6 (PhaseA_2), PC7 (PhaseB_2)
#define ENC_LEFT_TIM         TIM3
#define ENC_LEFT_PIN_A       PC6
#define ENC_LEFT_PIN_B       PC7

// J_ENC3: Rear Right Wheel (TIM4_CH1/CH2, 16-bit) -> PB6 (PhaseA_3), PB7 (PhaseB_3)
#define ENC_RIGHT_TIM        TIM4
#define ENC_RIGHT_PIN_A      PB6
#define ENC_RIGHT_PIN_B      PB7

// --- 3 HI216 H-Bridge Drivers via U3/U1 74HC245 (TIM1 20 kHz PWM + DIR) ---
// J_M1: Front Steering Motor (PWM_1 = TIM1_CH1, IN1=PD0 DIR_A, IN2=PD1 DIR_B)
#define PWM_STEER_PIN        PE9
#define PWM_STEER_TIM_CH     TIM_CHANNEL_1
#define DIR_STEER_POS_PIN    PD1
#define DIR_STEER_NEG_PIN    PD0

// J_M2: Rear Left Drive Motor (PWM_2 = TIM1_CH2, IN3=PD2 DIR_C, IN4=PD3 DIR_D)
#define PWM_LEFT_PIN         PE11
#define PWM_LEFT_TIM_CH      TIM_CHANNEL_2
#define DIR_LEFT_POS_PIN     PD2
#define DIR_LEFT_NEG_PIN     PD3

// J_M3: Rear Right Drive Motor (PWM_3 = TIM1_CH3, IN5=PD4 DIR_E, IN6=PD5 DIR_F)
#define PWM_RIGHT_PIN        PE13
#define PWM_RIGHT_TIM_CH     TIM_CHANNEL_3
#define DIR_RIGHT_POS_PIN    PD4
#define DIR_RIGHT_NEG_PIN    PD5

// --- UART Interfaces ---
// J_USART2 (PA2=TX, PA3=RX): Laptop Link when USE_USB_CDC_LINK == 0
#define LAPTOP_UART_BAUD     921600

// J_USART3 (PB10=TX3, PB11=RX3): Optional UART IMU (115200 baud UART-RVC)
#define IMU_UART_TX_PIN      PB10
#define IMU_UART_RX_PIN      PB11
#define IMU_UART_BAUD        115200

// ============================================================================
// Mechanical & Calibration Parameters
// Steering calibrated from 10 hardware R<->L sweeps on STR_PCB (TIM2 PA0/PA1):
//   Mean full R<->L travel = 38,748 counts (median 38,759, min 38,248, max 39,389)
//   Right-stop -> Left-stop increases TIM2 positive (+), matching ROS2 +left.
// ============================================================================
constexpr float WHEEL_BASE_M          = 0.65f;   // Wheelbase L = 0.65 m
constexpr float REAR_TRACK_M          = 0.46f;   // Rear track width W
constexpr float MAX_STEER_DEG         = 25.0f;   // Physical half-sweep +/- 25 deg (50 deg total R<->L)
constexpr float MAX_STEER_RAD         = MAX_STEER_DEG * 3.1415926535f / 180.0f;

constexpr int32_t STEER_TOTAL_TRAVEL_COUNTS = 38748;  // Measured mean Right->Left travel
constexpr int32_t STEER_HALF_TRAVEL_COUNTS  = STEER_TOTAL_TRAVEL_COUNTS / 2;  // 19,374 counts (~25 deg each side)
constexpr float   STEER_ENDSTOP_MARGIN_DEG  = 2.0f;   // Keep 2.0 deg (inside 1-2 deg) away from mechanical hard stops
constexpr float   STEER_COUNTS_PER_DEG      = static_cast<float>(STEER_TOTAL_TRAVEL_COUNTS) / (2.0f * MAX_STEER_DEG);  // ~774.96 cnt/deg
constexpr float   STEER_COUNTS_PER_RAD      = STEER_COUNTS_PER_DEG * 180.0f / 3.1415926535f;                            // ~44,401.9 cnt/rad
constexpr int32_t STEER_ENDSTOP_MARGIN_CNT  = static_cast<int32_t>(STEER_ENDSTOP_MARGIN_DEG * STEER_COUNTS_PER_DEG + 0.5f);  // 1,550 counts
constexpr int32_t STEER_SOFT_LIMIT_COUNTS   = STEER_HALF_TRAVEL_COUNTS - STEER_ENDSTOP_MARGIN_CNT;  // 17,824 counts (~23.0 deg)
constexpr float   STEER_SOFT_MAX_RAD        = static_cast<float>(STEER_SOFT_LIMIT_COUNTS) / STEER_COUNTS_PER_RAD;       // ~23.00 deg

constexpr float WHEEL_DIAMETER_M      = 0.16f;   // Check physical tire diameter (microros_ws used r=0.15m)
constexpr float WHEEL_CIRCUM_M        = 3.1415926535f * WHEEL_DIAMETER_M;

// Rear wheel encoder ticks per revolution (from Nvinh5148/microros_ws user_define.h: PPR=4436)
constexpr float WHEEL_COUNTS_PER_REV  = 4436.0f;

// Sign inversions (verified on hardware: Right->Left increases TIM2 +,
// both rear forward + with MOTOR_LEFT/RIGHT_SIGN=+1, steering motor needs -1)
constexpr float ENC_STEER_SIGN        = 1.0f;
constexpr float ENC_LEFT_SIGN         = 1.0f;
constexpr float ENC_RIGHT_SIGN        = 1.0f;
constexpr float MOTOR_STEER_SIGN      = -1.0f;
constexpr float MOTOR_LEFT_SIGN       = 1.0f;
constexpr float MOTOR_RIGHT_SIGN      = 1.0f;

// ============================================================================
// Control Loop, PID, Slew-Rate & Low-Power Safety Limits
// ============================================================================
constexpr uint32_t CONTROL_HZ         = 100U;
constexpr float CONTROL_DT_SEC        = 0.010f;  // TIM8 10 ms period
constexpr uint32_t WATCHDOG_MS        = 200U;    // Hard failsafe cutoff at 200 ms

constexpr int32_t PWM_MAX_DUTY        = 4200;    // TIM1 ARR period (20 kHz with PSC=1 on 168 MHz APB2)
constexpr int32_t PWM_WHEEL_SAFE_LIMIT = 2100;   // HARD CAP: 50% max duty (~1500 PWM needed for 2 km/h no-load + floor torque margin)
constexpr int32_t PWM_STEER_SAFE_LIMIT = 1000;   // HARD CAP: ~24% max duty (clears steering gearbox stiction cleanly)
constexpr uint32_t PWM_FREQ_HZ        = 20000U;  // 20 kHz silent motor PWM

// Phase-1 road test cap: 2.0 km/h (0.556 m/s -> 0.56 m/s) with smooth ramp
constexpr float MAX_LINEAR_VEL_MPS    = 0.56f;
constexpr float MAX_LINEAR_ACCEL_MPS2 = 0.50f;
constexpr float MAX_STEER_RATE_RPS    = 0.90f;

// Closed-loop wheel PID (matched to verified K2022 7000/6000 scale) for ~1.2s lock to 2 km/h
constexpr float WHEEL_PID_KP          = 6500.0f;
constexpr float WHEEL_PID_KI          = 5500.0f;
constexpr float WHEEL_PID_KD          = 0.0f;

// Calibrated steering PID matched to gearbox scale (~44,402 cnt/rad)
constexpr float STEER_PID_KP          = 18000.0f;
constexpr float STEER_PID_KI          = 1500.0f;
constexpr float STEER_PID_KD          = 400.0f;
