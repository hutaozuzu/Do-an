#include <Arduino.h>
#include <HardwareTimer.h>
#include <math.h>
#include <string.h>

#include "robot_config.h"
#include "serial_protocol.h"
#include "str_pcb_hw.h"

#if USE_USB_CDC_LINK
#define LAPTOP_SERIAL Serial
#else
Uart LaptopUart(PA3, PA2);
#define LAPTOP_SERIAL LaptopUart
#endif

Uart ImuSerial(IMU_UART_RX_PIN, IMU_UART_TX_PIN);

namespace {

// ----------------------------------------------------------------------------
// Parallel Discrete PID Controller (K2022 Eqs. 116-119 + Anti-Windup)
// ----------------------------------------------------------------------------
struct DiscretePid {
  float kp{0.0f};
  float ki{0.0f};
  float kd{0.0f};
  float out_limit{static_cast<float>(PWM_MAX_DUTY)};

  float prev_err{0.0f};
  float integral{0.0f};
  float prev_err_filt{0.0f};

  void reset() {
    prev_err = 0.0f;
    integral = 0.0f;
    prev_err_filt = 0.0f;
  }

  int32_t step(float setpoint, float measured, float dt) {
    const float err = setpoint - measured;
    const float p_term = kp * err;

    // Trapezoidal integral with anti-windup clamping
    const float i_cand = integral + 0.5f * ki * dt * (err + prev_err);

    // Filtered backward-difference derivative (avoids Tustin z=-1 Nyquist ringing)
    const float err_filt = 0.35f * err + 0.65f * prev_err_filt;
    float d_term = 0.0f;
    if (kd > 0.0f && dt > 1e-5f) {
      d_term = kd * (err_filt - prev_err_filt) / dt;
      d_term = constrain(d_term, -out_limit, out_limit);
    }

    float raw_out = p_term + i_cand + d_term;
    if (fabsf(raw_out) <= out_limit) {
      integral = i_cand;
    } else {
      // Back-calculate / clamp integral to prevent windup when saturated
      const float max_i = out_limit;
      integral = constrain(i_cand, -max_i, max_i);
      raw_out = constrain(p_term + integral + d_term, -out_limit, out_limit);
    }

    prev_err = err;
    prev_err_filt = err_filt;
    return static_cast<int32_t>(lroundf(raw_out));
  }
};

// ----------------------------------------------------------------------------
// Hardware Timer Handles (STR_PCB: TIM2/TIM3/TIM4 Encoders + TIM1 PWM + TIM8 100Hz)
// ----------------------------------------------------------------------------
TIM_HandleTypeDef htim_enc_steer;  // J_ENC1: TIM2 (PA0/PA1, 32-bit)
TIM_HandleTypeDef htim_enc_left;   // J_ENC2: TIM3 (PC6/PC7, 16-bit)
TIM_HandleTypeDef htim_enc_right;  // J_ENC3: TIM4 (PB6/PB7, 16-bit)
TIM_HandleTypeDef htim_pwm;        // J_M1..3: TIM1 (PE9/PE11/PE13, 20 kHz)

HardwareTimer* g_ctrl_timer = nullptr;

// Software-extended 32-bit encoder counters
volatile int32_t g_total_enc_steer = 0;
volatile int32_t g_total_enc_left = 0;
volatile int32_t g_total_enc_right = 0;

uint32_t g_prev_cnt_steer = 0;
uint16_t g_prev_cnt_left = 0;
uint16_t g_prev_cnt_right = 0;

// Filtered velocities and steering state updated in 100 Hz TIM8 ISR
volatile float g_v_left_mps = 0.0f;
volatile float g_v_right_mps = 0.0f;
volatile float g_steer_rad = 0.0f;
volatile bool g_zupt_active = true;
volatile bool g_failsafe_active = true;
volatile bool g_steer_limited = false;
volatile bool g_telemetry_ready = false;

// Command state from Laptop (protected via atomic/short interrupt disable)
volatile float g_cmd_v_target = 0.0f;
volatile float g_cmd_omega_target = 0.0f;
volatile bool g_cmd_enabled = false;
volatile bool g_cmd_estop = false;
volatile uint32_t g_last_cmd_ms = 0;

// Slew-limited references inside TIM8 ISR
float g_v_slew = 0.0f;
float g_delta_slew = 0.0f;

DiscretePid g_pid_steer{STEER_PID_KP, STEER_PID_KI, STEER_PID_KD, static_cast<float>(PWM_STEER_SAFE_LIMIT)};
DiscretePid g_pid_left{WHEEL_PID_KP, WHEEL_PID_KI, WHEEL_PID_KD, static_cast<float>(PWM_WHEEL_SAFE_LIMIT)};
DiscretePid g_pid_right{WHEEL_PID_KP, WHEEL_PID_KI, WHEEL_PID_KD, static_cast<float>(PWM_WHEEL_SAFE_LIMIT)};

// BNO085 / BNO086 UART-RVC state
struct ImuState {
  bool valid{false};
  uint32_t last_rx_ms{0};
  float q[4]{0.0f, 0.0f, 0.0f, 1.0f};
  float gyro_z_rps{0.0f};
  float lin_acc_x_mps2{0.0f};
  float prev_yaw_rad{0.0f};
  bool has_prev_yaw{false};
} g_imu;

inline void driveHI216Channel(uint32_t tim_channel, uint32_t dir_pos_pin, uint32_t dir_neg_pin,
                              int32_t duty, float sign, int32_t safe_limit, int8_t& prev_dir) {
  int32_t cmd = static_cast<int32_t>(lroundf(static_cast<float>(duty) * sign));
  cmd = constrain(cmd, -safe_limit, safe_limit);
  if (abs(cmd) < 25) {
    cmd = 0;
  }

  const int8_t new_dir = (cmd > 0) ? 1 : ((cmd < 0) ? -1 : 0);
  // Force at least one dead-time cycle (PWM=0, DIR=LOW) when reversing motor direction
  if (prev_dir != 0 && new_dir != 0 && new_dir != prev_dir) {
    cmd = 0;
  }
  prev_dir = (cmd > 0) ? 1 : ((cmd < 0) ? -1 : 0);

  __HAL_TIM_SET_COMPARE(&htim_pwm, tim_channel, 0U);
  if (cmd == 0) {
    digitalWrite(dir_pos_pin, LOW);
    digitalWrite(dir_neg_pin, LOW);
  } else if (cmd > 0) {
    digitalWrite(dir_pos_pin, HIGH);
    digitalWrite(dir_neg_pin, LOW);
    __HAL_TIM_SET_COMPARE(&htim_pwm, tim_channel, static_cast<uint32_t>(cmd));
  } else {
    digitalWrite(dir_pos_pin, LOW);
    digitalWrite(dir_neg_pin, HIGH);
    __HAL_TIM_SET_COMPARE(&htim_pwm, tim_channel, static_cast<uint32_t>(-cmd));
  }
}

static int8_t g_prev_dir_steer = 0;
static int8_t g_prev_dir_left = 0;
static int8_t g_prev_dir_right = 0;

void disableAllMotors() {
  driveHI216Channel(PWM_STEER_TIM_CH, DIR_STEER_POS_PIN, DIR_STEER_NEG_PIN, 0, 1.0f, PWM_STEER_SAFE_LIMIT, g_prev_dir_steer);
  driveHI216Channel(PWM_LEFT_TIM_CH, DIR_LEFT_POS_PIN, DIR_LEFT_NEG_PIN, 0, 1.0f, PWM_WHEEL_SAFE_LIMIT, g_prev_dir_left);
  driveHI216Channel(PWM_RIGHT_TIM_CH, DIR_RIGHT_POS_PIN, DIR_RIGHT_NEG_PIN, 0, 1.0f, PWM_WHEEL_SAFE_LIMIT, g_prev_dir_right);
}

// ----------------------------------------------------------------------------
// 100 Hz Real-Time Control ISR (TIM8, Ts = 10 ms)
// ----------------------------------------------------------------------------
void onControlTimer100Hz() {
  static uint8_t zupt_counter = 0;
  static int32_t last_pwm_left = 0;
  static int32_t last_pwm_right = 0;
  static uint8_t steer_stall_ticks = 0;
  static int32_t steer_stall_ref_enc = 0;
  static int8_t steer_stall_lock_dir = 0;

  // 1. Sample 3 hardware quadrature encoders safely (TIM2 32-bit steer, TIM3/TIM4 16-bit wheels)
  const uint32_t raw_steer = __HAL_TIM_GET_COUNTER(&htim_enc_steer);
  const uint16_t raw_left = static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(&htim_enc_left));
  const uint16_t raw_right = static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(&htim_enc_right));

  const int32_t d_steer = static_cast<int32_t>(raw_steer - g_prev_cnt_steer);
  const int16_t d_left = static_cast<int16_t>(raw_left - g_prev_cnt_left);
  const int16_t d_right = static_cast<int16_t>(raw_right - g_prev_cnt_right);

  g_prev_cnt_steer = raw_steer;
  g_prev_cnt_left = raw_left;
  g_prev_cnt_right = raw_right;

  g_total_enc_steer += d_steer * ((ENC_STEER_SIGN >= 0.0f) ? 1 : -1);
  g_total_enc_left += static_cast<int32_t>(d_left) * ((ENC_LEFT_SIGN >= 0.0f) ? 1 : -1);
  g_total_enc_right += static_cast<int32_t>(d_right) * ((ENC_RIGHT_SIGN >= 0.0f) ? 1 : -1);

  // 2. Compute wheel speeds with EMA filter (K2022 Eq. v = 0.25*v_raw + 0.75*v_prev)
  const float rev_l = (static_cast<float>(d_left) * ENC_LEFT_SIGN) / WHEEL_COUNTS_PER_REV;
  const float rev_r = (static_cast<float>(d_right) * ENC_RIGHT_SIGN) / WHEEL_COUNTS_PER_REV;
  const float v_raw_l = (rev_l / CONTROL_DT_SEC) * WHEEL_CIRCUM_M;
  const float v_raw_r = (rev_r / CONTROL_DT_SEC) * WHEEL_CIRCUM_M;

  float v_filt_l = 0.25f * v_raw_l + 0.75f * g_v_left_mps;
  float v_filt_r = 0.25f * v_raw_r + 0.75f * g_v_right_mps;

  const float steer_rad = static_cast<float>(g_total_enc_steer) / STEER_COUNTS_PER_RAD;
  g_steer_rad = steer_rad;
  g_steer_limited = (fabsf(steer_rad) >= STEER_SOFT_MAX_RAD);

  // 3. Zero Velocity Update (ZUPT)
  if (last_pwm_left == 0 && last_pwm_right == 0 && d_left == 0 && d_right == 0) {
    if (zupt_counter < 10) {
      ++zupt_counter;
    }
  } else {
    zupt_counter = 0;
  }
  const bool zupt_now = (zupt_counter >= 3);
  if (zupt_now) {
    v_filt_l = 0.0f;
    v_filt_r = 0.0f;
  }
  g_v_left_mps = v_filt_l;
  g_v_right_mps = v_filt_r;
  g_zupt_active = zupt_now;

  // 4. Watchdog 200 ms Failsafe Check
  const uint32_t now_ms = millis();
  const bool link_alive = (now_ms - g_last_cmd_ms) <= WATCHDOG_MS;
  const bool active = link_alive && g_cmd_enabled && !g_cmd_estop;

  if (!active) {
    g_failsafe_active = true;
    disableAllMotors();
    last_pwm_left = 0;
    last_pwm_right = 0;
    steer_stall_ticks = 0;
    steer_stall_lock_dir = 0;
    g_pid_steer.reset();
    g_pid_left.reset();
    g_pid_right.reset();
    g_v_slew = 0.0f;
    g_delta_slew = steer_rad;
    g_telemetry_ready = true;
    return;
  }

  g_failsafe_active = false;

  // 5. Ackermann Kinematic Mapping + Slew-Rate Limiter
  const float v_req = constrain(g_cmd_v_target, -MAX_LINEAR_VEL_MPS, MAX_LINEAR_VEL_MPS);
  const float w_req = g_cmd_omega_target;

  const float max_dv = MAX_LINEAR_ACCEL_MPS2 * CONTROL_DT_SEC;
  g_v_slew += constrain(v_req - g_v_slew, -max_dv, max_dv);

  float delta_target = g_delta_slew;
  if (fabsf(g_v_slew) > 0.02f) {
    delta_target = atanf((w_req * WHEEL_BASE_M) / g_v_slew);
  } else if (fabsf(v_req) > 0.01f) {
    delta_target = atanf((w_req * WHEEL_BASE_M) / v_req);
  } else if (fabsf(w_req) > 0.02f) {
    // Allow steering pre-alignment at standstill if omega is commanded
    delta_target = (w_req > 0.0f) ? STEER_SOFT_MAX_RAD : -STEER_SOFT_MAX_RAD;
  }
  delta_target = constrain(delta_target, -STEER_SOFT_MAX_RAD, STEER_SOFT_MAX_RAD);

  const float max_ddelta = MAX_STEER_RATE_RPS * CONTROL_DT_SEC;
  g_delta_slew += constrain(delta_target - g_delta_slew, -max_ddelta, max_ddelta);
  g_delta_slew = constrain(g_delta_slew, -STEER_SOFT_MAX_RAD, STEER_SOFT_MAX_RAD);

  // Differential speed distribution across rear axle during Ackermann turning
  const float tan_delta = tanf(g_delta_slew);
  const float diff_ratio = (REAR_TRACK_M / (2.0f * WHEEL_BASE_M)) * tan_delta;
  const float v_left_ref = g_v_slew * (1.0f - diff_ratio);
  const float v_right_ref = g_v_slew * (1.0f + diff_ratio);

  // 6. Execute 3 Parallel PID Loops + Safety Steering End-Stop, Stall & Deadband Guard
  int32_t pwm_steer = 0;
  if (fabsf(g_delta_slew - steer_rad) > 0.0080f) {  // ~0.46 deg deadband (~355 counts, avoids stiction hunting)
    pwm_steer = g_pid_steer.step(g_delta_slew, steer_rad, CONTROL_DT_SEC);
  } else {
    g_pid_steer.reset();
  }
  if ((g_total_enc_steer >= STEER_SOFT_LIMIT_COUNTS && pwm_steer > 0) ||
      (g_total_enc_steer <= -STEER_SOFT_LIMIT_COUNTS && pwm_steer < 0)) {
    pwm_steer = 0;
    g_pid_steer.reset();
  }

  const int8_t steer_cmd_dir = (pwm_steer > 0) ? 1 : ((pwm_steer < 0) ? -1 : 0);
  if (steer_stall_lock_dir != 0 && steer_cmd_dir == steer_stall_lock_dir) {
    pwm_steer = 0;
    g_pid_steer.reset();
    g_steer_limited = true;
  } else {
    if (steer_cmd_dir != 0 && steer_stall_lock_dir != 0) {
      steer_stall_lock_dir = 0;
      steer_stall_ticks = 0;
    }
    // Only count stall when steering drive is near saturation (above gearbox breakaway stiction)
    if (abs(pwm_steer) >= (PWM_STEER_SAFE_LIMIT - 80)) {
      if (steer_stall_ticks == 0 || abs(g_total_enc_steer - steer_stall_ref_enc) >= 15) {
        steer_stall_ref_enc = g_total_enc_steer;
        steer_stall_ticks = 1;
      } else if (steer_stall_ticks < 50) {  // 50 * 10 ms = 500 ms hard-stall protection
        ++steer_stall_ticks;
      } else {
        steer_stall_lock_dir = steer_cmd_dir;
        pwm_steer = 0;
        g_pid_steer.reset();
        g_steer_limited = true;
      }
    } else {
      steer_stall_ticks = 0;
    }
  }

  int32_t pwm_left = 0;
  int32_t pwm_right = 0;
  if (fabsf(v_left_ref) > 0.005f || fabsf(v_filt_l) > 0.02f) {
    pwm_left = g_pid_left.step(v_left_ref, v_filt_l, CONTROL_DT_SEC);
  } else {
    g_pid_left.reset();
  }
  if (fabsf(v_right_ref) > 0.005f || fabsf(v_filt_r) > 0.02f) {
    pwm_right = g_pid_right.step(v_right_ref, v_filt_r, CONTROL_DT_SEC);
  } else {
    g_pid_right.reset();
  }

  driveHI216Channel(PWM_STEER_TIM_CH, DIR_STEER_POS_PIN, DIR_STEER_NEG_PIN, pwm_steer, MOTOR_STEER_SIGN, PWM_STEER_SAFE_LIMIT, g_prev_dir_steer);
  driveHI216Channel(PWM_LEFT_TIM_CH, DIR_LEFT_POS_PIN, DIR_LEFT_NEG_PIN, pwm_left, MOTOR_LEFT_SIGN, PWM_WHEEL_SAFE_LIMIT, g_prev_dir_left);
  driveHI216Channel(PWM_RIGHT_TIM_CH, DIR_RIGHT_POS_PIN, DIR_RIGHT_NEG_PIN, pwm_right, MOTOR_RIGHT_SIGN, PWM_WHEEL_SAFE_LIMIT, g_prev_dir_right);

  last_pwm_left = pwm_left;
  last_pwm_right = pwm_right;
  g_telemetry_ready = true;
}

// ----------------------------------------------------------------------------
// Non-Blocking BNO085 / BNO086 UART-RVC Parser (19-byte 0xAA 0xAA frames)
// ----------------------------------------------------------------------------
void pollImuUart() {
  static uint8_t frame[19];
  static uint8_t idx = 0;

  while (ImuSerial.available() > 0) {
    const uint8_t b = static_cast<uint8_t>(ImuSerial.read());
    if (idx == 0) {
      if (b == 0xAA) frame[idx++] = b;
    } else if (idx == 1) {
      if (b == 0xAA) frame[idx++] = b;
      else idx = (b == 0xAA) ? 1 : 0;
    } else {
      frame[idx++] = b;
      if (idx == 19) {
        idx = 0;
        uint8_t sum = 0;
        for (int i = 2; i < 18; ++i) {
          sum += frame[i];
        }
        if (sum == frame[18]) {
          const int16_t yaw_cdeg = static_cast<int16_t>(frame[3] | (frame[4] << 8));
          const int16_t pitch_cdeg = static_cast<int16_t>(frame[5] | (frame[6] << 8));
          const int16_t roll_cdeg = static_cast<int16_t>(frame[7] | (frame[8] << 8));
          const int16_t ax_mg = static_cast<int16_t>(frame[9] | (frame[10] << 8));

          constexpr float kDegToRad = 3.1415926535f / 180.0f;
          const float yaw = static_cast<float>(yaw_cdeg) * 0.01f * kDegToRad;
          const float pitch = static_cast<float>(pitch_cdeg) * 0.01f * kDegToRad;
          const float roll = static_cast<float>(roll_cdeg) * 0.01f * kDegToRad;

          const float cy = cosf(yaw * 0.5f), sy = sinf(yaw * 0.5f);
          const float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
          const float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);

          g_imu.q[0] = sr * cp * cy - cr * sp * sy;
          g_imu.q[1] = cr * sp * cy + sr * cp * sy;
          g_imu.q[2] = cr * cp * sy - sr * sp * cy;
          g_imu.q[3] = cr * cp * cy + sr * sp * sy;

          const uint32_t now_ms = millis();
          if (g_imu.has_prev_yaw && now_ms > g_imu.last_rx_ms) {
            float dyaw = yaw - g_imu.prev_yaw_rad;
            while (dyaw > 3.1415926535f) dyaw -= 2.0f * 3.1415926535f;
            while (dyaw < -3.1415926535f) dyaw += 2.0f * 3.1415926535f;
            const float dt = static_cast<float>(now_ms - g_imu.last_rx_ms) * 0.001f;
            g_imu.gyro_z_rps = (dt > 1e-4f) ? (dyaw / dt) : 0.0f;
          }
          g_imu.prev_yaw_rad = yaw;
          g_imu.has_prev_yaw = true;
          g_imu.lin_acc_x_mps2 = static_cast<float>(ax_mg) * 0.00980665f;
          g_imu.last_rx_ms = now_ms;
          g_imu.valid = true;
        }
      }
    }
  }

  if (g_imu.valid && (millis() - g_imu.last_rx_ms) > 250U) {
    g_imu.valid = false;
  }
}

// ----------------------------------------------------------------------------
// Non-Blocking Binary Command Parser from Laptop
// ----------------------------------------------------------------------------
void pollLaptopCommands() {
  static uint8_t rx_buf[sizeof(ackermann_proto::CommandPacket)];
  static size_t rx_idx = 0;

  while (LAPTOP_SERIAL.available() > 0) {
    const uint8_t b = static_cast<uint8_t>(LAPTOP_SERIAL.read());
    if (rx_idx == 0) {
      if (b == ackermann_proto::SYNC_BYTE_1) {
        rx_buf[rx_idx++] = b;
      }
    } else if (rx_idx == 1) {
      if (b == ackermann_proto::TYPE_COMMAND) {
        rx_buf[rx_idx++] = b;
      } else {
        rx_idx = (b == ackermann_proto::SYNC_BYTE_1) ? 1 : 0;
      }
    } else {
      rx_buf[rx_idx++] = b;
      if (rx_idx == sizeof(ackermann_proto::CommandPacket)) {
        rx_idx = 0;
        const uint8_t expected_crc = ackermann_proto::computeCrc8(
            rx_buf, sizeof(ackermann_proto::CommandPacket) - 1);
        if (expected_crc == rx_buf[sizeof(ackermann_proto::CommandPacket) - 1]) {
          ackermann_proto::CommandPacket cmd;
          memcpy(&cmd, rx_buf, sizeof(cmd));

          if (isfinite(cmd.v_ref_mps) && isfinite(cmd.omega_ref_rps)) {
            noInterrupts();
            if (cmd.flags & ackermann_proto::CMD_FLAG_RESET_ODOM) {
              // Keep g_total_enc_steer intact so steering soft limits stay referenced
              g_total_enc_left = 0;
              g_total_enc_right = 0;
            }
            g_cmd_v_target = cmd.v_ref_mps;
            g_cmd_omega_target = cmd.omega_ref_rps;
            g_cmd_enabled = (cmd.flags & ackermann_proto::CMD_FLAG_ENABLE) != 0;
            g_cmd_estop = (cmd.flags & ackermann_proto::CMD_FLAG_ESTOP) != 0;
            g_last_cmd_ms = millis();
            interrupts();
          }
        }
      }
    }
  }
}

void sendTelemetryPacket() {
  static uint16_t tx_seq = 0;

  ackermann_proto::TelemetryPacket pkt{};
  pkt.header[0] = ackermann_proto::SYNC_BYTE_1;
  pkt.header[1] = ackermann_proto::TYPE_TELEMETRY;
  pkt.seq = tx_seq++;
  pkt.stamp_ms = millis();

  noInterrupts();
  pkt.enc_steer = g_total_enc_steer;
  pkt.enc_left = g_total_enc_left;
  pkt.enc_right = g_total_enc_right;
  pkt.v_left_mps = g_v_left_mps;
  pkt.v_right_mps = g_v_right_mps;
  pkt.steer_rad = g_steer_rad;
  const bool zupt = g_zupt_active;
  const bool failsafe = g_failsafe_active;
  const bool steer_lim = g_steer_limited;
  interrupts();

  pkt.q_imu[0] = g_imu.q[0];
  pkt.q_imu[1] = g_imu.q[1];
  pkt.q_imu[2] = g_imu.q[2];
  pkt.q_imu[3] = g_imu.q[3];
  pkt.gyro_z_rps = g_imu.gyro_z_rps;
  pkt.lin_acc_x_mps2 = g_imu.lin_acc_x_mps2;

  uint8_t flags = 0;
  if (zupt) flags |= ackermann_proto::TEL_FLAG_ZUPT;
  if (g_imu.valid) flags |= ackermann_proto::TEL_FLAG_IMU_VALID;
  if (failsafe) flags |= ackermann_proto::TEL_FLAG_FAILSAFE;
  if (steer_lim) flags |= ackermann_proto::TEL_FLAG_STEER_LIMIT;
  pkt.flags = flags;

  pkt.crc8 = ackermann_proto::computeCrc8(
      reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - 1);

  LAPTOP_SERIAL.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
}

}  // namespace

void setup() {
  str_pcb::initTim1MotorPwm(htim_pwm, true, true, true);
  disableAllMotors();
  str_pcb::initAllEncoders(htim_enc_steer, htim_enc_left, htim_enc_right, GPIO_PULLUP);
  g_prev_cnt_steer = __HAL_TIM_GET_COUNTER(&htim_enc_steer);
  g_prev_cnt_left = static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(&htim_enc_left));
  g_prev_cnt_right = static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(&htim_enc_right));

#if USE_USB_CDC_LINK
  LAPTOP_SERIAL.begin(115200);
#else
  LAPTOP_SERIAL.begin(LAPTOP_UART_BAUD);
#endif
  ImuSerial.begin(IMU_UART_BAUD);

  g_last_cmd_ms = 0;

  // Configure TIM8 at 100 Hz (10,000 us) for hard real-time PID & encoder sampling
  g_ctrl_timer = new HardwareTimer(TIM8);
  g_ctrl_timer->setOverflow(CONTROL_HZ, HERTZ_FORMAT);
  g_ctrl_timer->attachInterrupt(onControlTimer100Hz);
  g_ctrl_timer->resume();
}

void loop() {
  pollLaptopCommands();
  pollImuUart();

  if (g_telemetry_ready) {
    g_telemetry_ready = false;
    sendTelemetryPacket();
  }
}
