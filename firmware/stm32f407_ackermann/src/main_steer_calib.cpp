#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "robot_config.h"
#include "str_pcb_hw.h"

// J_USART2 (PA2=TX, PA3=RX) at 115200 baud for interactive calibration/test
Uart DebugSerial(PA3, PA2);

namespace {

constexpr int32_t kSafeHardMaxPct = 18;         // Hard ceiling 18% PWM (756 / 4200)
constexpr uint32_t kMaxPulseMs = 800;           // Max single open-loop nudge duration
constexpr uint32_t kClosedLoopTimeoutMs = 4500; // Full ~50 deg sweep timeout at low PWM
constexpr uint32_t kStallWindowMs = 300;        // Abort if no TIM2 movement in 300 ms
constexpr int32_t kDeadbandCounts = 120;        // ~0.15 deg settling band (~775 cnt/deg)
constexpr int32_t kPolarityAbortMargin = 350;   // ~0.45 deg tolerance before polarity abort

TIM_HandleTypeDef htim2_steer;  // J_ENC1 (PA0/PA1, 32-bit, + = Left, - = Right)
TIM_HandleTypeDef htim1_pwm;    // J_M1 PWM on TIM1_CH1 (PE9)

volatile int32_t g_enc_steer = 0;
uint32_t g_prev_tim2 = 0;
bool g_limits_armed = false;    // Armed after 'z', 'mr', or 'ml' sets a known reference

enum class MotionMode : uint8_t {
  IDLE = 0,
  OPEN_LOOP_NUDGE,
  CLOSED_LOOP_GOTO,
};

MotionMode g_mode = MotionMode::IDLE;
int32_t g_cmd_duty = 0;
int32_t g_target_counts = 0;
int32_t g_start_counts = 0;
int32_t g_start_abs_err = 0;
int32_t g_last_stall_check_enc = 0;
uint32_t g_motion_start_ms = 0;
uint32_t g_motion_end_ms = 0;
uint32_t g_last_move_ms = 0;
int8_t g_steer_dir_polarity = (MOTOR_STEER_SIGN >= 0.0f) ? 1 : -1;

float countsToDeg(int32_t counts) {
  return static_cast<float>(counts) / STEER_COUNTS_PER_DEG;
}

void setSteerPwm(int32_t duty) {
  static int8_t prev_dir = 0;
  const int32_t max_safe = (PWM_MAX_DUTY * kSafeHardMaxPct) / 100;  // 756 / 4200 = 18%
  int32_t cmd = constrain(duty, -max_safe, max_safe);

  // Force one PWM=0 dead-time tick when reversing H-bridge direction
  const int8_t new_dir = (cmd > 0) ? 1 : ((cmd < 0) ? -1 : 0);
  if (prev_dir != 0 && new_dir != 0 && new_dir != prev_dir) {
    cmd = 0;
  }
  prev_dir = (cmd > 0) ? 1 : ((cmd < 0) ? -1 : 0);

  __HAL_TIM_SET_COMPARE(&htim1_pwm, PWM_STEER_TIM_CH, 0U);
  if (cmd == 0) {
    digitalWrite(DIR_STEER_POS_PIN, LOW);
    digitalWrite(DIR_STEER_NEG_PIN, LOW);
  } else if (cmd > 0) {
    digitalWrite(DIR_STEER_POS_PIN, HIGH);
    digitalWrite(DIR_STEER_NEG_PIN, LOW);
    __HAL_TIM_SET_COMPARE(&htim1_pwm, PWM_STEER_TIM_CH, static_cast<uint32_t>(cmd));
  } else {
    digitalWrite(DIR_STEER_POS_PIN, LOW);
    digitalWrite(DIR_STEER_NEG_PIN, HIGH);
    __HAL_TIM_SET_COMPARE(&htim1_pwm, PWM_STEER_TIM_CH, static_cast<uint32_t>(-cmd));
  }
}

void printAngleStatus(const char* prefix) {
  DebugSerial.print(prefix);
  DebugSerial.print(" TIM2=");
  DebugSerial.print(g_enc_steer);
  DebugSerial.print(" (");
  DebugSerial.print(countsToDeg(g_enc_steer), 2);
  DebugSerial.println(" deg)");
}

void stopSteer(const char* reason) {
  setSteerPwm(0);
  g_mode = MotionMode::IDLE;
  g_cmd_duty = 0;
  DebugSerial.print("[STOP] ");
  DebugSerial.print(reason);
  printAngleStatus(" |");
}

int32_t updateSteerEncoder() {
  const uint32_t raw = __HAL_TIM_GET_COUNTER(&htim2_steer);
  const int32_t raw_delta = static_cast<int32_t>(raw - g_prev_tim2);
  g_prev_tim2 = raw;
  const int32_t sign = (ENC_STEER_SIGN >= 0.0f) ? 1 : -1;
  g_enc_steer += raw_delta * sign;
  return g_enc_steer;
}

void printHelp() {
  DebugSerial.println("\n=== STR_PCB CALIBRATED STEERING TEST (TIM1_CH1 PE9 PD1/0 | TIM2 PA0/1) ===");
  DebugSerial.print("Scale: ");
  DebugSerial.print(STEER_TOTAL_TRAVEL_COUNTS);
  DebugSerial.print(" cnt full R<->L | ");
  DebugSerial.print(STEER_COUNTS_PER_DEG, 2);
  DebugSerial.print(" cnt/deg | soft limit +/-");
  DebugSerial.print(STEER_SOFT_LIMIT_COUNTS);
  DebugSerial.print(" cnt (+/-");
  DebugSerial.print(countsToDeg(STEER_SOFT_LIMIT_COUNTS), 1);
  DebugSerial.println(" deg)");
  DebugSerial.println("Commands:");
  DebugSerial.println("  z             : Set CURRENT position = CENTER (0 cnt, 0.0 deg)");
  DebugSerial.print("  mr            : Mark CURRENT position = RIGHT hard-stop (-");
  DebugSerial.print(STEER_HALF_TRAVEL_COUNTS);
  DebugSerial.println(" cnt, -25.0 deg)");
  DebugSerial.print("  ml            : Mark CURRENT position = LEFT hard-stop (+");
  DebugSerial.print(STEER_HALF_TRAVEL_COUNTS);
  DebugSerial.println(" cnt, +25.0 deg)");
  DebugSerial.println("  p             : Print TIM2 count, angle (deg), PA0/PA1, polarity");
  DebugSerial.println("  L <pct> <ms>  : Nudge LEFT (+) (e.g. 'L 12 200', max 18%, max 800ms)");
  DebugSerial.println("  R <pct> <ms>  : Nudge RIGHT (-) (e.g. 'R 12 200', max 18%, max 800ms)");
  DebugSerial.println("  D <deg> [pct] : Go to ANGLE in deg (+ left, - right, 0 center; soft-clamped)");
  DebugSerial.print("  G <cnt> [pct] : Go to TIM2 count (soft-clamped to +/-");
  DebugSerial.print(STEER_SOFT_LIMIT_COUNTS);
  DebugSerial.println(")");
  DebugSerial.println("  i             : Invert motor polarity sign (+1 <-> -1)");
  DebugSerial.println("  s / <space>   : EMERGENCY STOP (PWM=0)");
}

void startClosedLoopTarget(int32_t requested_cnt, int pct) {
  if (!g_limits_armed) {
    DebugSerial.println("[BLOCKED] Set reference first: 'z' (center), 'mr' (right), or 'ml' (left)");
    return;
  }
  pct = constrain(pct, 9, kSafeHardMaxPct);
  const int32_t clamped = constrain(requested_cnt, -STEER_SOFT_LIMIT_COUNTS, STEER_SOFT_LIMIT_COUNTS);
  if (clamped != requested_cnt) {
    DebugSerial.print("[SOFT-CLAMP] ");
    DebugSerial.print(requested_cnt);
    DebugSerial.print(" -> ");
    DebugSerial.print(clamped);
    DebugSerial.print(" cnt (");
    DebugSerial.print(countsToDeg(clamped), 1);
    DebugSerial.println(" deg) to protect mechanical end-stop");
  }

  g_target_counts = clamped;
  g_start_counts = g_enc_steer;
  g_start_abs_err = abs(g_target_counts - g_start_counts);
  g_last_stall_check_enc = g_enc_steer;
  g_motion_start_ms = millis();
  g_motion_end_ms = g_motion_start_ms + kClosedLoopTimeoutMs;
  g_last_move_ms = g_motion_start_ms;
  g_cmd_duty = (PWM_MAX_DUTY * pct) / 100;
  g_mode = MotionMode::CLOSED_LOOP_GOTO;

  DebugSerial.print("[GOTO] target=");
  DebugSerial.print(g_target_counts);
  DebugSerial.print(" (");
  DebugSerial.print(countsToDeg(g_target_counts), 2);
  DebugSerial.print(" deg) max_pct=");
  DebugSerial.print(pct);
  DebugSerial.print("% | from=");
  DebugSerial.println(g_start_counts);
}

void handleLine(char* line) {
  while (*line == ' ' || *line == '\t' || *line == '\r' || *line == '\n') ++line;
  if (*line == '\0') return;

  const char cmd = line[0];
  if (cmd == 's' || cmd == 'S' || cmd == ' ') {
    stopSteer("User stop");
    return;
  }
  if (cmd == 'h' || cmd == '?') {
    printHelp();
    return;
  }
  if (cmd == 'z' || cmd == 'Z') {
    stopSteer("Zero center");
    g_enc_steer = 0;
    g_limits_armed = true;
    DebugSerial.println("[REF] Center set to 0 cnt (0.00 deg), soft limits armed");
    return;
  }
  if ((cmd == 'm' || cmd == 'M') && (line[1] == 'r' || line[1] == 'R')) {
    stopSteer("Mark right");
    g_enc_steer = -STEER_HALF_TRAVEL_COUNTS;
    g_limits_armed = true;
    printAngleStatus("[REF] Marked RIGHT hard-stop:");
    return;
  }
  if ((cmd == 'm' || cmd == 'M') && (line[1] == 'l' || line[1] == 'L')) {
    stopSteer("Mark left");
    g_enc_steer = STEER_HALF_TRAVEL_COUNTS;
    g_limits_armed = true;
    printAngleStatus("[REF] Marked LEFT hard-stop:");
    return;
  }
  if (cmd == 'p' || cmd == 'P') {
    const int pa0 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);
    const int pa1 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1);
    DebugSerial.print("[STATUS] TIM2=");
    DebugSerial.print(g_enc_steer);
    DebugSerial.print(" (");
    DebugSerial.print(countsToDeg(g_enc_steer), 2);
    DebugSerial.print(" deg) | PA0=");
    DebugSerial.print(pa0);
    DebugSerial.print(" PA1=");
    DebugSerial.print(pa1);
    DebugSerial.print(" | pol=");
    DebugSerial.print(g_steer_dir_polarity);
    DebugSerial.print(" | armed=");
    DebugSerial.println(g_limits_armed ? 1 : 0);
    return;
  }
  if (cmd == 'i' || cmd == 'I') {
    g_steer_dir_polarity = -g_steer_dir_polarity;
    DebugSerial.print("[POLARITY] motor polarity set to ");
    DebugSerial.println(g_steer_dir_polarity);
    return;
  }

  if (cmd == 'L' || cmd == 'l' || cmd == 'R' || cmd == 'r') {
    int pct = 12;
    int ms = 200;
    char* p1 = line + 1;
    long v1 = strtol(p1, &p1, 10);
    if (v1 > 0) pct = static_cast<int>(v1);
    long v2 = strtol(p1, &p1, 10);
    if (v2 > 0) ms = static_cast<int>(v2);

    pct = constrain(pct, 5, kSafeHardMaxPct);
    ms = constrain(ms, 50, static_cast<int>(kMaxPulseMs));
    const int sign = (cmd == 'L' || cmd == 'l') ? 1 : -1;

    if (g_limits_armed && ((sign > 0 && g_enc_steer >= STEER_SOFT_LIMIT_COUNTS) ||
                           (sign < 0 && g_enc_steer <= -STEER_SOFT_LIMIT_COUNTS))) {
      stopSteer("Blocked by armed soft limit");
      return;
    }

    const int32_t duty = sign * g_steer_dir_polarity * ((PWM_MAX_DUTY * pct) / 100);
    g_start_counts = g_enc_steer;
    g_last_stall_check_enc = g_enc_steer;
    g_motion_start_ms = millis();
    g_motion_end_ms = g_motion_start_ms + static_cast<uint32_t>(ms);
    g_last_move_ms = g_motion_start_ms;
    g_cmd_duty = duty;
    g_mode = MotionMode::OPEN_LOOP_NUDGE;
    setSteerPwm(duty);

    DebugSerial.print("[NUDGE] ");
    DebugSerial.print((sign > 0) ? "LEFT" : "RIGHT");
    DebugSerial.print(" pct=");
    DebugSerial.print(pct);
    DebugSerial.print("% dur=");
    DebugSerial.print(ms);
    DebugSerial.print("ms | start=");
    DebugSerial.println(g_start_counts);
    return;
  }

  if (cmd == 'D' || cmd == 'd') {
    char* p1 = line + 1;
    char* end = nullptr;
    const float deg = strtof(p1, &end);
    if (end == p1 || !isfinite(deg)) {
      DebugSerial.println("[ERR] Usage: D <deg> [pct] (e.g. D 23 14)");
      return;
    }
    long pct = strtol(end, nullptr, 10);
    if (pct <= 0) pct = 14;
    const int32_t target_cnt = static_cast<int32_t>(lroundf(deg * STEER_COUNTS_PER_DEG));
    startClosedLoopTarget(target_cnt, static_cast<int>(pct));
    return;
  }

  if (cmd == 'G' || cmd == 'g') {
    char* p1 = line + 1;
    char* end = nullptr;
    const long target = strtol(p1, &end, 10);
    if (end == p1) {
      DebugSerial.println("[ERR] Usage: G <cnt> [pct] (e.g. G 5000 14)");
      return;
    }
    long pct = strtol(end, nullptr, 10);
    if (pct <= 0) pct = 14;
    startClosedLoopTarget(static_cast<int32_t>(target), static_cast<int>(pct));
    return;
  }
}

}  // namespace

void setup() {
  str_pcb::initTim1MotorPwm(htim1_pwm, true, false, false);
  str_pcb::forceDriveMotorsLow();
  setSteerPwm(0);

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();
  str_pcb::initEncoderTimer(htim2_steer, TIM2, GPIOA, GPIO_PIN_0, GPIO_PIN_1,
                            GPIO_AF1_TIM2, 0xFFFFFFFFU, GPIO_PULLUP);
  g_prev_tim2 = __HAL_TIM_GET_COUNTER(&htim2_steer);

  DebugSerial.begin(115200);
  delay(100);
  printHelp();
  printAngleStatus("[READY]");
}

void loop() {
  static char rx_line[64];
  static size_t rx_len = 0;
  static int32_t last_printed_enc = 0;
  static uint32_t last_print_ms = 0;

  while (DebugSerial.available() > 0) {
    const char c = static_cast<char>(DebugSerial.read());
    if (c == 's' || c == 'S' || (c == ' ' && rx_len == 0)) {
      rx_len = 0;
      stopSteer("Instant E-STOP key");
      continue;
    }
    if (c == '\n' || c == '\r') {
      rx_line[rx_len] = '\0';
      handleLine(rx_line);
      rx_len = 0;
    } else if (rx_len + 1 < sizeof(rx_line)) {
      rx_line[rx_len++] = c;
    }
  }

  const int32_t enc = updateSteerEncoder();
  const uint32_t now_ms = millis();

  if (g_mode == MotionMode::OPEN_LOOP_NUDGE) {
    if (now_ms >= g_motion_end_ms) {
      stopSteer("Nudge complete");
    } else if (g_limits_armed &&
               ((g_cmd_duty * g_steer_dir_polarity > 0 && enc >= STEER_SOFT_LIMIT_COUNTS) ||
                (g_cmd_duty * g_steer_dir_polarity < 0 && enc <= -STEER_SOFT_LIMIT_COUNTS))) {
      stopSteer("Soft end-stop reached");
    } else if (abs(enc - g_last_stall_check_enc) >= 4) {
      g_last_stall_check_enc = enc;
      g_last_move_ms = now_ms;
    } else if ((now_ms - g_last_move_ms) > kStallWindowMs) {
      stopSteer("ABORT: Nudge stall or end-stop reached");
    }
  } else if (g_mode == MotionMode::CLOSED_LOOP_GOTO) {
    const int32_t err = g_target_counts - enc;
    const int32_t abs_err = abs(err);

    if (abs_err <= kDeadbandCounts) {
      stopSteer("Reached target");
    } else if (now_ms >= g_motion_end_ms) {
      stopSteer("Timeout guard (4500ms)");
    } else if (abs_err > g_start_abs_err + kPolarityAbortMargin) {
      stopSteer("ABORT: Wrong motor polarity (error grew!)");
    } else {
      if (abs(enc - g_last_stall_check_enc) >= 4) {
        g_last_stall_check_enc = enc;
        g_last_move_ms = now_ms;
      } else if ((now_ms - g_last_move_ms) > kStallWindowMs) {
        stopSteer("ABORT: Stall or end-stop reached");
      } else {
        const int32_t min_drive = (PWM_MAX_DUTY * 9) / 100;  // 9% min crawl to overcome gearbox friction
        const int32_t mag = constrain(abs_err / 4, min_drive, g_cmd_duty);
        const int32_t dir = (err > 0) ? 1 : -1;
        setSteerPwm(dir * g_steer_dir_polarity * mag);
      }
    }
  }

  if ((enc != last_printed_enc && (now_ms - last_print_ms) >= 60) ||
      (now_ms - last_print_ms) >= 1500) {
    last_printed_enc = enc;
    last_print_ms = now_ms;
    DebugSerial.print("[TIM2] cnt=");
    DebugSerial.print(enc);
    DebugSerial.print(" (");
    DebugSerial.print(countsToDeg(enc), 2);
    DebugSerial.print(" deg) | mode=");
    DebugSerial.println(static_cast<int>(g_mode));
  }
  delay(5);
}
