#include <Arduino.h>
#include <stdint.h>

#include "robot_config.h"
#include "str_pcb_hw.h"

// J_USART2 (PA2=TX, PA3=RX) at 115200 baud via PL2303 USB-UART
Uart DebugSerial(PA3, PA2);

namespace {

TIM_HandleTypeDef htim2_enc1;  // J_ENC1: PA0/PA1 (Front Steering)
TIM_HandleTypeDef htim3_enc2;  // J_ENC2: PC6/PC7 (Rear Left Wheel)
TIM_HandleTypeDef htim4_enc3;  // J_ENC3: PB6/PB7 (Rear Right Wheel)

int32_t g_cnt1 = 0;
int32_t g_cnt2 = 0;
int32_t g_cnt3 = 0;

uint32_t g_prev1 = 0;
uint16_t g_prev2 = 0;
uint16_t g_prev3 = 0;

bool g_pullup_enabled = true;

void updateCounts() {
  const uint32_t raw1 = __HAL_TIM_GET_COUNTER(&htim2_enc1);
  const uint16_t raw2 = static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(&htim3_enc2));
  const uint16_t raw3 = static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(&htim4_enc3));

  g_cnt1 += static_cast<int32_t>(raw1 - g_prev1);
  g_cnt2 += static_cast<int16_t>(raw2 - g_prev2);
  g_cnt3 += static_cast<int16_t>(raw3 - g_prev3);

  g_prev1 = raw1;
  g_prev2 = raw2;
  g_prev3 = raw3;
}

void printStatus() {
  const int a0 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);
  const int a1 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1);
  const int c6 = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_6);
  const int c7 = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7);
  const int b6 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6);
  const int b7 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7);

  DebugSerial.print("ENC1(TIM2 PA0/1)=");
  DebugSerial.print(g_cnt1);
  DebugSerial.print(" [");
  DebugSerial.print(a0);
  DebugSerial.print(",");
  DebugSerial.print(a1);
  DebugSerial.print("] | ENC2(TIM3 PC6/7)=");
  DebugSerial.print(g_cnt2);
  DebugSerial.print(" [");
  DebugSerial.print(c6);
  DebugSerial.print(",");
  DebugSerial.print(c7);
  DebugSerial.print("] | ENC3(TIM4 PB6/7)=");
  DebugSerial.print(g_cnt3);
  DebugSerial.print(" [");
  DebugSerial.print(b6);
  DebugSerial.print(",");
  DebugSerial.print(b7);
  DebugSerial.print("] (");
  DebugSerial.print(g_pullup_enabled ? "PU" : "NP");
  DebugSerial.println(")");
}

}  // namespace

void setup() {
  str_pcb::forceAllMotorsLow();
  str_pcb::initAllEncoders(htim2_enc1, htim3_enc2, htim4_enc3, GPIO_PULLUP);

  g_prev1 = __HAL_TIM_GET_COUNTER(&htim2_enc1);
  g_prev2 = static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(&htim3_enc2));
  g_prev3 = static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(&htim4_enc3));

  DebugSerial.begin(115200);
  delay(100);
  DebugSerial.println("\n=== STR_PCB HARDWARE ENCODER TEST (TIM1 MOTORS OFF) ===");
  DebugSerial.println("ENC1: TIM2 (PA0/PA1) | ENC2: TIM3 (PC6/PC7) | ENC3: TIM4 (PB6/PB7)");
  DebugSerial.println("Commands: 'z' = reset 0 | 'p' = print now | 'u' = toggle PULLUP/NOPULL");
  printStatus();
}

void loop() {
  static int32_t last1 = 0, last2 = 0, last3 = 0;
  static uint32_t last_print_ms = 0;

  while (DebugSerial.available() > 0) {
    const char c = static_cast<char>(DebugSerial.read());
    if (c == 'z' || c == 'Z') {
      g_cnt1 = 0;
      g_cnt2 = 0;
      g_cnt3 = 0;
      last1 = 0;
      last2 = 0;
      last3 = 0;
      DebugSerial.println("[ZERO] All encoder counts reset to 0");
      printStatus();
    } else if (c == 'p' || c == 'P') {
      printStatus();
    } else if (c == 'u' || c == 'U') {
      g_pullup_enabled = !g_pullup_enabled;
      str_pcb::setEncoderPullMode(g_pullup_enabled ? GPIO_PULLUP : GPIO_NOPULL);
      DebugSerial.print("[PULL] Input mode set to ");
      DebugSerial.println(g_pullup_enabled ? "GPIO_PULLUP" : "GPIO_NOPULL");
      printStatus();
    }
  }

  updateCounts();
  const uint32_t now_ms = millis();
  const bool changed = (g_cnt1 != last1 || g_cnt2 != last2 || g_cnt3 != last3);
  if ((changed && (now_ms - last_print_ms) >= 50) || (now_ms - last_print_ms) >= 1000) {
    last1 = g_cnt1;
    last2 = g_cnt2;
    last3 = g_cnt3;
    last_print_ms = now_ms;
    printStatus();
  }
  delay(5);
}
