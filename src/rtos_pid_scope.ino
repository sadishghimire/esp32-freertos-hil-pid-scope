/**
 * Dual-Core FreeRTOS Hardware-in-the-Loop (HIL) PID Controller & OLED Oscilloscope
 * Target: ESP32 (Dual-Core Xtensa LX6)
 *
 * Architecture:
 * - Core 1 (Priority 5): Deterministic 1 kHz discrete PID loop with integral anti-windup
 *                        over physical DAC (GPIO 25) -> ADC (GPIO 34) loopback.
 * - Core 1 (Priority 4): Event-driven disturbance task triggered by IRAM touch ISR (GPIO 4).
 * - Core 0 (Priority 2): 30 FPS SSD1306 I2C OLED renderer reading from a lock-free SPSC ring buffer.
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH    128
#define SCREEN_HEIGHT   64
#define PLOT_TOP        20
#define PLOT_BOTTOM     61

#define PIN_DAC_OUT     25
#define PIN_ADC_IN      34
#define PIN_TOUCH       4

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// Lock-free Single-Producer Single-Consumer (SPSC) ring buffer
typedef struct {
  uint8_t setpoint_y[SCREEN_WIDTH];
  uint8_t measured_y[SCREEN_WIDTH];
  volatile uint32_t write_idx;
  volatile uint32_t max_jitter_us;
  volatile float current_v;
  volatile float target_v;
  volatile bool disturbance_active;
} scope_shared_t;

static scope_shared_t g_scope = {0};
static TaskHandle_t h_disturb_task = NULL;

// IRAM-resident Touch ISR: zero-copy direct-to-task notification
void IRAM_ATTR onTouchISR() {
  BaseType_t hp_task_woken = pdFALSE;
  vTaskNotifyGiveFromISR(h_disturb_task, &hp_task_woken);
  if (hp_task_woken) {
    portYIELD_FROM_ISR();
  }
}

// Core 1 (Priority 4): Injects a 150 ms external load drop when GPIO 4 is touched
void vDisturbanceTask(void *pvParameters) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    g_scope.disturbance_active = true;
    vTaskDelay(pdMS_TO_TICKS(150));
    g_scope.disturbance_active = false;
  }
}

// Core 1 (Priority 5 - Highest): Hard real-time 1 kHz discrete PID + 1st-order plant
void vControlLoopTask(void *pvParameters) {
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_ADC_IN, ADC_11db);

  // PID gains and 1st-order plant time constant (tau = 25 ms)
  const float kp = 1.4f;
  const float ki = 18.0f;
  const float kd = 0.015f;
  const float dt = 0.001f; // 1 ms period (1000 Hz)

  float integral = 0.0f;
  float prev_err = 0.0f;
  float plant_state = 1.6f;

  // Initialize waveform buffer to screen center
  for (int i = 0; i < SCREEN_WIDTH; i++) {
    g_scope.setpoint_y[i] = 40;
    g_scope.measured_y[i] = 40;
  }

  TickType_t xLastWakeTime = xTaskGetTickCount();
  int64_t prev_time_us = esp_timer_get_time();
  uint32_t tick_counter = 0;

  for (;;) {
    vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));

    // Measure exact scheduling jitter in microseconds
    int64_t now_us = esp_timer_get_time();
    uint32_t elapsed_us = (uint32_t)(now_us - prev_time_us);
    prev_time_us = now_us;
    uint32_t jitter = (elapsed_us > 1000) ? (elapsed_us - 1000) : (1000 - elapsed_us);
    if (tick_counter > 10 && jitter > g_scope.max_jitter_us) {
      g_scope.max_jitter_us = jitter;
    }

    // Square-wave setpoint toggling every 600 ms (0.8V <-> 2.4V)
    float setpoint = ((tick_counter / 600) % 2 == 0) ? 2.4f : 0.8f;

    // Read physical ADC loopback voltage on GPIO 34
    int adc_raw = analogRead(PIN_ADC_IN);
    float measured_v = (adc_raw / 4095.0f) * 3.3f;

    // Discrete PID computation with integral anti-windup clamping
    float err = setpoint - measured_v;
    integral += err * dt;
    integral = constrain(integral, -0.15f, 0.15f);
    float derivative = (err - prev_err) / dt;
    prev_err = err;

    float u = (kp * err) + (ki * integral) + (kd * derivative);
    if (g_scope.disturbance_active) {
      u -= 1.5f; // External load disturbance
    }

    // First-order dynamic plant lag before writing to physical DAC (GPIO 25)
    plant_state += (u - plant_state) * (dt / 0.025f);
    plant_state = constrain(plant_state, 0.0f, 3.3f);

    uint8_t dac_val = (uint8_t)((plant_state / 3.3f) * 255.0f);
    dacWrite(PIN_DAC_OUT, dac_val);

    // Decimate 1000 Hz -> 125 Hz for ~1-second horizontal OLED sweep
    if (tick_counter % 8 == 0) {
      uint32_t idx = g_scope.write_idx % SCREEN_WIDTH;
      g_scope.setpoint_y[idx] = PLOT_BOTTOM - (uint8_t)((setpoint / 3.3f) * (PLOT_BOTTOM - PLOT_TOP));
      g_scope.measured_y[idx] = PLOT_BOTTOM - (uint8_t)((measured_v / 3.3f) * (PLOT_BOTTOM - PLOT_TOP));
      g_scope.write_idx++;
    }

    g_scope.current_v = measured_v;
    g_scope.target_v = setpoint;
    tick_counter++;
  }
}

// Core 0 (Priority 2): Renders 30 FPS OLED step-response waveform + RTOS HUD
void vDisplayTask(void *pvParameters) {
  Wire.begin(21, 22);
  Wire.setClock(400000); // 400 kHz Fast Mode I2C

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("SSD1306 init failed! Check wiring or 0x3D I2C address.");
    vTaskDelete(NULL);
  }

  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  uint32_t frame_count = 0;

  for (;;) {
    display.clearDisplay();

    // Top HUD: Target vs. Measured Voltage + Core 1 Max Loop Jitter
    display.setCursor(0, 0);
    display.printf("V:%.1f/%.1fV  Jit:%luus",
                   g_scope.current_v, g_scope.target_v, g_scope.max_jitter_us);

    // Status bar: Disturbance state & remaining task stack watermark
    display.setCursor(0, 8);
    display.printf("%s | Stk:%uB",
                   g_scope.disturbance_active ? "LOAD DROP!" : "PID LOCKED",
                   uxTaskGetStackHighWaterMark(NULL));

    display.drawLine(0, 16, 127, 16, SSD1306_WHITE);

    // Plot scrolling Setpoint (dotted) & Measured Response (solid)
    uint32_t head = g_scope.write_idx;
    for (int x = 1; x < SCREEN_WIDTH; x++) {
      uint32_t i0 = (head + x - 1) % SCREEN_WIDTH;
      uint32_t i1 = (head + x) % SCREEN_WIDTH;
      if (x % 3 == 0) {
        display.drawPixel(x, g_scope.setpoint_y[i1], SSD1306_WHITE);
      }
      display.drawLine(x - 1, g_scope.measured_y[i0], x, g_scope.measured_y[i1], SSD1306_WHITE);
    }

    display.display();

    // Reset peak jitter window every 5 seconds
    if (++frame_count % 150 == 0) {
      g_scope.max_jitter_us = 0;
    }

    vTaskDelay(pdMS_TO_TICKS(33)); // ~30 FPS
  }
}

void setup() {
  Serial.begin(115200);

  // Calibrate Touch Pad 0 (GPIO 4) threshold on boot
  uint16_t touch_baseline = touchRead(PIN_TOUCH);
  touchAttachInterrupt(PIN_TOUCH, onTouchISR, touch_baseline * 2 / 3);

  // Pin real-time control to Core 1 and UI rendering to Core 0
  xTaskCreatePinnedToCore(vDisturbanceTask, "Disturb",  2048, NULL, 4, &h_disturb_task, 1);
  xTaskCreatePinnedToCore(vControlLoopTask, "PID_1kHz", 4096, NULL, 5, NULL, 1);
  xTaskCreatePinnedToCore(vDisplayTask,     "OLED_UI",  4096, NULL, 2, NULL, 0);
}

void loop() {
  // Remove default Arduino loopTask so Core 1 has zero competing background tasks
  vTaskDelete(NULL);
}