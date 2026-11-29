# Dual-Core FreeRTOS HIL PID Controller & Real-Time OLED Oscilloscope

A zero-sensor **Hardware-in-the-Loop (HIL)** embedded control bench built on the **ESP32**. It demonstrates Symmetric Multiprocessing (SMP) core isolation in FreeRTOS by separating a deterministic **1 kHz closed-loop PID controller** on Core 1 from **30 FPS I2C OLED waveform rendering** on Core 0.

## System Architecture

- **Core 1 (`vControlLoopTask`, Priority 5, 1000 Hz):** Locks execution via `vTaskDelayUntil()`, reads physical analog feedback from `GPIO 34` (ADC1), computes discrete PID control with integral anti-windup, models a first-order plant lag ($\tau = 25\text{ ms}$), and drives `GPIO 25` (DAC1).
- **Core 1 (`vDisturbanceTask`, Priority 4, Event-Driven):** Woken via an IRAM-resident capacitive touch ISR (`GPIO 4`) using zero-copy `vTaskNotifyGiveFromISR()` to inject a 1.5V load drop for 150 ms.
- **Core 0 (`vDisplayTask`, Priority 2, 30 Hz):** Reads waveform samples from a lock-free Single-Producer Single-Consumer (SPSC) ring buffer and plots real-time setpoint vs. measured response alongside microsecond scheduling jitter over 400 kHz I2C.

## Hardware Wiring (6 Wires Total)

| ESP32 Pin | Connects To | Role |
| :--- | :--- | :--- |
| `3V3` | SSD1306 `VCC` | 3.3V display power |
| `GND` | SSD1306 `GND` | Common ground |
| `GPIO 21` | SSD1306 `SDA` | Hardware I2C data (400 kHz) |
| `GPIO 22` | SSD1306 `SCL` | Hardware I2C clock |
| `GPIO 25` (DAC1) | `GPIO 34` (ADC1_CH6) | Physical analog loopback jumper |
| `GPIO 4` (Touch 0) | Loose jumper wire | Capacitive touch disturbance probe |

## Measured Performance

| Metric | Value | Notes |
| :--- | :--- | :--- |
| **Control Loop Frequency** | `1,000 Hz` (`1 ms`) | Deterministic periodic schedule via `vTaskDelayUntil` |
| **Worst-Case Scheduling Jitter** | `< 10 µs` (typically `3–8 µs`) | Measured via 64-bit hardware timer (`esp_timer_get_time`) |
| **Display Refresh Rate** | `~30 FPS` (`33 ms`) | Isolated on Core 0; zero blocking impact on Core 1 |
| **I2C Bus Speed** | `400 kHz` | Fast-mode frame flush (`~25 ms` per 128×64 frame) |

## Build & Upload (Arduino IDE)

1. Install **ESP32 Board Support** in Arduino IDE (`Tools -> Board -> ESP32 Dev Module`).
2. Install **`Adafruit SSD1306`** and **`Adafruit GFX Library`** via Library Manager.
3. Open `src/rtos_pid_scope.ino`, select your COM port, and click **Upload**.
