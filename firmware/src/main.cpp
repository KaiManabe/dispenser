#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_ota_ops.h>
#include <freertos/queue.h>

#include <atomic>
#include <cmath>
#include <limits>

#include "Config.hpp"
#include "Control.hpp"
#include "LedPattern.hpp"
#include "hardware/Motor.hpp"
#include "hardware/PowerDelivery.hpp"
#include "network/OtaUpdater.hpp"
#include "network/SocketClient.hpp"

namespace {
namespace Pins = Config::Gpio;
namespace Pump = Config::Pump;
using Control::Command;
using Control::Operation;
using Control::Result;

/* ---------------------------------------------------------
 制御ループとネットワーク間の状態
--------------------------------------------------------- */
/** @brief 指令の処理期限を含む、キューに載せる要求。 */
struct Request {
  Command command;
  uint32_t queued_at;
};

PowerDelivery pd;
Motor motor;
LedPattern led;
SocketClient socket_client;
PowerStatus power;
bool output_fault = false;  // PWM またはタイマの初期化異常を保持する。
bool verify_boot = false;  // OTA 後に新しいスロットの動作確認が必要。
uint32_t verify_started_at = 0;

QueueHandle_t commands = nullptr;
QueueHandle_t results = nullptr;
QueueHandle_t snapshots = nullptr;
std::atomic<bool> socket_connected{false};
std::atomic<bool> power_ready{false};

/* ---------------------------------------------------------
 駆動制御
--------------------------------------------------------- */
/** @brief 照明とモータを停止し、PWM 異常を保持する。 */
void StopOutputs() {
  motor.Stop();
  if (!led.Stop()) {
    output_fault = true;
  }
}

/** @brief 物理単位を STEP パルス数と周期へ変換して駆動する。 */
Result Move(const Command& command) {
  const bool volume = command.operation == Operation::kMoveVolume;
  if (volume && Pump::kMlPerRotorRevolution <= 0) {
    return Result::kUncalibrated;
  }
  const double units_per_revolution =
      volume ? Pump::kMlPerRotorRevolution : Pump::kDegreesPerRevolution;
  const double steps_per_unit = Pump::kStepsPerRotorRevolution / units_per_revolution;
  const double step_hz = std::abs(command.speed) * steps_per_unit;
  if (!std::isfinite(step_hz) || step_hz < Pump::kMinStepHz ||
      step_hz > Pump::kMaxStepHz) {
    return Result::kOutOfRange;
  }
  const auto half_us = static_cast<uint32_t>(std::lround(Pump::kTimerHz / (2 * step_hz)));
  uint32_t steps = 0;
  if (!command.continuous) {
    const double rounded = std::round(command.amount * steps_per_unit);
    if (!std::isfinite(rounded) || rounded < 1 ||
        rounded > std::numeric_limits<uint32_t>::max()) {
      return Result::kOutOfRange;
    }
    steps = static_cast<uint32_t>(rounded);
  }
  return motor.Start(half_us, steps, command.speed < 0)
             ? Result::kOk
             : Result::kHardwareFault;
}

/** @brief ハードウェアの状態を確認してから指令を適用する。 */
Result ApplyCommand(const Command& command, uint32_t now) {
  if (command.operation == Operation::kStop) {
    motor.Stop();
    return Result::kOk;
  }
  if (ota_updater.active() || verify_boot) {
    return Result::kOtaBusy;
  }
  if (!power.ready) {
    return Result::kPowerUnavailable;
  }
  if (command.operation == Operation::kOta) {
    StopOutputs();
    return ota_updater.Start() ? Result::kOk : Result::kHardwareFault;
  }
  if (output_fault) {
    return Result::kHardwareFault;
  }
  if (command.operation == Operation::kLed) {
    led.Start(command.sequence, now);
    if (led.Tick(now)) {
      return Result::kOk;
    }
    StopOutputs();
    return Result::kHardwareFault;
  }
  return Move(command);
}

/** @brief PD 異常時は赤、通常時は緑、OTA 中は 4 Hz の緑点滅で表示する。 */
void UpdatePowerLamp(uint32_t now, bool ota_active) {
  const bool red = !power.ready || (output_fault && !ota_active);
  const bool off = !red && ota_active && (now / Config::Led::kOtaHalfPeriodMs) % 2;
  const int mode = off ? -1 : red ? HIGH : LOW;
  static int previous = HIGH;
  if (previous == mode) {
    return;
  }
  const auto pin = static_cast<gpio_num_t>(Pins::kPowerLed);
  if (off) {
    gpio_set_direction(pin, GPIO_MODE_INPUT);  // 両色を駆動しない。
  } else {
    gpio_set_level(pin, mode);
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
  }
  previous = mode;
}

/** @brief RPR220 を標本化して監視スナップショットに反映する。 */
void PublishStatus(uint32_t now) {
  static uint32_t sampled_at = millis() - Config::PhotoRef::kSampleMs;
  if (now - sampled_at < Config::PhotoRef::kSampleMs) {
    return;
  }
  sampled_at = now;
  const uint16_t adc = analogRead(Pins::kPhoto);
  Control::Status status;
  status.power = power;
  status.motor = motor.Status();
  status.uptime_ms = now;
  status.photo_adc = adc;
  status.cup_present = adc <= Config::PhotoRef::kThreshold;
  status.output_fault = output_fault;
  status.led_running = led.running();
  status.led_percent = led.percent();
  status.led_step_count = led.step_count();
  status.led_completed_steps = led.completed_steps();
  if (snapshots != nullptr) {
    xQueueOverwrite(snapshots, &status);
  }
}

/** @brief OTA 後に電源・駆動初期化・サーバー接続を確認して新イメージを確定する。 */
void VerifyBoot(uint32_t now, bool connected) {
  if (!verify_boot) {
    return;
  }
  if (connected && power.ready && !output_fault &&
      esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
    verify_boot = false;
  } else if (now - verify_started_at >= Config::Ota::kBootVerifyTimeoutMs) {
    verify_boot = false;
    StopOutputs();
    output_fault = true;
    if (esp_ota_mark_app_invalid_rollback_and_reboot() != ESP_OK) {
      Serial.println("Could not roll back unverified OTA image");
    }
  }
}
}  // namespace

/* ---------------------------------------------------------
 通信タスクからの制御 API
--------------------------------------------------------- */
namespace Control {
Result Execute(const Command& command) {
  const Request request{command, millis()};
  Result result;
  xQueueReset(results);
  if (xQueueSend(commands, &request, 0) != pdTRUE ||
      xQueueReceive(results, &result, pdMS_TO_TICKS(Config::Network::kCommandTimeoutMs)) != pdTRUE) {
    return Result::kTimeout;
  }
  return result;
}

Status ReadStatus() {
  Status status;
  xQueuePeek(snapshots, &status, 0);
  return status;
}

bool IsPowerReady() {
  return power_ready.load();
}

void SetSocketConnected(bool connected) {
  socket_connected.store(connected);
}
}  // namespace Control

/* ---------------------------------------------------------
 Arduino エントリポイント
--------------------------------------------------------- */
/** @brief Arduino の起動直後の確定を延期し、制御ループで OTA を確認する。 */
extern "C" bool verifyRollbackLater() {
  return true;
}

/** @brief 電源 LED と駆動出力を安全な状態で初期化する。 */
void setup() {
  gpio_set_level(static_cast<gpio_num_t>(Pins::kPowerLed), HIGH);
  pinMode(Pins::kPowerLed, OUTPUT);
  const bool motor_ok = motor.Begin();
  const bool led_ok = led.Begin();
  output_fault = !motor_ok || !led_ok;
  Serial.begin(Config::kSerialBaud);
  analogReadResolution(Config::PhotoRef::kAdcBits);
  pinMode(Pins::kPhoto, INPUT);
  pd.Begin();
  esp_ota_img_states_t running_state;
  verify_boot = esp_ota_get_state_partition(esp_ota_get_running_partition(),
                                            &running_state) == ESP_OK &&
                running_state == ESP_OTA_IMG_PENDING_VERIFY;
  verify_started_at = millis();
  commands = xQueueCreate(1, sizeof(Request));
  results = xQueueCreate(1, sizeof(Result));
  snapshots = xQueueCreate(1, sizeof(Control::Status));
  if (commands == nullptr || results == nullptr || snapshots == nullptr ||
      !socket_client.Begin()) {
    Serial.println("Could not start socket task");
  }
}

/** @brief ソケットや HTTP の待ち時間から独立して電源と駆動を制御する。 */
void loop() {
  static uint32_t polled_at = 0;
  static bool outputs_allowed = false;
  const uint32_t poll_time = millis();
  if (poll_time - polled_at >= Config::Pd::kPollMs) {
    polled_at = poll_time;
    power = pd.Poll(poll_time);
    power_ready.store(power.ready);
  }
  const uint32_t now = millis();
  const bool connected = socket_connected.load();
  VerifyBoot(now, connected);
  const bool ota_active = ota_updater.active();
  if (power.ready && !output_fault && !ota_active) {
    outputs_allowed = true;
    if (!led.Tick(now)) {
      StopOutputs();
    } else if (!connected && motor.Status().active) {
      motor.Stop();
    } else {
      motor.Tick();
    }
  } else if (outputs_allowed) {
    StopOutputs();
    outputs_allowed = false;
  }

  Request request{};
  if (commands != nullptr && xQueueReceive(commands, &request, 0) == pdTRUE) {
    Result result = Result::kDisconnected;
    if (connected && millis() - request.queued_at < Config::Network::kCommandTimeoutMs) {
      result = ApplyCommand(request.command, now);
    }
    xQueueOverwrite(results, &result);
  }
  UpdatePowerLamp(now, ota_updater.active());
  PublishStatus(now);
  delay(1);
}
