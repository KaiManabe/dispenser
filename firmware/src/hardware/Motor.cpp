#include "hardware/Motor.hpp"

#include <Arduino.h>
#include <hal/gpio_ll.h>

#include "Config.hpp"

namespace {
namespace Pins = Config::Gpio;
namespace Pump = Config::Pump;
}  // namespace

/* ---------------------------------------------------------
 モータドライバ
--------------------------------------------------------- */
bool Motor::Begin() {
  for (const int pin : {Pins::kEnable, Pins::kSleep, Pins::kStep, Pins::kDirection}) {
    gpio_ll_set_level(&GPIO, pin, 0);
    pinMode(pin, OUTPUT);
  }
  digitalWrite(Pins::kDirection, Pump::kForwardDirectionLevel);
  pinMode(Pins::kMotorFault, INPUT_PULLUP);

  gptimer_config_t config{};
  config.clk_src = GPTIMER_CLK_SRC_DEFAULT;
  config.direction = GPTIMER_COUNT_UP;
  config.resolution_hz = Pump::kTimerHz;
  gptimer_event_callbacks_t callbacks{};
  callbacks.on_alarm = OnAlarm;
  initialized_ = gptimer_new_timer(&config, &timer_) == ESP_OK &&
                 gptimer_register_event_callbacks(timer_, &callbacks, this) == ESP_OK &&
                 gptimer_enable(timer_) == ESP_OK;
  fault_ = !initialized_;
  return initialized_;
}

bool Motor::Start(uint32_t half_period_us, uint32_t steps, bool reverse) {
  Stop();
  if (!initialized_) {
    return false;
  }

  gptimer_alarm_config_t alarm{};
  alarm.alarm_count = half_period_us;
  alarm.flags.auto_reload_on_alarm = true;
  if (gptimer_set_raw_count(timer_, 0) != ESP_OK ||
      gptimer_set_alarm_action(timer_, &alarm) != ESP_OK) {
    fault_ = true;
    return false;
  }
  fault_ = false;
  half_period_us_ = half_period_us;
  reverse_ = reverse;
  // STEP が停止した状態で DIR を切り替え、ドライバの起動待ちを設ける。
  const int direction = reverse ? !Pump::kForwardDirectionLevel : Pump::kForwardDirectionLevel;
  digitalWrite(Pins::kDirection, direction);
  taskENTER_CRITICAL(&pulse_lock_);
  remaining_ = steps;
  continuous_ = steps == 0;
  pulse_active_ = true;
  taskEXIT_CRITICAL(&pulse_lock_);
  digitalWrite(Pins::kSleep, HIGH);
  woke_at_ = micros();
  return true;
}

void Motor::Tick() {
  if (half_period_us_ == 0 || micros() - woke_at_ < Pump::kWakeUs) {
    return;
  }
  if (!digitalRead(Pins::kMotorFault)) {
    fault_ = true;
    Stop();
    return;
  }
  taskENTER_CRITICAL(&pulse_lock_);
  const bool active = pulse_active_;
  taskEXIT_CRITICAL(&pulse_lock_);
  if (!active) {
    Stop();
  } else if (!timer_running_) {
    digitalWrite(Pins::kEnable, HIGH);
    timer_running_ = gptimer_start(timer_) == ESP_OK;
    if (!timer_running_) {
      fault_ = true;
      Stop();
    }
  }
}

void Motor::Stop() {
  taskENTER_CRITICAL(&pulse_lock_);
  gpio_ll_set_level(&GPIO, Pins::kEnable, 0);
  gpio_ll_set_level(&GPIO, Pins::kSleep, 0);
  gpio_ll_set_level(&GPIO, Pins::kStep, 0);
  pulse_active_ = false;
  step_high_ = false;
  taskEXIT_CRITICAL(&pulse_lock_);
  if (timer_running_) {
    if (gptimer_stop(timer_) != ESP_OK) {
      initialized_ = false;  // 次の駆動指令も拒否する。
      fault_ = true;
    }
    timer_running_ = false;
  }
  half_period_us_ = 0;
}

MotorStatus Motor::Status() {
  MotorStatus status{};
  taskENTER_CRITICAL(&pulse_lock_);
  status.active = pulse_active_;
  taskEXIT_CRITICAL(&pulse_lock_);
  status.fault = fault_;
  if (status.active && timer_running_) {
    const double steps_per_second = Pump::kTimerHz / (2.0 * half_period_us_);
    const double rotor_rps = (reverse_ ? -steps_per_second : steps_per_second) /
                             Pump::kStepsPerRotorRevolution;
    status.rotor_deg_s = rotor_rps * Pump::kDegreesPerRevolution;
    status.motor_rpm = rotor_rps * Pump::kMotorGearRatio * 60;
    status.flow_ml_s = rotor_rps * Pump::kMlPerRotorRevolution;
  }
  return status;
}

/* ---------------------------------------------------------
 STEP 割り込み
--------------------------------------------------------- */
bool IRAM_ATTR Motor::OnAlarm(gptimer_handle_t, const gptimer_alarm_event_data_t*,
                             void* user) {
  auto& motor = *static_cast<Motor*>(user);
  portENTER_CRITICAL_ISR(&motor.pulse_lock_);
  if (motor.pulse_active_) {
    motor.step_high_ = !motor.step_high_;
    gpio_ll_set_level(&GPIO, Pins::kStep, motor.step_high_);
    if (!motor.continuous_) {
      if (motor.step_high_) {
        --motor.remaining_;
      } else if (motor.remaining_ == 0) {
        motor.pulse_active_ = false;  // 最終パルスの立ち下がりまで出力する。
      }
    }
  }
  portEXIT_CRITICAL_ISR(&motor.pulse_lock_);
  return false;
}
