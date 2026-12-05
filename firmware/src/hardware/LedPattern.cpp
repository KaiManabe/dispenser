#include "LedPattern.hpp"

#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/ledc.h>

#include <cmath>

#include "Config.hpp"

namespace {
namespace Pwm = Config::Led;
}  // namespace

/* ---------------------------------------------------------
 照明 PWM とシーケンス
--------------------------------------------------------- */
bool LedPattern::Begin() {
  digitalWrite(Config::Gpio::kLed, LOW);
  pinMode(Config::Gpio::kLed, OUTPUT);
  ledc_timer_config_t timer{};
  timer.speed_mode = Pwm::kPwmMode;
  timer.timer_num = Pwm::kPwmTimer;
  timer.duty_resolution = static_cast<ledc_timer_bit_t>(Pwm::kPwmBits);
  timer.freq_hz = Pwm::kPwmHz;
  timer.clk_cfg = LEDC_USE_XTAL_CLK;

  ledc_channel_config_t channel{};
  channel.gpio_num = Config::Gpio::kLed;
  channel.speed_mode = Pwm::kPwmMode;
  channel.channel = Pwm::kPwmChannel;
  channel.timer_sel = Pwm::kPwmTimer;
  available_ = ledc_timer_config(&timer) == ESP_OK &&
               ledc_channel_config(&channel) == ESP_OK &&
               ledc_set_duty(Pwm::kPwmMode, Pwm::kPwmChannel, 0) == ESP_OK &&
               ledc_update_duty(Pwm::kPwmMode, Pwm::kPwmChannel) == ESP_OK;
  if (!available_) {
    gpio_reset_pin(static_cast<gpio_num_t>(Config::Gpio::kLed));
    digitalWrite(Config::Gpio::kLed, LOW);
    pinMode(Config::Gpio::kLed, OUTPUT);
  }
  return available_;
}

void LedPattern::Start(const LedSequence& sequence, uint32_t now) {
  sequence_ = sequence;
  step_ = 0;
  step_at_ = now;
  from_percent_ = percent_;
}

bool LedPattern::Tick(uint32_t now) {
  while (running()) {
    const auto& step = sequence_.steps[step_];
    const uint32_t elapsed = now - step_at_;
    const float target = step.percent;
    if (elapsed < step.lerp_ms) {
      percent_ = from_percent_ + (target - from_percent_) *
                                    (static_cast<float>(elapsed) / step.lerp_ms);
      break;
    }
    percent_ = target;
    if (elapsed - step.lerp_ms < step.delay_ms) {
      break;
    }
    step_at_ += step.lerp_ms + step.delay_ms;
    from_percent_ = target;
    ++step_;
  }
  return ApplyDuty();
}

bool LedPattern::Stop() {
  sequence_.size = 0;
  step_ = 0;
  percent_ = 0;
  return ApplyDuty();
}

bool LedPattern::ApplyDuty() {
  if (!available_) {
    return false;
  }
  const auto duty = static_cast<uint32_t>(
      std::lround(percent_ * Pwm::kMaxDuty / 100));
  if (duty == duty_) {
    return true;
  }
  if (ledc_set_duty(Pwm::kPwmMode, Pwm::kPwmChannel, duty) != ESP_OK ||
      ledc_update_duty(Pwm::kPwmMode, Pwm::kPwmChannel) != ESP_OK) {
    ledc_stop(Pwm::kPwmMode, Pwm::kPwmChannel, 0);
    gpio_reset_pin(static_cast<gpio_num_t>(Config::Gpio::kLed));
    digitalWrite(Config::Gpio::kLed, LOW);
    pinMode(Config::Gpio::kLed, OUTPUT);
    available_ = false;
    sequence_.size = 0;
    step_ = 0;
    percent_ = 0;
    return false;
  }
  duty_ = duty;
  return true;
}
