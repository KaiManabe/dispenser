#ifndef __CONTROL_HPP__
#define __CONTROL_HPP__

#include <cstddef>
#include <cstdint>

#include "LedPattern.hpp"
#include "hardware/Motor.hpp"
#include "hardware/PowerDelivery.hpp"

namespace Control {
/** @brief TCP から受け付ける制御種別。 */
enum class Operation { kMoveDegrees, kMoveVolume, kLed, kStop, kOta };

/** @brief 通信タスクから制御ループへ渡す指令。 */
struct Command {
  Operation operation;
  double speed = 0;  // 正転は正、逆転は負。
  double amount = 0;  // 回転角度または容量の大きさ。
  bool continuous = false;
  LedSequence sequence{};
};

/** @brief 指令の処理結果。 */
enum class Result {
  kOk,
  kDisconnected,
  kPowerUnavailable,
  kHardwareFault,
  kOtaBusy,
  kUncalibrated,
  kOutOfRange,
  kTimeout,
};

/** @brief 制御ループから通信タスクへ渡す監視スナップショット。 */
struct Status {
  PowerStatus power;
  MotorStatus motor;
  uint32_t uptime_ms = 0;
  uint16_t photo_adc = 0;
  bool cup_present = false;
  bool output_fault = false;
  bool led_running = false;
  float led_percent = 0;
  size_t led_step_count = 0;
  size_t led_completed_steps = 0;
};

/** @brief 制御ループへ指令を送り、処理結果を待つ。 */
Result Execute(const Command& command);
/** @brief 制御ループの最新スナップショットを取得する。 */
Status ReadStatus();
/** @brief 駆動に十分な電源契約の確認状態を取得する。 */
bool IsPowerReady();
/** @brief TCP が切断されたときに制御ループへ通知する。 */
void SetSocketConnected(bool connected);
}  // namespace Control

#endif
