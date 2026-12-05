#ifndef __MOTOR_HPP__
#define __MOTOR_HPP__

#include <driver/gptimer.h>
#include <freertos/FreeRTOS.h>

/** @brief DRV8425 の動作状態と STEP パルスから算出した速度。 */
struct MotorStatus {
  bool active = false;  // 起動待ちを含む。
  bool fault = false;  // nFAULT またはタイマ異常による停止を記録する。
  double rotor_deg_s = 0;
  double motor_rpm = 0;
  double flow_ml_s = 0;
};

/** @brief STEP パルスをハードウェアタイマで生成し、立ち上がりを数える。 */
class Motor {
 public:
  /** @brief 出力を停止状態に初期化し、タイマを準備する。 */
  bool Begin();
  /** @brief 指定した方向・パルス周期・回数で駆動する。回数 0 は連続駆動。 */
  bool Start(uint32_t half_period_us, uint32_t steps, bool reverse);
  /** @brief 起動待ち、駆動完了、ドライバ異常を処理する。 */
  void Tick();
  /** @brief ドライバを無効にして STEP を停止する。 */
  void Stop();
  /** @brief パルス周波数から計算した速度と動作状態を返す。 */
  MotorStatus Status();

 private:
  /** @brief タイマ割り込みで STEP のエッジを生成する。 */
  static bool OnAlarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t* event,
                      void* user);

  gptimer_handle_t timer_ = nullptr;
  portMUX_TYPE pulse_lock_ = portMUX_INITIALIZER_UNLOCKED;  // ISR と制御ループで共有。
  uint32_t remaining_ = 0;
  bool continuous_ = false;
  bool step_high_ = false;
  bool pulse_active_ = false;
  uint32_t half_period_us_ = 0;
  uint32_t woke_at_ = 0;
  bool reverse_ = false;  // 回転速度の符号に反映する方向。
  bool timer_running_ = false;
  bool fault_ = false;
  bool initialized_ = false;
};

#endif
