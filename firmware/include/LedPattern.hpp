#ifndef __LEDPATTERN_HPP__
#define __LEDPATTERN_HPP__

#include <array>
#include <cstddef>
#include <cstdint>

#include "Config.hpp"

/** @brief 明るさの線形補間と、その到達後の待機を定義する。 */
struct LedPatternStep {
  float percent;
  uint32_t lerp_ms;
  uint32_t delay_ms;
};

/** @brief 指令で受け取った LED シーケンス。 */
struct LedSequence {
  std::array<LedPatternStep, Config::Led::kMaxSteps> steps{};
  size_t size = 0;
};

/** @brief パターンを進め、照明 LED の明るさを PWM へ反映する。 */
class LedPattern {
 public:
  /** @brief 消灯状態で PWM を準備する。 */
  bool Begin();
  /** @brief 現在の明るさから新しいパターンを実行する。 */
  void Start(const LedSequence& sequence, uint32_t now);
  /** @brief 時刻に合わせてシーケンスを進める。 */
  bool Tick(uint32_t now);
  /** @brief シーケンスを中止して消灯する。 */
  bool Stop();
  /** @brief LED の出力指令値を百分率で返す。 */
  float percent() const { return percent_; }
  /** @brief シーケンスの実行中かを返す。 */
  bool running() const { return step_ < sequence_.size; }
  /** @brief 最後に受け付けたシーケンスの総ステップ数を返す。 */
  size_t step_count() const { return sequence_.size; }
  /** @brief 補間と待機を終えたステップの数を返す。 */
  size_t completed_steps() const { return step_; }

 private:
  /** @brief PWM デューティを更新し、失敗時には出力を無効にする。 */
  bool ApplyDuty();

  LedSequence sequence_;  // 指令キューから独立して実行するためのコピー。
  size_t step_ = 0;
  uint32_t step_at_ = 0;
  float from_percent_ = 0;
  float percent_ = 0;
  uint32_t duty_ = 0;
  bool available_ = false;
};

#endif
