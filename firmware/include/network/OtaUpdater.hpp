#ifndef __OTAUPDATER_HPP__
#define __OTAUPDATER_HPP__

#include <atomic>
#include <cstdint>

/** @brief 別タスクでマニフェストとファームウェアを取得し、OTA スロットへ書く。 */
class OtaUpdater {
 public:
  /** @brief ブラウザへ公開する OTA の進行状態。 */
  enum class State {
    kIdle,
    kChecking,
    kDownloading,
    kVerifying,
    kRebooting,
    kFailed,
  };

  /** @brief 出力停止後に更新タスクを開始する。制御ループから呼ぶ。 */
  bool Start();
  /** @brief 駆動を禁止する更新処理中かを返す。 */
  bool active() const;
  /** @brief 監視用の進行状態を返す。 */
  State state() const { return state_.load(); }
  /** @brief ダウンロードの進捗を百分率で返す。 */
  unsigned progress() const { return progress_.load(); }
  /** @brief 監視用に失敗の原因を返す。 */
  const char* error() const { return error_.load(); }

 private:
  /** @brief FreeRTOS のタスクエントリ。 */
  static void Task(void* user);
  /** @brief マニフェストを取得し、手動で指示された更新を実行する。 */
  void Run();
  /** @brief 失敗理由を保存し、駆動禁止状態を解除する。 */
  void Fail(const char* reason);

  std::atomic<State> state_{State::kIdle};
  std::atomic<unsigned> progress_{0};
  std::atomic<const char*> error_{""};
};

extern OtaUpdater ota_updater;

#endif
