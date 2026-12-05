#ifndef __POWERDELIVERY_HPP__
#define __POWERDELIVERY_HPP__

#include <cstddef>
#include <cstdint>

/** @brief STUSB4500 から読み取った電源契約の状態。 */
struct PowerStatus {
  bool bus_ok = false;
  bool attached = false;
  bool explicit_contract = false;
  bool ready = false;  // 駆動に十分な契約を確認済み。
  uint8_t source_pdo = 0;  // RDO 内の供給側オブジェクト番号。
  uint16_t voltage_min_mv = 0;  // 0 は電圧を特定できない場合。
  uint16_t voltage_max_mv = 0;
  uint16_t current_ma = 0;  // RDO の動作電流。
};

/** @brief USB PD 契約を監視し、必要に応じて受電 PDO を再設定する。 */
class PowerDelivery {
 public:
  /** @brief SCL パルスと STOP を生成して I²C を開始する。 */
  void Begin();
  /** @brief 契約を確認し、電源と I²C の状態を返す。 */
  PowerStatus Poll(uint32_t now);

 private:
  /** @brief I²C ラインを復旧して Wire を開始する。 */
  void StartBus(uint32_t now);
  /** @brief バスと確認中の契約を無効にする。 */
  PowerStatus BusError(uint32_t now);
  /** @brief STUSB4500 の連続したレジスタを読む。 */
  bool Read(uint8_t reg, uint8_t* data, size_t size);
  /** @brief STUSB4500 の連続したレジスタに書く。 */
  bool Write(uint8_t reg, const uint8_t* data, size_t size);
  /** @brief 受信メッセージから再契約の完了と供給可能な電圧を記録する。 */
  bool ObserveMessage();
  /** @brief 有効な受電 PDO から契約電圧の範囲を決める。 */
  bool ReadSinkBounds(PowerStatus& status);
  /** @brief 揮発性の受電 PDO を設定して Soft Reset を送信する。 */
  bool RequestContract(uint16_t first_mv, uint16_t second_mv);
  /** @brief 直前の契約状態に応じて次の受電プロファイルを試す。 */
  bool TryNextProfile(uint32_t now, const PowerStatus& status);

  bool bus_ready_ = false;
  bool attached_ = false;
  bool waiting_ = false;  // PDO 書き換え後、以前の契約の利用を防ぐ。
  bool saw_transition_ = false;
  uint32_t bus_attempt_at_ = 0;
  uint32_t attached_at_ = 0;
  uint32_t requested_at_ = 0;
  uint32_t candidate_at_ = 0;
  uint32_t candidate_rdo_ = 0;
  uint16_t candidate_min_mv_ = 0;
  uint16_t candidate_max_mv_ = 0;
  uint16_t advertised_mv_ = 0;  // Source_Capabilities から選んだ再契約候補。
  unsigned next_profile_ = 0;
};

#endif
