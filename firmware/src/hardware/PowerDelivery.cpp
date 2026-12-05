#include "hardware/PowerDelivery.hpp"

#include <Arduino.h>
#include <Wire.h>
#include <driver/gpio.h>

#include <algorithm>
#include <cstring>
#include <iterator>

#include "Config.hpp"

namespace {
namespace Pd = Config::Pd;
namespace Reg = Config::Pd::Register;
namespace Pins = Config::Gpio;

/* ---------------------------------------------------------
 I²C と PDO の補助関数
--------------------------------------------------------- */
/** @brief SCL を解放し、ターゲットによるクロック保持の終了を待つ。 */
bool ReleaseClock() {
  digitalWrite(Pins::kPdScl, HIGH);
  const uint32_t started = micros();
  while (!digitalRead(Pins::kPdScl)) {
    if (micros() - started >= Pd::kRecoveryClockTimeoutUs) {
      return false;
    }
    delayMicroseconds(5);
  }
  return true;
}

/** @brief リトルエンディアンの PDO または RDO を復元する。 */
uint32_t FromLe32(const uint8_t* bytes) {
  return uint32_t{bytes[0]} | (uint32_t{bytes[1]} << 8) |
         (uint32_t{bytes[2]} << 16) | (uint32_t{bytes[3]} << 24);
}

/** @brief 固定 PDO の電圧を mV で返す。 */
uint16_t PdoVoltage(uint32_t pdo) {
  return ((pdo >> 10) & Pd::kPdoFieldMask) * Pd::kVoltageUnitMv;
}

/** @brief 固定 PDO または RDO の下位電流フィールドを mA で返す。 */
uint16_t ObjectCurrent(uint32_t object) {
  return (object & Pd::kPdoFieldMask) * Pd::kCurrentUnitMa;
}

/** @brief 固定電圧の PDO かを判定する。 */
bool IsFixedPdo(uint32_t pdo) {
  return pdo >> 30 == 0;
}
}  // namespace

/* ---------------------------------------------------------
 I²C バス
--------------------------------------------------------- */
void PowerDelivery::Begin() {
  StartBus(millis());
}

void PowerDelivery::StartBus(uint32_t now) {
  bus_attempt_at_ = now;
  for (const int pin : {Pins::kPdSda, Pins::kPdScl}) {
    gpio_set_level(static_cast<gpio_num_t>(pin), HIGH);
    pinMode(pin, OUTPUT_OPEN_DRAIN);
    digitalWrite(pin, HIGH);
  }

  bool released = ReleaseClock();
  for (unsigned pulse = 0; pulse < Pd::kRecoveryPulses && released; ++pulse) {
    digitalWrite(Pins::kPdScl, LOW);
    delayMicroseconds(Pd::kRecoveryHalfPeriodUs);
    released = ReleaseClock();
    delayMicroseconds(Pd::kRecoveryHalfPeriodUs);
  }
  if (released) {
    // バスクリアのパルス中は SDA を解放し、最後に STOP を送る。
    digitalWrite(Pins::kPdScl, LOW);
    digitalWrite(Pins::kPdSda, LOW);
    delayMicroseconds(Pd::kRecoveryHalfPeriodUs);
    released = ReleaseClock();
    delayMicroseconds(Pd::kRecoveryHalfPeriodUs);
    digitalWrite(Pins::kPdSda, HIGH);
    delayMicroseconds(Pd::kRecoveryHalfPeriodUs);
  }
  pinMode(Pins::kPdSda, INPUT);
  pinMode(Pins::kPdScl, INPUT);
  bus_ready_ = released && digitalRead(Pins::kPdSda) &&
               digitalRead(Pins::kPdScl) &&
               Wire.begin(Pins::kPdSda, Pins::kPdScl, Pd::kI2cHz);
  if (bus_ready_) {
    Wire.setTimeOut(Pd::kI2cTimeoutMs);
  }
}

PowerStatus PowerDelivery::BusError(uint32_t now) {
  Wire.end();
  bus_ready_ = false;
  bus_attempt_at_ = now;
  attached_at_ = now;
  candidate_rdo_ = 0;
  next_profile_ = 0;
  advertised_mv_ = 0;
  saw_transition_ = false;
  return {};
}

bool PowerDelivery::Read(uint8_t reg, uint8_t* data, size_t size) {
  Wire.beginTransmission(Pd::kAddress);
  const bool queued = Wire.write(reg) == 1;
  if (Wire.endTransmission(!queued) != 0 || !queued ||
      Wire.requestFrom(Pd::kAddress, size, true) != size) {
    return false;
  }
  return Wire.readBytes(data, size) == size;
}

bool PowerDelivery::Write(uint8_t reg, const uint8_t* data, size_t size) {
  Wire.beginTransmission(Pd::kAddress);
  const bool queued = Wire.write(reg) == 1 && Wire.write(data, size) == size;
  return Wire.endTransmission() == 0 && queued;
}

/* ---------------------------------------------------------
 契約の確認と再交渉
--------------------------------------------------------- */
bool PowerDelivery::ObserveMessage() {
  uint8_t message[2 + Pd::kMaxSourcePdos * sizeof(uint32_t)];
  if (!Read(Reg::kRxHeader, message, sizeof(message))) {
    return false;
  }
  const uint8_t count = (message[1] >> 4) & 0x07;
  const uint8_t type = message[0] & 0x1f;
  if (message[1] & 0x80) {
    return true;  // 拡張メッセージ。
  }
  if (waiting_ && count == 0 && type == Pd::kPowerSupplyReady) {
    saw_transition_ = true;
  }
  if (count != 0 && type == Pd::kSourceCapabilities) {
    advertised_mv_ = 0;
    for (uint8_t i = 0; i < count; ++i) {
      const uint32_t pdo = FromLe32(&message[2 + i * sizeof(uint32_t)]);
      const uint16_t mv = PdoVoltage(pdo);
      if (IsFixedPdo(pdo) && mv >= Pd::kMinMv && mv <= Pd::kMaxMv &&
          ObjectCurrent(pdo) >= Pd::kMinMa &&
          (advertised_mv_ == 0 || mv < advertised_mv_)) {
        advertised_mv_ = mv;
      }
    }
  }
  return true;
}

bool PowerDelivery::ReadSinkBounds(PowerStatus& status) {
  if (status.source_pdo == 1) {
    status.voltage_min_mv = status.voltage_max_mv = Pd::kDefaultMv;
    return true;
  }

  uint8_t count;
  uint8_t profiles[Pd::kMaxSinkPdos * sizeof(uint32_t)];
  if (!Read(Reg::kSinkPdoCount, &count, 1) ||
      !Read(Reg::kSinkPdo1, profiles, sizeof(profiles))) {
    return false;
  }
  count &= 0x07;
  const uint32_t first = FromLe32(profiles);
  if (count < 2 || count > Pd::kMaxSinkPdos || !IsFixedPdo(first) ||
      PdoVoltage(first) != Pd::kDefaultMv) {
    return true;
  }
  // STUSB4500 は固定電圧の一致で契約する。RDO の番号は供給側の
  // 番号なので、受電 PDO を直接添字にせず候補電圧の全範囲を使う。
  uint16_t min_mv = Pd::kMaxMv;
  uint16_t max_mv = 0;
  for (uint8_t i = 1; i < count; ++i) {
    const uint32_t pdo = FromLe32(&profiles[i * sizeof(uint32_t)]);
    if (!IsFixedPdo(pdo) || ObjectCurrent(pdo) == 0) {
      return true;
    }
    min_mv = std::min(min_mv, PdoVoltage(pdo));
    max_mv = std::max(max_mv, PdoVoltage(pdo));
  }
  status.voltage_min_mv = min_mv;
  status.voltage_max_mv = max_mv;
  return true;
}

bool PowerDelivery::RequestContract(uint16_t first_mv, uint16_t second_mv) {
  const uint8_t count = first_mv == 0 ? 1 : second_mv == 0 ? 2 : 3;
  const uint16_t voltages[] = {first_mv, second_mv};
  uint8_t data[sizeof(voltages) / sizeof(voltages[0]) * sizeof(uint32_t)];
  uint8_t verified[sizeof(data)];
  for (uint8_t i = 0; i + 1 < count; ++i) {
    const uint32_t pdo = (static_cast<uint32_t>(voltages[i] / Pd::kVoltageUnitMv) << 10) |
                         (Pd::kMinMa / Pd::kCurrentUnitMa);
    for (unsigned byte = 0; byte < sizeof(pdo); ++byte) {
      data[i * sizeof(pdo) + byte] = static_cast<uint8_t>(pdo >> (8 * byte));
    }
  }
  const size_t size = (count - 1) * sizeof(uint32_t);
  uint8_t verified_count;
  uint8_t old_events;
  return (size == 0 || Write(Reg::kSinkPdo2, data, size)) &&
         Write(Reg::kSinkPdoCount, &count, 1) &&
         (size == 0 || (Read(Reg::kSinkPdo2, verified, size) &&
                        std::memcmp(data, verified, size) == 0)) &&
         Read(Reg::kSinkPdoCount, &verified_count, 1) &&
         (verified_count & 0x07) == count &&
         Read(Reg::kProtocolStatus, &old_events, 1) &&
         Write(Reg::kTxHeader, Pd::kSoftResetHeader, sizeof(Pd::kSoftResetHeader)) &&
         Write(Reg::kCommand, &Pd::kSendMessage, 1);
}

bool PowerDelivery::TryNextProfile(uint32_t now, const PowerStatus& status) {
  if (status.source_pdo == 0 ||
      ((waiting_ || next_profile_ != 0) &&
       now - requested_at_ < Pd::kNegotiationMs)) {
    return true;
  }
  // PDO の電圧を書き換える前に 5 V を確認する。書き換え途中で
  // MCU が再起動しても、古い非 5 V の RDO を新しい PDO と組み合わせない。
  uint16_t first_mv = 0;
  uint16_t second_mv = 0;
  if (status.source_pdo == 1) {
    if (next_profile_ == 0 &&
        (advertised_mv_ == 0 || advertised_mv_ == 12000 ||
         advertised_mv_ == 15000 || advertised_mv_ == 20000)) {
      ++next_profile_;
    }
    if (next_profile_ > std::size(Pd::kFallbackProfiles)) {
      return true;
    }
    if (next_profile_ == 0) {
      first_mv = advertised_mv_;
    } else {
      first_mv = Pd::kFallbackProfiles[next_profile_ - 1][0];
      second_mv = Pd::kFallbackProfiles[next_profile_ - 1][1];
    }
    ++next_profile_;
  }
  waiting_ = true;
  saw_transition_ = false;
  requested_at_ = now;
  return RequestContract(first_mv, second_mv);
}

PowerStatus PowerDelivery::Poll(uint32_t now) {
  if (!bus_ready_) {
    if (now - bus_attempt_at_ >= Pd::kBusRetryMs) {
      StartBus(now);
    }
    return {};
  }

  // ALERT は基板で未接続。イベントの read-to-clear レジスタをまとめて読む。
  uint8_t registers[Reg::kProtocolStatus - Reg::kPortStatus + 1];
  if (!Read(Reg::kPortStatus, registers, sizeof(registers))) {
    return BusError(now);
  }
  const bool attached = registers[Reg::kPortStatus1 - Reg::kPortStatus] & Pd::kAttached;
  if (attached != attached_) {
    attached_ = attached;
    attached_at_ = now;
    candidate_rdo_ = 0;
    waiting_ = false;
    next_profile_ = 0;
    advertised_mv_ = 0;
  }
  const uint8_t events = registers[Reg::kProtocolStatus - Reg::kPortStatus];
  const bool attach_changed = registers[0] & Pd::kAttachChanged;
  if (!attached || attach_changed || (events & Pd::kHardResetReceived)) {
    attached_at_ = now;
    candidate_rdo_ = 0;
    saw_transition_ = false;
  }
  if (attach_changed || (events & Pd::kHardResetReceived)) {
    advertised_mv_ = 0;
    next_profile_ = 0;
  }
  PowerStatus status{};
  status.bus_ok = true;
  status.attached = attached;
  if (!attached) {
    return status;
  }
  if ((events & Pd::kMessageReceived) && !ObserveMessage()) {
    return BusError(now);
  }

  uint8_t state;
  if (!Read(Reg::kPolicyState, &state, 1)) {
    return BusError(now);
  }
  if (waiting_ && state == Pd::kSinkTransition) {
    saw_transition_ = true;
  }
  const bool vbus_ready = registers[Reg::kVbusStatus - Reg::kPortStatus] & Pd::kVbusReady;
  if (!vbus_ready || state != Pd::kSinkReady || now - attached_at_ < Pd::kSettleMs) {
    candidate_rdo_ = 0;
    return status;
  }

  uint8_t request[sizeof(uint32_t)];
  if (!Read(Reg::kRdo, request, sizeof(request))) {
    return BusError(now);
  }
  if (saw_transition_) {
    waiting_ = false;
    saw_transition_ = false;
  }
  const uint32_t rdo = FromLe32(request);
  status.source_pdo = (rdo >> 28) & 0x07;
  const uint16_t max_ma = ObjectCurrent(rdo);
  status.current_ma = ObjectCurrent(rdo >> 10);
  status.explicit_contract = !waiting_ && status.source_pdo != 0;
  const bool current_ok = !(rdo & Pd::kInvalidRdoFlags) &&
                          status.current_ma >= Pd::kMinMa &&
                          max_ma >= status.current_ma && max_ma <= Pd::kMaxMa;
  if (status.explicit_contract && !ReadSinkBounds(status)) {
    return BusError(now);
  }
  if (status.explicit_contract && current_ok &&
      status.voltage_min_mv >= Pd::kMinMv && status.voltage_max_mv <= Pd::kMaxMv) {
    if (candidate_rdo_ != rdo || candidate_min_mv_ != status.voltage_min_mv ||
        candidate_max_mv_ != status.voltage_max_mv) {
      candidate_rdo_ = rdo;
      candidate_min_mv_ = status.voltage_min_mv;
      candidate_max_mv_ = status.voltage_max_mv;
      candidate_at_ = now;
    }
    status.ready = now - candidate_at_ >= Pd::kConfirmMs;
    return status;
  }

  candidate_rdo_ = 0;
  if (!TryNextProfile(now, status)) {
    return BusError(now);
  }
  return status;
}
