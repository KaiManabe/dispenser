#ifndef __CONFIG_HPP__
#define __CONFIG_HPP__

#include <cstddef>
#include <cstdint>
#include <driver/ledc.h>

/* ---------------------------------------------------------
 基板・機器設定
--------------------------------------------------------- */
namespace Config {
namespace Gpio {
constexpr int kLed = 3;
constexpr int kPowerLed = 21;  // POW_WARN の HIGH が赤、LOW が緑。
constexpr int kPdSda = 4;
constexpr int kPdScl = 5;
constexpr int kStep = 6;
constexpr int kDirection = 7;
constexpr int kEnable = 10;
constexpr int kSleep = 20;  // DRV8425 の nSLEEP。
constexpr int kMotorFault = 0;  // DRV8425 の nFAULT。
constexpr int kPhoto = 1;
}  // namespace Gpio

namespace Pump {
constexpr double kMotorGearRatio = 6.4;  // ロータ1回転あたりのモータ回転数。
constexpr unsigned kMotorFullSteps = 200;  // 17HS4401 は 1.8°/フルステップ。
constexpr unsigned kMotorMicrosteps = 16;  // M0=Hi-Z、M1=DVDD。
constexpr double kStepsPerRotorRevolution =
    kMotorGearRatio * kMotorFullSteps * kMotorMicrosteps;
constexpr double kDegreesPerRevolution = 360;
constexpr double kMlPerRotorRevolution = 5.344;  // 吐出実測値を設定。0 は未校正。
constexpr uint32_t kTimerHz = 1000000;
constexpr uint32_t kMinStepHz = 10;
constexpr uint32_t kMaxStepHz = 19200;
constexpr uint32_t kWakeUs = 2000;
constexpr int kForwardDirectionLevel = 1;  // 動作確認済みサンプルと同じ回転方向。
}  // namespace Pump

namespace PhotoRef {
constexpr uint8_t kAdcBits = 12;
constexpr uint16_t kThreshold = 3700;  // 反射で ADC がこの値以下になる。
constexpr uint32_t kSampleMs = 20;
}  // namespace PhotoRef

namespace Led {
constexpr auto kPwmMode = LEDC_LOW_SPEED_MODE;
constexpr auto kPwmChannel = LEDC_CHANNEL_0;
constexpr auto kPwmTimer = LEDC_TIMER_0;
constexpr uint32_t kPwmHz = 2000;
constexpr unsigned kPwmBits = 8;
constexpr unsigned kMaxDuty = 1U << kPwmBits;  // 8 ビット設定での 100% デューティ。
constexpr size_t kMaxSteps = 32;
constexpr uint32_t kMaxPhaseMs = 86400000;  // 補間・待機それぞれ最大24時間。
constexpr uint32_t kOtaHalfPeriodMs = 125;  // 4 Hz、緑と消灯を交互に表示。
}  // namespace Led

/* ---------------------------------------------------------
 STUSB4500
--------------------------------------------------------- */
namespace Pd {
constexpr uint8_t kAddress = 0x28;
constexpr uint32_t kI2cHz = 100000;
constexpr uint16_t kI2cTimeoutMs = 10;
constexpr uint32_t kRecoveryClockTimeoutUs = 5000;
constexpr uint32_t kRecoveryHalfPeriodUs = 50;
constexpr unsigned kRecoveryPulses = 9;
constexpr uint32_t kPollMs = 20;
constexpr uint32_t kBusRetryMs = 500;
constexpr uint32_t kSettleMs = 500;
constexpr uint32_t kConfirmMs = 50;
constexpr uint32_t kNegotiationMs = 3000;
constexpr uint16_t kDefaultMv = 5000;
constexpr uint16_t kMinMv = 12000;
constexpr uint16_t kMaxMv = 20000;
constexpr uint16_t kMinMa = 1500;
constexpr uint16_t kMaxMa = 5000;
constexpr uint16_t kFallbackProfiles[][2] = {{15000, 12000}, {20000, 0}};
constexpr uint8_t kMaxSinkPdos = 3;
constexpr uint8_t kMaxSourcePdos = 7;
constexpr uint8_t kVoltageUnitMv = 50;
constexpr uint8_t kCurrentUnitMa = 10;
constexpr uint32_t kPdoFieldMask = 0x3ff;
constexpr uint32_t kInvalidRdoFlags = (1UL << 31) | (1UL << 27) | (1UL << 26);

namespace Register {
constexpr uint8_t kPortStatus = 0x0d;
constexpr uint8_t kPortStatus1 = 0x0e;
constexpr uint8_t kVbusStatus = 0x10;
constexpr uint8_t kProtocolStatus = 0x16;
constexpr uint8_t kCommand = 0x1a;
constexpr uint8_t kPolicyState = 0x29;
constexpr uint8_t kRxHeader = 0x31;
constexpr uint8_t kTxHeader = 0x51;
constexpr uint8_t kSinkPdoCount = 0x70;
constexpr uint8_t kSinkPdo1 = 0x85;
constexpr uint8_t kSinkPdo2 = 0x89;
constexpr uint8_t kRdo = 0x91;
}  // namespace Register

constexpr uint8_t kAttachChanged = 1U << 0;
constexpr uint8_t kAttached = 1U << 0;
constexpr uint8_t kVbusReady = 1U << 3;
constexpr uint8_t kMessageReceived = 1U << 2;
constexpr uint8_t kHardResetReceived = 1U << 0;
constexpr uint8_t kSinkTransition = 0x17;
constexpr uint8_t kSinkReady = 0x18;
constexpr uint8_t kSourceCapabilities = 0x01;
constexpr uint8_t kPowerSupplyReady = 0x06;
constexpr uint8_t kSoftResetHeader[] = {0x0d, 0x00};
constexpr uint8_t kSendMessage = 0x26;
}  // namespace Pd

/* ---------------------------------------------------------
 通信・更新
--------------------------------------------------------- */
namespace Network {
constexpr uint32_t kReconnectMs = 2000;
constexpr uint32_t kConnectTimeoutMs = 1000;
constexpr uint32_t kWriteTimeoutMs = 250;
constexpr uint32_t kHeartbeatTimeoutMs = 4000;
constexpr uint32_t kStatusMs = 500;
constexpr uint32_t kCommandTimeoutMs = 250;
constexpr size_t kFrameSize = 1024;
constexpr size_t kCommandFrameSize = 2048;  // 改行を含む指令の最大サイズ。
constexpr uint32_t kTaskStack = 8192;
}  // namespace Network

namespace Ota {
constexpr char kVersion[] = "0.0.1";
constexpr char kManifestPath[] = "/ota/version.json";
constexpr char kBinaryPathPrefix[] = "/ota/images/";
constexpr uint16_t kHttpTimeoutMs = 3000;
constexpr uint32_t kDownloadTimeoutMs = 180000;
constexpr uint32_t kRebootDelayMs = 750;
constexpr uint32_t kBootVerifyTimeoutMs = 30000;
constexpr size_t kChunkBytes = 4096;
constexpr size_t kSha256Bytes = 32;
constexpr uint32_t kTaskStack = 12288;
}  // namespace Ota

constexpr uint32_t kSerialBaud = 115200;
}  // namespace Config
#endif
