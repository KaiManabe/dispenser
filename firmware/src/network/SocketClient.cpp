#include "network/SocketClient.hpp"

#include <Arduino.h>
#include <NetworkClient.h>
#include <WiFi.h>
#include <cJSON.h>
#include <lwip/sockets.h>

#include <cerrno>
#include <cmath>
#include <cstring>
#include <memory>
#include <string_view>

#include "Config.hpp"
#include "Control.hpp"
#include "Env.hpp"
#include "network/OtaUpdater.hpp"

namespace {
namespace Net = Config::Network;
using Control::Operation;
using Control::Result;

/* ---------------------------------------------------------
 TCP メッセージ
--------------------------------------------------------- */
/** @brief ソケットの設定をホスト名とポート番号に分解する。 */
bool LoadEndpoint(String& host, uint16_t& port) {
  const std::string_view endpoint = ENV::SOCKET_SERVER;
  const size_t separator = endpoint.find(':');
  if (separator == std::string_view::npos || separator == 0 ||
      endpoint.size() - separator - 1 == 0 || endpoint.size() - separator - 1 > 5) {
    return false;
  }
  unsigned number = 0;
  for (const char digit : endpoint.substr(separator + 1)) {
    if (digit < '0' || digit > '9') {
      return false;
    }
    number = number * 10 + digit - '0';
  }
  if (number == 0 || number > UINT16_MAX) {
    return false;
  }
  host = String(endpoint.data(), separator);
  port = number;
  return true;
}

/** @brief 1 行の JSON を送信する。 */
bool SendLine(NetworkClient& client, char* line, size_t size) {
  line[size] = '\n';
  const uint32_t started = millis();
  size_t sent = 0;
  while (sent <= size && millis() - started < Net::kWriteTimeoutMs) {
    const int count = send(client.fd(), line + sent, size + 1 - sent, MSG_DONTWAIT);
    if (count > 0) {
      sent += count;
    } else if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS)) {
      delay(1);
    } else {
      return false;
    }
  }
  return sent == size + 1;
}

/** @brief 指令結果をプロトコル上の理由コードへ変換する。 */
const char* ResultName(Result result) {
  switch (result) {
    case Result::kOk: return "";
    case Result::kDisconnected: return "disconnected";
    case Result::kPowerUnavailable: return "power_unavailable";
    case Result::kHardwareFault: return "hardware_fault";
    case Result::kOtaBusy: return "ota_busy";
    case Result::kUncalibrated: return "flow_uncalibrated";
    case Result::kOutOfRange: return "out_of_range";
    case Result::kTimeout: return "controller_timeout";
  }
  return "invalid_command";
}

/** @brief OTA の進捗状態をプロトコル上の名前へ変換する。 */
const char* OtaStateName(OtaUpdater::State state) {
  switch (state) {
    case OtaUpdater::State::kIdle: return "idle";
    case OtaUpdater::State::kChecking: return "checking";
    case OtaUpdater::State::kDownloading: return "downloading";
    case OtaUpdater::State::kVerifying: return "verifying";
    case OtaUpdater::State::kRebooting: return "rebooting";
    case OtaUpdater::State::kFailed: return "failed";
  }
  return "failed";
}

/** @brief 制御ループの状態と LED シーケンスの進捗を送信する。 */
bool SendStatus(NetworkClient& client) {
  const auto status = Control::ReadStatus();
  const auto& power = status.power;
  const auto& motor = status.motor;
  const auto ota_state = ota_updater.state();
  const std::unique_ptr<cJSON, decltype(&cJSON_Delete)> json(cJSON_CreateObject(), cJSON_Delete);
  auto* root = json.get();
  cJSON_AddStringToObject(root, "type", "status");
  cJSON_AddStringToObject(root, "version", Config::Ota::kVersion);
  cJSON_AddNumberToObject(root, "uptime_ms", status.uptime_ms);
  cJSON_AddNumberToObject(root, "wifi_rssi_dbm", WiFi.RSSI());
  cJSON_AddBoolToObject(root, "output_fault", status.output_fault);
  cJSON_AddBoolToObject(root, "cup_present", status.cup_present);
  cJSON_AddNumberToObject(root, "photo_adc", status.photo_adc);
  cJSON_AddNumberToObject(root, "cup_threshold", Config::PhotoRef::kThreshold);

  auto* pd = cJSON_AddObjectToObject(root, "pd");
  cJSON_AddBoolToObject(pd, "bus_ok", power.bus_ok);
  cJSON_AddBoolToObject(pd, "attached", power.attached);
  cJSON_AddBoolToObject(pd, "explicit_contract", power.explicit_contract);
  cJSON_AddBoolToObject(pd, "ready", power.ready);
  cJSON_AddNumberToObject(pd, "source_pdo", power.source_pdo);
  cJSON_AddNumberToObject(pd, "voltage_min_mv", power.voltage_min_mv);
  cJSON_AddNumberToObject(pd, "voltage_max_mv", power.voltage_max_mv);
  cJSON_AddNumberToObject(pd, "current_ma", power.current_ma);

  auto* drive = cJSON_AddObjectToObject(root, "motor");
  cJSON_AddBoolToObject(drive, "active", motor.active);
  cJSON_AddBoolToObject(drive, "fault", motor.fault);
  cJSON_AddNumberToObject(drive, "motor_rpm", motor.motor_rpm);
  cJSON_AddNumberToObject(drive, "rotor_deg_s", motor.rotor_deg_s);
  if (Config::Pump::kMlPerRotorRevolution > 0) {
    cJSON_AddNumberToObject(drive, "flow_ml_s", motor.flow_ml_s);
  } else {
    cJSON_AddNullToObject(drive, "flow_ml_s");
  }

  auto* led = cJSON_AddObjectToObject(root, "led");
  cJSON_AddNumberToObject(led, "percent", status.led_percent);
  cJSON_AddBoolToObject(led, "running", status.led_running);
  cJSON_AddNumberToObject(led, "step_count", status.led_step_count);
  cJSON_AddNumberToObject(led, "completed_steps", status.led_completed_steps);

  auto* ota = cJSON_AddObjectToObject(root, "ota");
  cJSON_AddStringToObject(ota, "state", OtaStateName(ota_state));
  cJSON_AddNumberToObject(ota, "progress", ota_updater.progress());
  cJSON_AddStringToObject(ota, "error", ota_updater.error());

  char line[Net::kFrameSize];
  return cJSON_PrintPreallocated(root, line, sizeof(line) - 1, false) &&
         SendLine(client, line, std::strlen(line));
}

/** @brief 補間時間または待機時間の上限と整数値を確認する。 */
bool IsPhaseTime(const cJSON* item) {
  return cJSON_IsNumber(item) && item->valuedouble >= 0 &&
         item->valuedouble <= Config::Led::kMaxPhaseMs &&
         std::floor(item->valuedouble) == item->valuedouble;
}

/** @brief LED の各ステップを検証して指令へコピーする。 */
bool ParseLedSequence(const cJSON* steps, LedSequence& sequence) {
  const int size = cJSON_GetArraySize(steps);
  if (!cJSON_IsArray(steps) || size < 1 ||
      static_cast<size_t>(size) > sequence.steps.size()) {
    return false;
  }
  const cJSON* item;
  cJSON_ArrayForEach(item, steps) {
    if (!cJSON_IsArray(item) || cJSON_GetArraySize(item) != 3) {
      return false;
    }
    const auto* percent = cJSON_GetArrayItem(item, 0);
    const auto* lerp_ms = cJSON_GetArrayItem(item, 1);
    const auto* delay_ms = cJSON_GetArrayItem(item, 2);
    if (!cJSON_IsNumber(percent) || !(percent->valuedouble >= 0) ||
        !(percent->valuedouble <= 100) || !IsPhaseTime(lerp_ms) || !IsPhaseTime(delay_ms)) {
      return false;
    }
    sequence.steps[sequence.size++] = {
        static_cast<float>(percent->valuedouble),
        static_cast<uint32_t>(lerp_ms->valuedouble),
        static_cast<uint32_t>(delay_ms->valuedouble),
    };
  }
  return true;
}

/** @brief JSON 指令を制御ループへ渡し、結果を 1 行で返信する。 */
bool HandleLine(NetworkClient& client, const char* line, size_t size) {
  const std::unique_ptr<cJSON, decltype(&cJSON_Delete)> json(
      cJSON_ParseWithLengthOpts(line, size + 1, nullptr, true), cJSON_Delete);
  const auto* root = json.get();
  const auto* id = cJSON_GetObjectItemCaseSensitive(root, "id");
  const auto* op = cJSON_GetObjectItemCaseSensitive(root, "op");
  if (!cJSON_IsObject(root) || !cJSON_IsNumber(id) || id->valuedouble < 0 ||
      id->valuedouble > INT32_MAX || id->valueint != id->valuedouble) {
    return false;
  }
  const char* error = "invalid_command";
  if (cJSON_IsString(op)) {
    const std::string_view name(op->valuestring);
    if (name == "ping" && id->valueint == 0) {
      Control::SetSocketConnected(true);
      return true;
    }
    if (name == "stop" || name == "ota") {
      error = ResultName(Control::Execute({name == "stop" ? Operation::kStop : Operation::kOta}));
    } else if (name == "led") {
      const auto* steps = cJSON_GetObjectItemCaseSensitive(root, "steps");
      Control::Command command{Operation::kLed};
      if (ParseLedSequence(steps, command.sequence)) {
        error = ResultName(Control::Execute(command));
      }
    } else if (name == "move") {
      const auto* units = cJSON_GetObjectItemCaseSensitive(root, "unit");
      const auto* speed = cJSON_GetObjectItemCaseSensitive(root, "speed");
      const auto* amount = cJSON_GetObjectItemCaseSensitive(root, "amount");
      if (cJSON_IsString(units) && cJSON_IsNumber(speed) &&
          (cJSON_IsNull(amount) || cJSON_IsNumber(amount))) {
        const std::string_view unit(units->valuestring);
        if (unit == "deg" || unit == "ml") {
          Control::Command command{
              unit == "deg" ? Operation::kMoveDegrees : Operation::kMoveVolume};
          command.speed = speed->valuedouble;
          command.continuous = cJSON_IsNull(amount);
          command.amount = amount->valuedouble;
          error = ResultName(Control::Execute(command));
        }
      }
    }
  }
  char reply[128];
  const int count = std::snprintf(reply, sizeof(reply),
      "{\"type\":\"reply\",\"id\":%d,\"ok\":%s,\"error\":\"%s\"}",
      id->valueint, *error == '\0' ? "true" : "false", error);
  return count >= 0 && static_cast<size_t>(count) < sizeof(reply) &&
         SendLine(client, reply, count);
}

/** @brief フレームを受信し、ハートビートの途絶と切断を監視する。 */
void RunSession(NetworkClient& client) {
  char line[Net::kCommandFrameSize];
  size_t length = 0;
  uint32_t last_command = millis();
  uint32_t last_status = last_command - Net::kStatusMs;
  client.setNoDelay(true);
  while (client.connected() && WiFi.status() == WL_CONNECTED) {
    const uint32_t now = millis();
    if (now - last_command >= Net::kHeartbeatTimeoutMs) {
      break;
    }
    if (now - last_status >= Net::kStatusMs) {
      last_status = now;
      if (!SendStatus(client)) {
        break;
      }
    }
    for (size_t n = 0; n < sizeof(line); ++n) {
      const int byte = client.read();
      if (byte < 0) {
        break;
      }
      if (byte == '\n') {
        line[length] = '\0';
        if (!HandleLine(client, line, length)) {
          return;
        }
        length = 0;
        last_command = millis();
      } else if (byte == '\0' || length == sizeof(line) - 1) {
        return;
      } else {
        line[length++] = static_cast<char>(byte);
      }
    }
    delay(1);
  }
}
}  // namespace

/* ---------------------------------------------------------
 Wi-Fi 接続と再接続
--------------------------------------------------------- */
bool SocketClient::Begin() {
  return xTaskCreate(Task, "socket", Net::kTaskStack, nullptr,
                     tskIDLE_PRIORITY + 1, nullptr) == pdPASS;
}

void SocketClient::Task(void*) {
  String host;
  uint16_t port;
  if (!LoadEndpoint(host, port)) {
    Serial.println("Invalid SOCKET_SERVER in Env.hpp");
    vTaskDelete(nullptr);
    return;
  }
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  const String ssid(ENV::WIFI_SSID.data(), ENV::WIFI_SSID.size());
  const String password(ENV::WIFI_PASS.data(), ENV::WIFI_PASS.size());
  WiFi.begin(ssid.c_str(), password.c_str());

  NetworkClient client;
  client.setConnectionTimeout(Net::kConnectTimeoutMs);
  for (;;) {
    if (WiFi.status() == WL_CONNECTED &&
        client.connect(host.c_str(), port, Net::kConnectTimeoutMs)) {
      RunSession(client);
    }
    Control::SetSocketConnected(false);
    client.stop();
    delay(Net::kReconnectMs);
  }
}
