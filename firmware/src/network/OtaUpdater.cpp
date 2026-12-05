#include "network/OtaUpdater.hpp"

#include <Arduino.h>
#include <HTTPClient.h>
#include <NetworkClient.h>
#include <cJSON.h>
#include <esp_ota_ops.h>
#include <psa/crypto.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <memory>

#include "Config.hpp"
#include "Control.hpp"
#include "Env.hpp"

OtaUpdater ota_updater;

namespace {
namespace Ota = Config::Ota;

/* ---------------------------------------------------------
 HTTP とマニフェスト
--------------------------------------------------------- */
/** @brief OTA 配布ファイルの識別情報。 */
struct Manifest {
  size_t size = 0;
  std::array<uint8_t, Ota::kSha256Bytes> sha256{};
  String path;
};

/** @brief 小文字の 16 進キーを数値に変換する。 */
int HexValue(char digit) {
  if (digit >= '0' && digit <= '9') {
    return digit - '0';
  }
  if (digit >= 'a' && digit <= 'f') {
    return digit - 'a' + 10;
  }
  return -1;
}

/** @brief 指定バイト数を受信し、切断・PD 喪失・タイムアウトを検出する。 */
bool ReadBody(NetworkClient& stream, uint8_t* buffer, size_t size,
              uint32_t started) {
  size_t received = 0;
  uint32_t last_data = millis();
  while (received < size) {
    const uint32_t now = millis();
    if (!Control::IsPowerReady() || now - started >= Ota::kDownloadTimeoutMs ||
        now - last_data >= Ota::kHttpTimeoutMs) {
      return false;
    }
    const int available = stream.available();
    if (available <= 0) {
      if (!stream.connected()) {
        return false;
      }
      delay(1);
      continue;
    }
    const int count = stream.read(
        buffer + received, std::min(size - received, static_cast<size_t>(available)));
    if (count <= 0) {
      return false;
    }
    received += count;
    last_data = now;
  }
  return true;
}

/** @brief HTTP GET を行い、固定長の応答を受け付ける。 */
bool Get(HTTPClient& http, NetworkClient& client, const String& url) {
  http.useHTTP10(true);  // チャンク転送のない Content-Length 付き応答を使う。
  http.setConnectTimeout(Ota::kHttpTimeoutMs);
  http.setTimeout(Ota::kHttpTimeoutMs);
  return http.begin(client, url) && http.GET() == HTTP_CODE_OK &&
         http.getSize() > 0 && http.getStreamPtr() != nullptr;
}

/** @brief 配布情報を取得し、サイズ・ハッシュ・同一サーバ内のパスを検証する。 */
bool GetManifest(const String& base, Manifest& manifest) {
  NetworkClient client;
  HTTPClient http;
  char body[Config::Network::kFrameSize];
  if (!Get(http, client, base + Ota::kManifestPath) ||
      static_cast<size_t>(http.getSize()) >= sizeof(body)) {
    return false;
  }
  const size_t length = http.getSize();
  if (!ReadBody(*http.getStreamPtr(), reinterpret_cast<uint8_t*>(body), length,
                millis()) || std::memchr(body, '\0', length) != nullptr) {
    return false;
  }
  body[length] = '\0';
  const std::unique_ptr<cJSON, decltype(&cJSON_Delete)> json(
      cJSON_ParseWithLengthOpts(body, length + 1, nullptr, true), cJSON_Delete);
  const auto* size = cJSON_GetObjectItemCaseSensitive(json.get(), "size");
  const auto* hash = cJSON_GetObjectItemCaseSensitive(json.get(), "sha256");
  const auto* path = cJSON_GetObjectItemCaseSensitive(json.get(), "path");
  if (!cJSON_IsNumber(size) || size->valuedouble < 1 || size->valuedouble > INT32_MAX ||
      std::floor(size->valuedouble) != size->valuedouble || !cJSON_IsString(hash) ||
      std::strlen(hash->valuestring) != manifest.sha256.size() * 2 ||
      !cJSON_IsString(path)) {
    return false;
  }
  for (size_t i = 0; i < manifest.sha256.size(); ++i) {
    const int high = HexValue(hash->valuestring[i * 2]);
    const int low = HexValue(hash->valuestring[i * 2 + 1]);
    if (high < 0 || low < 0) {
      return false;
    }
    manifest.sha256[i] = (high << 4) | low;
  }
  manifest.size = static_cast<size_t>(size->valuedouble);
  manifest.path = String(Ota::kBinaryPathPrefix) + hash->valuestring + ".bin";
  return manifest.path == path->valuestring;
}
}  // namespace

/* ---------------------------------------------------------
 OTA の状態と非稼働スロットへの書き込み
--------------------------------------------------------- */
bool OtaUpdater::Start() {
  error_.store("");
  progress_.store(0);
  state_.store(State::kChecking);
  if (xTaskCreate(Task, "ota", Ota::kTaskStack, this,
                  tskIDLE_PRIORITY + 1, nullptr) != pdPASS) {
    Fail("task_start_failed");
    return false;
  }
  return true;
}

bool OtaUpdater::active() const {
  const auto current = state();
  return current == State::kChecking || current == State::kDownloading ||
         current == State::kVerifying || current == State::kRebooting;
}

void OtaUpdater::Task(void* user) {
  static_cast<OtaUpdater*>(user)->Run();
  vTaskDelete(nullptr);
}

void OtaUpdater::Fail(const char* reason) {
  error_.store(reason);
  state_.store(State::kFailed);
}

void OtaUpdater::Run() {
  String base(ENV::OTA_SERVER.data(), ENV::OTA_SERVER.size());
  if (!base.startsWith("http://")) {
    base = "http://" + base;
  }
  while (base.endsWith("/")) {
    base.remove(base.length() - 1);
  }
  Manifest manifest;
  if (!GetManifest(base, manifest)) {
    Fail(Control::IsPowerReady() ? "invalid_manifest" : "power_lost");
    return;
  }

  // 手動の OTA 指令では、配布版のバージョンにかかわらず書き込む。
  const auto* partition = esp_ota_get_next_update_partition(nullptr);
  if (partition == nullptr || manifest.size > partition->size) {
    Fail("invalid_partition_or_size");
    return;
  }
  NetworkClient client;
  HTTPClient http;
  if (!Get(http, client, base + manifest.path) ||
      static_cast<size_t>(http.getSize()) != manifest.size) {
    Fail("invalid_image_response");
    return;
  }
  psa_hash_operation_t hash = PSA_HASH_OPERATION_INIT;
  if (psa_crypto_init() != PSA_SUCCESS ||
      psa_hash_setup(&hash, PSA_ALG_SHA_256) != PSA_SUCCESS) {
    Fail("hash_init_failed");
    return;
  }
  esp_ota_handle_t handle;
  if (!Control::IsPowerReady() ||
      esp_ota_begin(partition, OTA_WITH_SEQUENTIAL_WRITES, &handle) != ESP_OK) {
    psa_hash_abort(&hash);
    Fail(Control::IsPowerReady() ? "flash_begin_failed" : "power_lost");
    return;
  }

  // ------------------------ ダウンロード ------------------------
  state_.store(State::kDownloading);
  const char* failure = nullptr;
  uint8_t chunk[Ota::kChunkBytes];
  auto& stream = *http.getStreamPtr();
  const uint32_t started = millis();
  for (size_t offset = 0; offset < manifest.size;) {
    const size_t count = std::min(sizeof(chunk), manifest.size - offset);
    if (!ReadBody(stream, chunk, count, started) || !Control::IsPowerReady()) {
      failure = Control::IsPowerReady() ? "download_interrupted" : "power_lost";
      break;
    }
    if (psa_hash_update(&hash, chunk, count) != PSA_SUCCESS ||
        esp_ota_write(handle, chunk, count) != ESP_OK) {
      failure = "image_write_failed";
      break;
    }
    offset += count;
    progress_.store(std::min(99U, static_cast<unsigned>(offset * 100 / manifest.size)));
  }
  http.end();

  // ------------------------ 検証と切り替え ------------------------
  state_.store(State::kVerifying);
  if (failure == nullptr &&
      psa_hash_verify(&hash, manifest.sha256.data(), manifest.sha256.size()) != PSA_SUCCESS) {
    failure = "image_hash_mismatch";
  }
  psa_hash_abort(&hash);
  if (failure != nullptr || !Control::IsPowerReady()) {
    esp_ota_abort(handle);
    Fail(failure != nullptr ? failure : "power_lost");
    return;
  }
  if (esp_ota_end(handle) != ESP_OK) {
    Fail("invalid_image");
    return;
  }
  if (!Control::IsPowerReady()) {
    Fail("power_lost");
    return;
  }
  if (esp_ota_set_boot_partition(partition) != ESP_OK) {
    Fail("boot_partition_failed");
    return;
  }
  progress_.store(100);
  state_.store(State::kRebooting);
  delay(Ota::kRebootDelayMs);
  ESP.restart();
}
