#pragma once

#include <WebServer.h>
#include <Preferences.h>
#include <atomic>
#include <cstring>

#if defined(CONFIG_SECURE_SIGNED_ON_UPDATE) && defined(CONFIG_SECURE_BOOT) && \
    defined(CONFIG_NVS_ENCRYPTION) && defined(CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE)
#include <esp_app_format.h>
#include <esp_flash_encrypt.h>
#include <esp_https_ota.h>
#include <esp_ota_ops.h>
#include <esp_secure_boot.h>
#include <time.h>
#define GATE_SIGNED_OTA 1
#endif

namespace SecureOta {

#ifdef GATE_SIGNED_OTA
struct State {
  enum Status { Idle, Downloading, Staged, Failed, Incompatible };
  std::atomic<Status> status{Idle};
  String url;
  String ca;
  const char *project = nullptr;
};

inline State &state() {
  static State instance;
  return instance;
}

inline bool protectedDevice() {
  return esp_secure_boot_enabled() && esp_flash_encryption_enabled();
}

inline void download(void *) {
  auto &update = state();
  esp_http_client_config_t http = {};
  http.url = update.url.c_str();
  http.cert_pem = update.ca.c_str();
  http.timeout_ms = 10000;
  http.disable_auto_redirect = true;

  esp_https_ota_config_t config = {};
  config.http_config = &http;
  esp_https_ota_handle_t handle = nullptr;
  bool staged = false;
  if (esp_https_ota_begin(&config, &handle) == ESP_OK) {
    esp_app_desc_t image = {};
    if (esp_https_ota_get_img_desc(handle, &image) != ESP_OK) {
      esp_https_ota_abort(handle);
      update.status.store(State::Failed);
      vTaskDelete(nullptr);
      return;
    }
    if (strncmp(image.project_name, update.project, sizeof(image.project_name)) != 0) {
      esp_https_ota_abort(handle);
      update.status.store(State::Incompatible);
      vTaskDelete(nullptr);
      return;
    }
    esp_err_t result;
    do {
      result = esp_https_ota_perform(handle);
    } while (result == ESP_ERR_HTTPS_OTA_IN_PROGRESS);
    if (result == ESP_OK && esp_https_ota_is_complete_data_received(handle)) {
      staged = esp_https_ota_finish(handle) == ESP_OK;
    } else {
      esp_https_ota_abort(handle);
    }
  }
  update.status.store(staged ? State::Staged : State::Failed);
  vTaskDelete(nullptr);
}
#endif

inline void handle(WebServer &server, const char *project) {
#ifdef GATE_SIGNED_OTA
  const auto *running = esp_ota_get_running_partition();
  const auto *target = esp_ota_get_next_update_partition(nullptr);
  if (!protectedDevice() || !running || !target || target == running) {
    server.send(503, "text/plain", "This device requires secure provisioning and an inactive OTA slot.");
    return;
  }
  const auto *installed = esp_ota_get_app_description();
  if (!installed || strncmp(installed->project_name, project, sizeof(installed->project_name)) != 0) {
    server.send(503, "text/plain", "This firmware was built without the expected OTA project identity.");
    return;
  }
  auto &update = state();
  if (server.method() == HTTP_GET) {
    const auto status = update.status.load();
    server.send(200, "text/plain", status == State::Downloading ? "Downloading" :
      status == State::Staged ? "Staged" : status == State::Failed ? "Failed" :
      status == State::Incompatible ? "Firmware belongs to a different device role" : "Idle");
    return;
  }
  if (server.arg("action") == "confirm") {
    esp_ota_img_states_t imageState;
    const bool pending = esp_ota_get_state_partition(running, &imageState) == ESP_OK &&
        imageState == ESP_OTA_IMG_PENDING_VERIFY;
    const bool confirmed = pending && esp_ota_mark_app_valid_cancel_rollback() == ESP_OK;
    server.send(confirmed ? 200 : 409, "text/plain", confirmed ? "Firmware confirmed." : "No pending firmware to confirm.");
    return;
  }
  if (server.arg("action") == "restart") {
    if (update.status.load() != State::Staged) {
      server.send(409, "text/plain", "No signed firmware is staged.");
      return;
    }
    server.send(200, "text/plain", "Restarting into the staged firmware.");
    server.client().flush();
    ESP.restart();
    return;
  }
  if (server.arg("action") != "stage" || update.status.load() == State::Downloading ||
      update.status.load() == State::Staged) {
    server.send(409, "text/plain", "Update operation unavailable.");
    return;
  }
  if (time(nullptr) < 1704067200) {
    server.send(503, "text/plain", "Wait for synchronized time before staging a TLS update.");
    return;
  }
  update.url.clear();
  update.ca.clear();
  Preferences configuration;
  if (configuration.begin("gate-sec", true)) {
    update.url = configuration.getString("otaurl");
    const auto length = configuration.getBytesLength("otaca");
    if (length > 0 && length <= 3800) {
      auto *pem = static_cast<char *>(calloc(length + 1, 1));
      if (pem) {
        if (configuration.getBytes("otaca", pem, length) == length) update.ca = pem;
        free(pem);
      }
    }
    configuration.end();
  }
  if (!update.url.startsWith("https://") || update.ca.isEmpty()) {
    server.send(503, "text/plain", "Provision a trusted update URL and CA before staging.");
    return;
  }
  update.project = project;
  update.status.store(State::Downloading);
  if (xTaskCreate(download, "secure-ota", 8192, nullptr, 1, nullptr) != pdPASS) {
    update.status.store(State::Failed);
    server.send(503, "text/plain", "Could not start the update task.");
    return;
  }
  server.send(202, "text/plain", "Checking and downloading signed firmware.");
#else
  (void)project;
  server.send(503, "text/plain", "Signed OTA requires a security-enabled ESP-IDF build.");
#endif
}

} // namespace SecureOta
