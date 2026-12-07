#include "cam_net.h"
#include "gate_crypto.h"
#include <freertos/queue.h>

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <atomic>
#include <cstring>

namespace {

constexpr unsigned long STA_RETRY_INTERVAL_MS = 10000;
constexpr unsigned long HEARTBEAT_INTERVAL_MS = 5000;

uint8_t s_hubMac[6] = {};
uint8_t s_pmk[16] = {};
uint8_t s_lmk[16] = {};
uint8_t s_eventKey[32] = {};
String s_wifiPassword;
String s_serviceKey;
String s_bridgeKey;
QueueHandle_t s_replies = nullptr;

SmartHomeNet::CamSource s_source = SmartHomeNet::CAM_SOURCE_FACE;
SemaphoreHandle_t s_netMutex = nullptr;

bool s_espNowReady = false;
bool s_hubPeerAdded = false;
bool s_fallbackApActive = false;
bool s_wasStaConnected = false;
unsigned long s_lastStaAttemptMs = 0;
unsigned long s_lastHeartbeatMs = 0;

std::atomic<bool> s_lastSendOk{false};
std::atomic<bool> s_lastEventSendOk{false};
std::atomic<uint32_t> s_sentCount{0};
uint32_t s_seq = 0;

void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int length) {
  if (!mac || !data || !s_replies || memcmp(mac, s_hubMac, sizeof(s_hubMac)) != 0 ||
      length != sizeof(SmartHomeNet::CamEventPacket)) return;
  SmartHomeNet::CamEventPacket packet;
  memcpy(&packet, data, sizeof(packet));
  if (packet.magic == SmartHomeNet::PACKET_MAGIC &&
      (packet.stage == SmartHomeNet::CHALLENGE_REPLY || packet.stage == SmartHomeNet::EVENT_RECEIPT) &&
      GateCrypto::verify(packet, s_eventKey)) {
    xQueueOverwrite(s_replies, &packet);
  }
}

bool awaitReply(const SmartHomeNet::CamEventPacket &event, SmartHomeNet::PacketStage stage,
                TickType_t timeout, SmartHomeNet::CamEventPacket &reply) {
  const TickType_t started = xTaskGetTickCount();
  for (TickType_t elapsed = 0; elapsed < timeout; elapsed = xTaskGetTickCount() - started) {
    if (xQueueReceive(s_replies, &reply, timeout - elapsed) != pdTRUE) return false;
    if (reply.stage == stage && reply.seq == event.seq && reply.source == event.source &&
        reply.event == event.event && (stage == SmartHomeNet::CHALLENGE_REPLY ||
        GateCrypto::equal(event.challenge, reply.challenge, sizeof(event.challenge)))) return true;
  }
  return false;
}

void syncHubPeerLocked() {
  if (!s_espNowReady || s_hubPeerAdded || WiFi.status() != WL_CONNECTED ||
      !WiFi.BSSID() || memcmp(WiFi.BSSID(), s_hubMac, sizeof(s_hubMac)) != 0) return;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, s_hubMac, sizeof(s_hubMac));
  memcpy(peer.lmk, s_lmk, sizeof(s_lmk));
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = true;
  s_hubPeerAdded = esp_now_add_peer(&peer) == ESP_OK;
}

} // namespace

void camNetInit(SmartHomeNet::CamSource source) {
  s_source = source;
  Preferences security;
  if (!security.begin("gate-sec", true)) return;
  s_wifiPassword = security.getString("wifi");
  s_serviceKey = security.getString("camservice");
  s_bridgeKey = security.getString("bridge");
  const String ntpHost = security.getString("ntp");
  uint8_t dns[4] = {};
  GateCrypto::readKey(security, "dns", dns, sizeof(dns));
  const bool provisioned = GateCrypto::readKey(security, "hubmac", s_hubMac, sizeof(s_hubMac)) &&
      GateCrypto::readKey(security, "pmk", s_pmk, sizeof(s_pmk)) &&
      GateCrypto::readKey(security, "lmk", s_lmk, sizeof(s_lmk)) &&
      GateCrypto::readKey(security, "event", s_eventKey, sizeof(s_eventKey)) &&
      s_wifiPassword.length() >= 16 && s_wifiPassword.length() <= 63;
  security.end();
  if (!provisioned) {
    Serial.println("Camera network security is not provisioned.");
    return;
  }
  s_replies = xQueueCreate(1, sizeof(SmartHomeNet::CamEventPacket));
  if (!s_netMutex) {
    s_netMutex = xSemaphoreCreateMutex();
  }

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  WiFi.setAutoReconnect(true);

  const uint8_t *ipArr = (source == SmartHomeNet::CAM_SOURCE_FACE)
                             ? SmartHomeNet::FACE_CAM_IP
                             : SmartHomeNet::PLATE_CAM_IP;
  IPAddress localIp(ipArr[0], ipArr[1], ipArr[2], ipArr[3]);
  IPAddress hubIp(SmartHomeNet::HUB_IP[0], SmartHomeNet::HUB_IP[1],
                  SmartHomeNet::HUB_IP[2], SmartHomeNet::HUB_IP[3]);
  IPAddress subnet(SmartHomeNet::SUBNET_MASK[0], SmartHomeNet::SUBNET_MASK[1],
                   SmartHomeNet::SUBNET_MASK[2], SmartHomeNet::SUBNET_MASK[3]);
  WiFi.config(localIp, hubIp, subnet, IPAddress(dns[0], dns[1], dns[2], dns[3]));

  WiFi.begin(SmartHomeNet::AP_SSID, s_wifiPassword.c_str(), 0, s_hubMac);
  esp_fill_random(&s_seq, sizeof(s_seq));
  s_lastStaAttemptMs = millis();
  if (!ntpHost.isEmpty()) configTime(0, 0, ntpHost.c_str());

  if (s_replies && esp_now_init() == ESP_OK &&
      esp_now_set_pmk(s_pmk) == ESP_OK &&
      esp_now_register_recv_cb(onEspNowRecv) == ESP_OK) {
    s_espNowReady = true;
  } else {
    Serial.println("Secure ESP-NOW initialization failed.");
  }
}

void camNetLoop() {
  if (!s_espNowReady) return;
  unsigned long now = millis();
  if (s_netMutex && xSemaphoreTake(s_netMutex, pdMS_TO_TICKS(20)) != pdTRUE) {
    return;
  }

  wl_status_t st = WiFi.status();
  bool triggerImmediateHeartbeat = false;
  if (st == WL_CONNECTED) {
    syncHubPeerLocked();
    if (!s_wasStaConnected) {
      s_wasStaConnected = true;
      triggerImmediateHeartbeat = true;
    }
  } else {
    s_wasStaConnected = false;
    if (now - s_lastStaAttemptMs >= STA_RETRY_INTERVAL_MS) {
      s_lastStaAttemptMs = now;
      WiFi.begin(SmartHomeNet::AP_SSID, s_wifiPassword.c_str(), 0, s_hubMac);
    }
  }

  if (s_netMutex) {
    xSemaphoreGive(s_netMutex);
  }

  if (triggerImmediateHeartbeat || (now - s_lastHeartbeatMs >= HEARTBEAT_INTERVAL_MS)) {
    s_lastHeartbeatMs = now;
    camNetSendEvent(SmartHomeNet::CAM_EVENT_HEARTBEAT, 0, 100,
                    s_source == SmartHomeNet::CAM_SOURCE_FACE ? "FACE-CAM" : "PLATE-CAM");
  }
}

bool camNetSendEvent(SmartHomeNet::CamEventType event,
                     int16_t matchId,
                     uint8_t confidence,
                     const char *label,
                     bool *proofQueued) {
  if (proofQueued) *proofQueued = false;
  if (!s_espNowReady || !s_netMutex) return false;

  if (s_netMutex && xSemaphoreTake(s_netMutex, pdMS_TO_TICKS(50)) != pdTRUE) {
    return false;
  }

  syncHubPeerLocked();

  SmartHomeNet::CamEventPacket pkt = {};
  pkt.magic = SmartHomeNet::PACKET_MAGIC;
  pkt.source = static_cast<uint8_t>(s_source);
  pkt.event = static_cast<uint8_t>(event);
  pkt.matchId = matchId;
  pkt.confidence = min<uint8_t>(confidence, 100);
  pkt.seq = ++s_seq;
  if (label) {
    strncpy(pkt.label, label, sizeof(pkt.label) - 1);
    pkt.label[sizeof(pkt.label) - 1] = '\0';
  }

  xQueueReset(s_replies);
  const bool connected = s_hubPeerAdded && WiFi.status() == WL_CONNECTED &&
      WiFi.BSSID() && memcmp(WiFi.BSSID(), s_hubMac, sizeof(s_hubMac)) == 0;
  bool sent = false;
  pkt.stage = SmartHomeNet::CHALLENGE_REQUEST;
  if (connected && GateCrypto::sign(pkt, s_eventKey) &&
      esp_now_send(s_hubMac, reinterpret_cast<const uint8_t *>(&pkt), sizeof(pkt)) == ESP_OK) {
    SmartHomeNet::CamEventPacket reply;
    if (awaitReply(pkt, SmartHomeNet::CHALLENGE_REPLY, pdMS_TO_TICKS(650), reply)) {
      memcpy(pkt.challenge, reply.challenge, sizeof(pkt.challenge));
      pkt.stage = SmartHomeNet::EVENT_PROOF;
      if (GateCrypto::sign(pkt, s_eventKey)) {
        for (int attempt = 0; attempt < 2 && !sent; ++attempt) {
          if (esp_now_send(s_hubMac, reinterpret_cast<const uint8_t *>(&pkt), sizeof(pkt)) == ESP_OK) {
            if (proofQueued) *proofQueued = true;
            sent = awaitReply(pkt, SmartHomeNet::EVENT_RECEIPT, pdMS_TO_TICKS(450), reply);
          }
        }
      }
    }
  }
  s_lastSendOk.store(sent);
  if (event != SmartHomeNet::CAM_EVENT_HEARTBEAT) {
    s_lastEventSendOk.store(sent);
    if (sent) ++s_sentCount;
  }
  xSemaphoreGive(s_netMutex);
  return sent;
}

bool camNetHubConnected() {
  return WiFi.status() == WL_CONNECTED;
}

bool camNetFallbackApActive() {
  return s_fallbackApActive;
}

bool camNetLastSendOk() {
  return s_sentCount.load() > 0 ? s_lastEventSendOk.load() : s_lastSendOk.load();
}

uint32_t camNetSentCount() {
  return s_sentCount.load();
}

String camNetIpString() {
  String out = "0.0.0.0";
  bool locked = s_netMutex && (xSemaphoreTake(s_netMutex, pdMS_TO_TICKS(10)) == pdTRUE);
  if (WiFi.status() == WL_CONNECTED) {
    out = WiFi.localIP().toString();
  } else if (s_fallbackApActive) {
    out = WiFi.softAPIP().toString();
  }
  if (locked) {
    xSemaphoreGive(s_netMutex);
  }
  return out;
}

String camNetFallbackApSsid() {
  return (s_source == SmartHomeNet::CAM_SOURCE_FACE)
             ? String("SmartHome-FaceCam")
             : String("SmartHome-PlateCam");
}

String camNetFallbackApIp() {
  return (s_source == SmartHomeNet::CAM_SOURCE_FACE)
             ? String("192.168.11.1")
             : String("192.168.12.1");
}

String camNetMacString() {
  return WiFi.macAddress();
}

namespace {
bool matchesServiceKey(const String &provided, const String &key) {
  return key.length() >= 32 && provided.length() == key.length() &&
      GateCrypto::equal(provided.c_str(), key.c_str(), key.length());
}
}

void camNetBindHttp(WebServer &server) {
  static const char *headers[] = {"X-Camera-Key", "X-Bridge-Key"};
  server.collectHeaders(headers, sizeof(headers) / sizeof(headers[0]));
}

bool camNetAuthorize(WebServer &server, bool bridge, bool allowBridge) {
  server.sendHeader("Cache-Control", "no-store");
  if ((!bridge && matchesServiceKey(server.header("X-Camera-Key"), s_serviceKey)) ||
      ((bridge || allowBridge) && matchesServiceKey(server.header("X-Bridge-Key"), s_bridgeKey))) return true;
  server.send(403, "text/plain", "Camera authentication is required.");
  return false;
}

bool camNetStreamAuthorized(const String &cameraKey, const String &bridgeKey) {
  return matchesServiceKey(cameraKey, s_serviceKey) || matchesServiceKey(bridgeKey, s_bridgeKey);
}
