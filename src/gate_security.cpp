#include "gate_security.h"

#include "gate_crypto.h"
#include "camera_challenge.h"
#include "guest_pass_policy.h"
#include <esp_now.h>
#include <esp_timer.h>
#include <freertos/queue.h>
#include <qrcode.h>
#include <time.h>

namespace GateSecurity {
namespace {

using namespace SmartHomeNet;

constexpr char GatewayHeader[] = "X-Gate-Gateway";
constexpr char MutationHeader[] = "X-Gate-Action";
constexpr size_t PassCount = 24;
constexpr uint32_t StorageVersion = 0x47535431;
constexpr size_t AuditCount = 24;

struct CameraPeer {
  uint8_t mac[6];
  uint8_t lmk[16];
  uint8_t key[32];
  bool ready;
  bool pending;
  CamEventPacket request;
  uint8_t challenge[16];
  uint32_t issuedAt;
  uint32_t confirmedAt;
  bool hasConfirmed;
  uint8_t lastProofTag[32];
};

struct Pass {
  uint8_t id[16];
  GuestPass::Policy policy;
};

struct PassStore {
  uint32_t version;
  uint64_t timeFloor;
  Pass passes[PassCount];
};

struct __attribute__((packed)) AuditEntry {
  uint64_t sequence;
  uint64_t epoch;
  char actor[20];
  char action[24];
  char detail[112];
  uint8_t previous[32];
  uint8_t tag[32];
};

struct AuditStore {
  uint32_t version;
  uint64_t sequence;
  AuditEntry entries[AuditCount];
};

Preferences security;
String apPassword, gatewayKey, ntpHost;
uint8_t adminHash[32], viewerHash[32], guestKey[32], auditKey[32], pmk[16];
CameraPeer cameras[2];
uint8_t gatewayMac[6];
bool gatewayMacReady;
struct StationEvent {
  uint8_t mac[6];
  bool connected;
};
QueueHandle_t stationEvents;
uint8_t disconnects;
uint32_t disconnectWindow;
uint32_t lastStationAlert;
const char *networkAlert;
bool adminReady, viewerReady, guestsReady, auditReady, radioReady;
PassStore guestStore;
AuditStore auditStore;
portMUX_TYPE clockMux = portMUX_INITIALIZER_UNLOCKED;
uint64_t clockEpoch;
uint64_t clockTick;
uint64_t lastClock;
uint64_t lastClockTick;
uint32_t blockedLoginUntil, blockedQrUntil, lastUnknown, lastPeerAlert, lastQrLog;
uint8_t loginFailures, qrFailures, unknownCount;
uint8_t lockdownThreshold = 5;
bool lockdown;
int tamperPin = -1;
bool tamperOpen;
bool tamperRaw;
uint32_t tamperChanged;
const char *actor = "operator";
WebServer *web;

bool deadlinePending(uint32_t now, uint32_t deadline) {
  return deadline != 0 && static_cast<int32_t>(deadline - now) > 0;
}

bool secretMatches(const String &value, const String &secret) {
  return secret.length() > 0 && value.length() == secret.length() &&
      GateCrypto::equal(value.c_str(), secret.c_str(), secret.length());
}

uint64_t trustedTime() {
  const uint64_t tick = esp_timer_get_time() / 1000000ULL;
  portENTER_CRITICAL(&clockMux);
  const uint64_t epoch = clockEpoch;
  const uint64_t synchronizedAt = clockTick;
  portEXIT_CRITICAL(&clockMux);
  if (!epoch || tick < synchronizedAt || tick - synchronizedAt > 86400) return 0;
  const uint64_t now = epoch + (tick - synchronizedAt);
  const uint64_t projected = lastClock ? lastClock + (tick - lastClockTick) : 0;
  if (now < guestStore.timeFloor || now + 2 < projected) return 0;
  if (now < projected) return projected;
  lastClock = now;
  lastClockTick = tick;
  return now;
}

bool passExists(const Pass &pass) {
  return pass.policy.expiry != 0;
}

bool savePass(Pass &pass, const Pass &updated, uint64_t now) {
  const Pass previous = pass;
  const uint64_t previousFloor = guestStore.timeFloor;
  pass = updated;
  if (now > previousFloor) guestStore.timeFloor = now;
  if (security.putBytes("passes", &guestStore, sizeof(guestStore)) == sizeof(guestStore)) return true;
  pass = previous;
  guestStore.timeFloor = previousFloor;
  return false;
}

Pass *findPass(const uint8_t id[16]) {
  for (auto &pass : guestStore.passes) {
    if (passExists(pass) && GateCrypto::equal(pass.id, id, 16)) return &pass;
  }
  return nullptr;
}

bool makeToken(const uint8_t id[16], char token[GUEST_TOKEN_LENGTH + 1]) {
  uint8_t signedId[32];
  struct {
    char domain[16];
    uint8_t id[16];
  } message = {"face-door-SG1", {}};
  memcpy(message.id, id, sizeof(message.id));
  if (!GateCrypto::hmac(guestKey, sizeof(guestKey), &message, sizeof(message), signedId)) return false;
  memcpy(token, GUEST_PREFIX, sizeof(GUEST_PREFIX) - 1);
  GateCrypto::hex(id, 16, token + sizeof(GUEST_PREFIX) - 1);
  GateCrypto::hex(signedId, 16, token + sizeof(GUEST_PREFIX) - 1 + 32);
  return true;
}

bool tokenId(const char *token, uint8_t id[16]) {
  if (strlen(token) != GUEST_TOKEN_LENGTH ||
      strncmp(token, GUEST_PREFIX, sizeof(GUEST_PREFIX) - 1) != 0) return false;
  char idText[33] = {};
  memcpy(idText, token + sizeof(GUEST_PREFIX) - 1, 32);
  char expected[GUEST_TOKEN_LENGTH + 1];
  return GateCrypto::unhex(idText, id, 16) && makeToken(id, expected) &&
      GateCrypto::equal(token, expected, GUEST_TOKEN_LENGTH);
}

bool unsignedValue(const String &value, uint32_t &out) {
  if (value.isEmpty() || value.length() > 5) return false;
  out = 0;
  for (unsigned i = 0; i < value.length(); ++i) {
    if (value[i] < '0' || value[i] > '9') return false;
    out = out * 10 + value[i] - '0';
  }
  return true;
}

void sendMessage(int code, const char *message) {
  web->send(code, "text/plain", message);
}

void listPasses() {
  if (!dashboardAuthorized(*web, true)) return;
  const uint64_t now = trustedTime();
  String json = "{\"clockReady\":";
  json += now ? "true" : "false";
  json += ",\"passes\":[";
  bool first = true;
  for (const auto &pass : guestStore.passes) {
    if (!passExists(pass)) continue;
    char id[33], record[256];
    GateCrypto::hex(pass.id, sizeof(pass.id), id);
    snprintf(record, sizeof(record),
      "%s{\"id\":\"%s\",\"expiry\":%llu,\"repeat\":%s,\"revoked\":%s,\"used\":%lu,\"active\":%s}",
      first ? "" : ",", id, static_cast<unsigned long long>(pass.policy.expiry),
      pass.policy.repeat ? "true" : "false", pass.policy.revoked ? "true" : "false",
      static_cast<unsigned long>(pass.policy.totalUses), GuestPass::accepts(pass.policy, now) ? "true" : "false");
    json += record;
    first = false;
  }
  json += "]}";
  web->send(200, "application/json", json);
}

void updatePass() {
  if (!dashboardAuthorized(*web, true)) return;
  const uint64_t now = trustedTime();
  if (!guestsReady || (!now && web->arg("operation") != "revoke") || !auditReady) return sendMessage(503, "Guest passes require synchronized time and working storage.");
  const String action = web->arg("operation");
  if (action != "issue" && action != "edit" && action != "reactivate" && action != "revoke")
    return sendMessage(400, "Invalid pass operation.");

  Pass *pass = nullptr;
  uint8_t id[16];
  if (action == "issue") {
    for (auto &candidate : guestStore.passes) {
      if (!passExists(candidate)) {
        pass = &candidate;
        break;
      }
    }
    if (!pass) {
      for (auto &candidate : guestStore.passes) {
        if (candidate.policy.revoked) {
          pass = &candidate;
          break;
        }
      }
    }
    if (!pass) return sendMessage(409, "Pass storage is full. Revoke a pass to make room.");
  } else {
    if (!GateCrypto::unhex(web->arg("id").c_str(), id, sizeof(id)) || !(pass = findPass(id)))
      return sendMessage(404, "Guest pass not found.");
    if (pass->policy.revoked) return sendMessage(409, "A revoked pass cannot be changed.");
  }

  Pass updated = *pass;
  if (action == "revoke") {
    updated.policy.revoked = true;
  } else {
    uint32_t seconds;
    const String mode = web->arg("mode");
    if (!unsignedValue(web->arg("seconds"), seconds) || seconds == 0 ||
        seconds > GuestPass::MaxValiditySeconds || (mode != "single" && mode != "repeat"))
      return sendMessage(400, "Choose an entry mode and a duration between 1 second and 24 hours.");
    if (action == "issue") {
      esp_fill_random(updated.id, sizeof(updated.id));
      if (findPass(updated.id)) return sendMessage(503, "Please retry issuance.");
    }
    if (!GuestPass::setPolicy(updated.policy, now, now + seconds, mode == "repeat",
                              action == "issue" || action == "reactivate"))
      return sendMessage(409, "The pass status does not allow this operation.");
  }

  char updatedId[33], details[112];
  GateCrypto::hex(updated.id, sizeof(updated.id), updatedId);
  snprintf(details, sizeof(details), "%s %llu/%u/%u -> %llu/%u/%u", updatedId,
      static_cast<unsigned long long>(pass->policy.expiry), pass->policy.repeat, pass->policy.revoked,
      static_cast<unsigned long long>(updated.policy.expiry), updated.policy.repeat, updated.policy.revoked);
  if (!savePass(*pass, updated, now)) return sendMessage(503, "Could not save the pass.");
  audit(actor, action.c_str(), details);
  if (!auditReady) return sendMessage(503, "Pass state saved, but audit storage failed. Guest entry is disabled.");
  web->send(200, "text/plain", updatedId);
}

void showQr() {
  if (!dashboardAuthorized(*web, true)) return;
  uint8_t id[16];
  char token[GUEST_TOKEN_LENGTH + 1];
  if (!guestsReady || !GateCrypto::unhex(web->arg("id").c_str(), id, sizeof(id)))
    return sendMessage(404, "Guest pass not found.");
  const Pass *pass = findPass(id);
  if (!pass || !GuestPass::accepts(pass->policy, trustedTime()) || !makeToken(id, token))
    return sendMessage(409, "Guest pass is unavailable.");

  constexpr uint8_t version = 5;
  uint8_t data[192];
  if (qrcode_getBufferSize(version) > sizeof(data)) return sendMessage(503, "QR rendering failed.");
  QRCode code;
  if (qrcode_initText(&code, data, version, ECC_MEDIUM, token) != 0)
    return sendMessage(503, "QR rendering failed.");
  String svg;
  svg.reserve(9000);
  svg = "<svg xmlns='http://www.w3.org/2000/svg' viewBox='-4 -4 45 45' shape-rendering='crispEdges'><rect x='-4' y='-4' width='45' height='45' fill='white'/><path d='";
  for (int y = 0; y < code.size; ++y) {
    for (int x = 0; x < code.size;) {
      const int start = x;
      while (x < code.size && qrcode_getModule(&code, x, y)) ++x;
      if (x == start) {
        ++x;
      } else {
        const int run = x - start;
        char path[40];
        snprintf(path, sizeof(path), "M%d %dh%dv1h-%dz", start, y, run, run);
        svg += path;
      }
    }
  }
  svg += "'/></svg>";
  web->send(200, "image/svg+xml", svg);
}

void exportAudit() {
  if (!dashboardAuthorized(*web, true)) return;
  web->setContentLength(CONTENT_LENGTH_UNKNOWN);
  web->send(200, "text/plain", "");
  // Each exported record carries its chained MAC. The offline verifier keeps its previous head.
  const uint64_t count = min<uint64_t>(auditStore.sequence, AuditCount);
  for (uint64_t i = auditStore.sequence - count; i < auditStore.sequence; ++i) {
    const auto &entry = auditStore.entries[i % AuditCount];
    char line[2 * sizeof(entry) + 2];
    GateCrypto::hex(reinterpret_cast<const uint8_t *>(&entry), sizeof(entry), line);
    line[sizeof(line) - 2] = '\n';
    line[sizeof(line) - 1] = '\0';
    web->sendContent(line);
  }
  web->sendContent("");
}

bool auditChainValid() {
  const uint64_t count = min<uint64_t>(auditStore.sequence, AuditCount);
  const uint64_t first = auditStore.sequence - count;
  uint8_t previous[32] = {};
  for (uint64_t cursor = first; cursor < auditStore.sequence; ++cursor) {
    const auto &entry = auditStore.entries[cursor % AuditCount];
    uint8_t expected[32];
    if (entry.sequence != cursor + 1 ||
        ((cursor != first || first == 0) && !GateCrypto::equal(entry.previous, previous, sizeof(previous))) ||
        !GateCrypto::hmac(auditKey, sizeof(auditKey), &entry, offsetof(AuditEntry, tag), expected) ||
        !GateCrypto::equal(entry.tag, expected, sizeof(expected))) return false;
    memcpy(previous, entry.tag, sizeof(previous));
  }
  return true;
}

bool loadCam(CameraPeer &peer, const char *macName, const char *lmkName, const char *keyName) {
  return GateCrypto::readKey(security, macName, peer.mac, sizeof(peer.mac)) &&
         GateCrypto::readKey(security, lmkName, peer.lmk, sizeof(peer.lmk)) &&
         GateCrypto::readKey(security, keyName, peer.key, sizeof(peer.key));
}

} // namespace

void begin() {
  if (!security.begin("gate-sec", false)) return;
  stationEvents = xQueueCreate(12, sizeof(StationEvent));
  gatewayMacReady = GateCrypto::readKey(security, "gwmac", gatewayMac, sizeof(gatewayMac));
  apPassword = security.getString("wifi");
  ntpHost = security.getString("ntp");
  gatewayKey = security.getString("gateway");
  adminReady = GateCrypto::readKey(security, "adminsha", adminHash, sizeof(adminHash));
  viewerReady = GateCrypto::readKey(security, "viewsha", viewerHash, sizeof(viewerHash));
  guestsReady = GateCrypto::readKey(security, "guest", guestKey, sizeof(guestKey));
  auditReady = GateCrypto::readKey(security, "audit", auditKey, sizeof(auditKey));
  guestStore.version = StorageVersion;
  auditStore.version = StorageVersion;
  if (security.isKey("passes")) {
    guestsReady = GateCrypto::readKey(security, "passes", &guestStore, sizeof(guestStore)) &&
        guestStore.version == StorageVersion && guestsReady;
  }
  if (security.isKey("auditlog")) {
    auditReady = GateCrypto::readKey(security, "auditlog", &auditStore, sizeof(auditStore)) &&
        auditStore.version == StorageVersion && auditReady && auditChainValid();
    if (!auditReady) auditStore = {};
  }
  if (!guestsReady) guestStore = {};
  lockdownThreshold = constrain(security.getUChar("lockcount", 5), 2, 20);
  lockdown = security.getBool("lockdown", false);
  tamperPin = security.getChar("tamperpin", -1);
  if (tamperPin == 36 || tamperPin == 39) {
    pinMode(tamperPin, INPUT);
    tamperRaw = tamperOpen = digitalRead(tamperPin) == HIGH;
    if (tamperOpen) {
      lockdown = true;
      security.putBool("lockdown", true);
      audit("hub", "tamper", "open at boot");
    }
  } else {
    tamperPin = -1;
  }
}

String wifiPassword() { return apPassword; }
const char *ntpServer() { return ntpHost.c_str(); }
void clockSynchronized(uint64_t epoch) {
  if (epoch < 1704067200 || epoch > 2147483647) return;
  const uint64_t tick = esp_timer_get_time() / 1000000ULL;
  portENTER_CRITICAL(&clockMux);
  clockEpoch = epoch;
  clockTick = tick;
  portEXIT_CRITICAL(&clockMux);
}

bool initCameraRadio() {
  if (!GateCrypto::readKey(security, "pmk", pmk, sizeof(pmk)) || esp_now_set_pmk(pmk) != ESP_OK)
    return false;
  cameras[0].ready = loadCam(cameras[0], "facemac", "facelmk", "facekey");
  cameras[1].ready = loadCam(cameras[1], "platemac", "platelmk", "platekey");
  for (auto &camera : cameras) {
    if (!camera.ready) continue;
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, camera.mac, sizeof(camera.mac));
    memcpy(peer.lmk, camera.lmk, sizeof(camera.lmk));
    peer.ifidx = WIFI_IF_AP;
    peer.encrypt = true;
    camera.ready = esp_now_add_peer(&peer) == ESP_OK;
    radioReady |= camera.ready;
  }
  return radioReady;
}

void sendCameraReceipt(const CamEventPacket &packet, const CameraPeer &peer) {
  CamEventPacket receipt = packet;
  memset(receipt.label, 0, sizeof(receipt.label));
  receipt.stage = EVENT_RECEIPT;
  if (GateCrypto::sign(receipt, peer.key))
    esp_now_send(peer.mac, reinterpret_cast<const uint8_t *>(&receipt), sizeof(receipt));
}

void acknowledgeCamera(const CamEventPacket &packet) {
  auto &peer = cameras[packet.source == CAM_SOURCE_FACE ? 0 : 1];
  peer.confirmedAt = millis();
  peer.hasConfirmed = true;
  memcpy(peer.lastProofTag, packet.tag, sizeof(peer.lastProofTag));
  sendCameraReceipt(packet, peer);
}

bool authenticateCamera(const CamEventPacket &packet, const uint8_t mac[6]) {
  const uint32_t now = millis();
  const bool validSource = packet.source == CAM_SOURCE_FACE || packet.source == CAM_SOURCE_PLATE;
  const auto index = packet.source == CAM_SOURCE_FACE ? 0 : 1;
  auto &peer = cameras[index];
  if (!validSource || !peer.ready || !GateCrypto::equal(mac, peer.mac, sizeof(peer.mac)) ||
      !GateCrypto::verify(packet, peer.key)) {
    if (now - lastPeerAlert >= 30000) {
      lastPeerAlert = now;
      audit("hub", "camera-rejected", "unpaired or unauthenticated");
      networkAlert = "Unpaired or unauthenticated camera rejected.";
    }
    return false;
  }
  if (packet.event < CAM_EVENT_RECOGNIZED || packet.event > CAM_EVENT_GUEST_QR ||
      !memchr(packet.label, 0, sizeof(packet.label))) return false;
  if (packet.stage == CHALLENGE_REQUEST) {
    if (peer.pending && now - peer.issuedAt < 175) return false;
    peer.request = packet;
    peer.issuedAt = now;
    esp_fill_random(peer.challenge, sizeof(peer.challenge));
    CamEventPacket reply = packet;
    // The response identifies the request without reflecting its credential or label.
    memset(reply.label, 0, sizeof(reply.label));
    reply.stage = CHALLENGE_REPLY;
    memcpy(reply.challenge, peer.challenge, sizeof(reply.challenge));
    peer.pending = GateCrypto::sign(reply, peer.key) &&
        esp_now_send(peer.mac, reinterpret_cast<const uint8_t *>(&reply), sizeof(reply)) == ESP_OK;
    return false;
  }
  if (packet.stage != EVENT_PROOF) return false;
  if (peer.hasConfirmed && now - peer.confirmedAt <= 2000 &&
      GateCrypto::equal(packet.tag, peer.lastProofTag, sizeof(peer.lastProofTag))) {
    // A lost receipt may be requested again without processing the event twice.
    sendCameraReceipt(packet, peer);
    return false;
  }
  return CameraChallenge::consume(peer.pending, peer.issuedAt, now,
      GateCrypto::equal(&packet, &peer.request, offsetof(CamEventPacket, stage)),
      GateCrypto::equal(packet.challenge, peer.challenge, sizeof(peer.challenge)));
}

void bindDashboard(WebServer &server) {
  web = &server;
  static const char *headers[] = {GatewayHeader, MutationHeader};
  server.collectHeaders(headers, sizeof(headers) / sizeof(headers[0]));
  server.on("/api/guest/passes", HTTP_GET, listPasses);
  server.on("/api/guest/passes", HTTP_POST, updatePass);
  server.on("/api/guest/qr", HTTP_GET, showQr);
  server.on("/api/security/audit", HTTP_GET, exportAudit);
  server.on("/api/security/view", HTTP_GET, [] {
    if (dashboardAuthorized(*web, false)) web->send(204);
  });
  server.on("/api/security/camera", HTTP_GET, [] {
    if (dashboardAuthorized(*web, true)) web->send(204);
  });
  server.on("/api/security/unlock", HTTP_POST, [] {
    if (!dashboardAuthorized(*web, true)) return;
    if (tamperOpen || !security.putBool("lockdown", false)) return sendMessage(409, "Restore the enclosure and retry.");
    lockdown = false;
    unknownCount = 0;
    audit(actor, "lockdown-clear", "operator reset");
    sendMessage(200, "Automated entry restored.");
  });
}

bool dashboardAuthorized(WebServer &server, bool operatorOnly) {
  server.sendHeader("Cache-Control", "no-store");
  if (!adminReady || gatewayKey.length() < 32 || !secretMatches(server.header(GatewayHeader), gatewayKey)) {
    server.send(403, "text/plain", "Access the dashboard through the configured HTTPS gateway.");
    return false;
  }
  const uint32_t now = millis();
  if (deadlinePending(now, blockedLoginUntil)) {
    server.sendHeader("Retry-After", "30");
    server.send(429, "text/plain", "Wait before trying again.");
    return false;
  }
  const String authorization = server.header("Authorization");
  uint8_t digest[32];
  const auto *sha256 = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  const bool hashOk = authorization.startsWith("Basic ") && authorization.length() <= 256 && sha256 &&
      mbedtls_md(sha256, reinterpret_cast<const uint8_t *>(authorization.c_str()), authorization.length(), digest) == 0;
  const bool admin = hashOk && GateCrypto::equal(digest, adminHash, sizeof(adminHash));
  const bool viewer = hashOk && viewerReady && GateCrypto::equal(digest, viewerHash, sizeof(viewerHash));
  if (!admin && !viewer) {
    if (authorization.length() && ++loginFailures >= 5) {
      loginFailures = 0;
      blockedLoginUntil = now + 30000;
      audit("dashboard", "login-throttled", "repeated invalid credentials");
    }
    server.sendHeader("WWW-Authenticate", "Basic realm=\"Smart Home\", charset=\"UTF-8\"");
    server.send(401, "text/plain", "Sign in to Smart Home.");
    return false;
  }
  if ((operatorOnly && !admin) || (server.method() != HTTP_GET && server.header(MutationHeader) != "dashboard")) {
    server.send(403, "text/plain", "This dashboard action is unavailable.");
    return false;
  }
  actor = admin ? "operator" : "viewer";
  return true;
}

void audit(const char *name, const char *action, const char *details) {
  if (!auditReady) return;
  const auto index = auditStore.sequence % AuditCount;
  const AuditEntry previous = auditStore.entries[index];
  AuditEntry entry = {};
  entry.sequence = auditStore.sequence + 1;
  entry.epoch = trustedTime();
  snprintf(entry.actor, sizeof(entry.actor), "%s", name);
  snprintf(entry.action, sizeof(entry.action), "%s", action);
  snprintf(entry.detail, sizeof(entry.detail), "%s", details);
  if (auditStore.sequence) {
    memcpy(entry.previous, auditStore.entries[(auditStore.sequence - 1) % AuditCount].tag, sizeof(entry.previous));
  }
  if (!GateCrypto::hmac(auditKey, sizeof(auditKey), &entry, offsetof(AuditEntry, tag), entry.tag)) {
    auditReady = false;
    return;
  }
  auditStore.entries[index] = entry;
  ++auditStore.sequence;
  if (security.putBytes("auditlog", &auditStore, sizeof(auditStore)) != sizeof(auditStore)) {
    --auditStore.sequence;
    auditStore.entries[index] = previous;
    auditReady = false;
    Serial.println("Audit storage unavailable.");
  }
}

bool redeem(const char *token, uint32_t nowMs) {
  if (!guestsReady || !auditReady || lockdown || deadlinePending(nowMs, blockedQrUntil)) return false;
  uint8_t id[16];
  const auto now = trustedTime();
  if (!now) return false;
  Pass *pass = tokenId(token, id) ? findPass(id) : nullptr;
  if (!pass || !GuestPass::accepts(pass->policy, now)) {
    if (qrFailures < 5) ++qrFailures;
    blockedQrUntil = nowMs + (250U << qrFailures);
    if (!lastQrLog || nowMs - lastQrLog >= 15000) {
      lastQrLog = nowMs;
      audit("face-camera", "guest-denied", "invalid or inactive pass");
    }
    return false;
  }

  Pass updated = *pass;
  ++updated.policy.totalUses;
  if (updated.policy.usesInGrant < UINT32_MAX) ++updated.policy.usesInGrant;
  if (!savePass(*pass, updated, now)) return false;

  char visibleId[33];
  GateCrypto::hex(id, sizeof(id), visibleId);
  audit("face-camera", "guest-allowed", visibleId);
  qrFailures = 0;
  blockedQrUntil = 0;
  unknownCount = 0;
  return auditReady;
}

bool lockedDown() { return lockdown; }
void knownFace() { unknownCount = 0; }

void unknownFace(uint32_t now) {
  if (lockdown || (lastUnknown && now - lastUnknown < 4000)) return;
  if (lastUnknown && now - lastUnknown > 60000) unknownCount = 0;
  lastUnknown = now;
  if (++unknownCount >= lockdownThreshold) {
    lockdown = true;
    if (!security.putBool("lockdown", true)) Serial.println("Could not persist lockdown.");
    audit("face-camera", "lockdown", "unknown face threshold");
  }
}

const char *takeNetworkAlert() {
  const char *alert = networkAlert;
  networkAlert = nullptr;
  return alert;
}

void recordStationEvent(const uint8_t mac[6], bool connected) {
  if (!stationEvents || !mac) return;
  StationEvent event = {};
  memcpy(event.mac, mac, sizeof(event.mac));
  event.connected = connected;
  xQueueSend(stationEvents, &event, 0);
}

bool poll(uint32_t now) {
  StationEvent event;
  while (stationEvents && xQueueReceive(stationEvents, &event, 0) == pdTRUE) {
    if (event.connected) {
      bool known = gatewayMacReady && GateCrypto::equal(event.mac, gatewayMac, sizeof(event.mac));
      for (const auto &camera : cameras) {
        if (camera.ready && GateCrypto::equal(event.mac, camera.mac, sizeof(event.mac))) known = true;
      }
      if (!known && (!lastStationAlert || now - lastStationAlert >= 15000)) {
        char mac[13];
        GateCrypto::hex(event.mac, sizeof(event.mac), mac);
        audit("hub", "unknown-station", mac);
        networkAlert = "Unexpected device joined the camera network.";
        lastStationAlert = now;
      }
      continue;
    }
    if (!disconnectWindow || now - disconnectWindow >= 15000) {
      disconnectWindow = now;
      disconnects = 0;
    }
    if (disconnects < 6 && ++disconnects == 6) {
      audit("hub", "wifi-disconnect-burst", "six disconnects in 15 seconds");
      networkAlert = "Repeated Wi-Fi disconnects detected.";
    }
  }

  if (tamperPin < 0) return false;
  const bool open = digitalRead(tamperPin) == HIGH;
  if (open != tamperRaw) {
    tamperRaw = open;
    tamperChanged = now;
  }
  if (tamperOpen == tamperRaw || now - tamperChanged < 100) return false;
  tamperOpen = tamperRaw;
  if (tamperOpen) {
    lockdown = true;
    if (!security.putBool("lockdown", true)) Serial.println("Could not persist lockdown.");
    audit("hub", "tamper", "enclosure opened");
    return true;
  }
  audit("hub", "tamper", "enclosure restored");
  return false;
}

} // namespace GateSecurity
