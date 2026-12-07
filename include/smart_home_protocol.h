#pragma once

#include <Arduino.h>

// ---------------------------------------------------------------------------
// Shared Wi-Fi SoftAP & ESP-NOW Protocol (Main Hub + 2x HW-297 ESP32-CAM)
// ---------------------------------------------------------------------------
namespace SmartHomeNet {

constexpr char AP_SSID[] = "SmartHome-Net";

constexpr uint8_t WIFI_CHANNEL = 1;

// Static IPs on the Main Hub's SoftAP subnet (192.168.4.0/24)
constexpr uint8_t HUB_IP[4] = {192, 168, 4, 1};
constexpr uint8_t FACE_CAM_IP[4] = {192, 168, 4, 101};
constexpr uint8_t PLATE_CAM_IP[4] = {192, 168, 4, 102};
constexpr uint8_t SUBNET_MASK[4] = {255, 255, 255, 0};

constexpr uint32_t PACKET_MAGIC = 0x53484333; // "SHC3"

enum CamSource : uint8_t {
  CAM_SOURCE_FACE = 1,
  CAM_SOURCE_PLATE = 2,
};

enum CamEventType : uint8_t {
  CAM_EVENT_RECOGNIZED = 1,
  CAM_EVENT_UNKNOWN = 2,
  CAM_EVENT_HEARTBEAT = 3,
  CAM_EVENT_GUEST_QR = 4,
};

enum PacketStage : uint8_t {
  CHALLENGE_REQUEST = 1,
  CHALLENGE_REPLY = 2,
  EVENT_PROOF = 3,
  EVENT_RECEIPT = 4,
};

constexpr size_t CAM_LABEL_SIZE = 70;
constexpr char GUEST_PREFIX[] = "SG1:";
constexpr size_t GUEST_TOKEN_LENGTH = 68;

struct __attribute__((packed)) CamEventPacket {
  uint32_t magic;
  uint8_t source;     // CamSource
  uint8_t event;      // CamEventType
  int16_t matchId;    // Enrolled ID / plate index, or -1 if unknown
  uint8_t confidence; // 0-100%
  uint32_t seq;
  char label[CAM_LABEL_SIZE];
  uint8_t stage;
  uint8_t challenge[16];
  uint8_t tag[32];
};

static_assert(sizeof(CamEventPacket) == 132, "Camera wire format changed");

} // namespace SmartHomeNet
