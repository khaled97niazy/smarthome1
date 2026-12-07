#pragma once

#include <WebServer.h>
#include "smart_home_protocol.h"

namespace GateSecurity {
void begin();
String wifiPassword();
const char *ntpServer();
bool initCameraRadio();
bool authenticateCamera(const SmartHomeNet::CamEventPacket &packet, const uint8_t mac[6]);
void acknowledgeCamera(const SmartHomeNet::CamEventPacket &packet);
void bindDashboard(WebServer &server);
bool dashboardAuthorized(WebServer &server, bool operatorOnly);
void audit(const char *actor, const char *action, const char *details);
bool redeem(const char *token, uint32_t nowMs);
bool lockedDown();
void knownFace();
void unknownFace(uint32_t nowMs);
bool poll(uint32_t nowMs);
const char *takeNetworkAlert();
void recordStationEvent(const uint8_t mac[6], bool connected);
void clockSynchronized(uint64_t epoch);
} // namespace GateSecurity
