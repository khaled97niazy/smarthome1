#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include <esp_system.h>
#include <mbedtls/md.h>
#include <stddef.h>
#include "smart_home_protocol.h"

namespace GateCrypto {

inline bool hmac(const uint8_t *key, size_t keyLength, const void *data, size_t length, uint8_t out[32]) {
  const auto *sha256 = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  return sha256 && mbedtls_md_hmac(sha256, key, keyLength,
                                  static_cast<const uint8_t *>(data), length, out) == 0;
}

inline bool equal(const void *left, const void *right, size_t size) {
  const auto *a = static_cast<const uint8_t *>(left);
  const auto *b = static_cast<const uint8_t *>(right);
  volatile uint8_t difference = 0;
  for (size_t i = 0; i < size; ++i) difference |= a[i] ^ b[i];
  return difference == 0;
}

inline void hex(const uint8_t *data, size_t size, char *out) {
  static const char digits[] = "0123456789abcdef";
  for (size_t i = 0; i < size; ++i) {
    out[2 * i] = digits[data[i] >> 4];
    out[2 * i + 1] = digits[data[i] & 15];
  }
  out[2 * size] = '\0';
}

inline bool unhex(const char *text, uint8_t *out, size_t size) {
  if (strlen(text) != 2 * size) return false;
  for (size_t i = 0; i < size; ++i) {
    int value = 0;
    for (size_t j = 0; j < 2; ++j) {
      const char digit = text[2 * i + j];
      if (digit >= '0' && digit <= '9') value = value * 16 + digit - '0';
      else if (digit >= 'a' && digit <= 'f') value = value * 16 + digit - 'a' + 10;
      else return false;
    }
    out[i] = value;
  }
  return true;
}

inline bool readKey(Preferences &prefs, const char *name, void *key, size_t length) {
  return prefs.getBytesLength(name) == length && prefs.getBytes(name, key, length) == length;
}

inline bool sign(SmartHomeNet::CamEventPacket &packet, const uint8_t key[32]) {
  return hmac(key, 32, &packet, offsetof(SmartHomeNet::CamEventPacket, tag), packet.tag);
}

inline bool verify(const SmartHomeNet::CamEventPacket &packet, const uint8_t key[32]) {
  uint8_t tag[32];
  return hmac(key, 32, &packet, offsetof(SmartHomeNet::CamEventPacket, tag), tag) &&
         equal(tag, packet.tag, sizeof(tag));
}

} // namespace GateCrypto
