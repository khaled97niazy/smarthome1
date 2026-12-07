#include "guest_qr.h"

#include "cam_net.h"
#include "../cam_plate/quirc/quirc.h"
#include <esp_heap_caps.h>
#include <esp_jpg_decode.h>

namespace {

struct Decoder {
  struct quirc *reader = nullptr;
  struct quirc_code *code = nullptr;
  struct quirc_data *data = nullptr;
  int width = 0;
  int height = 0;
  uint32_t lastScan = 0;
  uint32_t lastSeen = 0;
  uint32_t lastSend = 0;
  uint8_t misses = 0;
  char presented[SmartHomeNet::GUEST_TOKEN_LENGTH + 1] = {};
  bool dispatched = false;
};

Decoder decoder;

bool beginImage(int width, int height, uint8_t *&image) {
  if (width <= 0 || height <= 0 || width > 640 || height > 480) return false;
  auto &d = decoder;
  if (!d.reader) d.reader = quirc_new();
  if (!d.code) d.code = static_cast<struct quirc_code *>(ps_calloc(1, sizeof(*d.code)));
  if (!d.data) d.data = static_cast<struct quirc_data *>(ps_calloc(1, sizeof(*d.data)));
  if (!d.reader || !d.code || !d.data) return false;
  if (width != d.width || height != d.height) {
    if (quirc_resize(d.reader, width, height) != 0) return false;
    d.width = width;
    d.height = height;
  }
  image = quirc_begin(d.reader, nullptr, nullptr);
  return image != nullptr;
}

struct JpegContext {
  const camera_fb_t &frame;
  uint8_t *image;
};

size_t readJpeg(void *raw, size_t index, uint8_t *dest, size_t length) {
  const auto &frame = static_cast<JpegContext *>(raw)->frame;
  if (index >= frame.len) return 0;
  const size_t count = min(length, frame.len - index);
  if (dest) memcpy(dest, frame.buf + index, count);
  return count;
}

bool writeJpeg(void *raw, uint16_t x, uint16_t y, uint16_t width, uint16_t height, uint8_t *rgb) {
  auto &ctx = *static_cast<JpegContext *>(raw);
  if (!rgb) {
    if (ctx.image) return true;
    return beginImage(width, height, ctx.image);
  }
  if (!ctx.image || x + width > decoder.width || y + height > decoder.height) return false;
  for (int row = 0; row < height; ++row) {
    auto *gray = ctx.image + (y + row) * decoder.width + x;
    for (int col = 0; col < width; ++col, rgb += 3)
      gray[col] = (77U * rgb[0] + 150U * rgb[1] + 29U * rgb[2]) >> 8;
  }
  return true;
}

bool readFrame(const camera_fb_t &frame) {
  if (frame.format == PIXFORMAT_JPEG) {
    JpegContext ctx = {frame, nullptr};
    const auto scale = frame.width > 640 || frame.height > 480 ? JPG_SCALE_2X : JPG_SCALE_NONE;
    return esp_jpg_decode(frame.len, scale, readJpeg, writeJpeg, &ctx) == ESP_OK && ctx.image;
  }
  uint8_t *gray = nullptr;
  const size_t pixels = frame.width * frame.height;
  if (frame.format != PIXFORMAT_RGB565 || frame.len < 2 * pixels ||
      !beginImage(frame.width, frame.height, gray)) return false;
  for (size_t i = 0; i < pixels; ++i) {
    const uint16_t pixel = (frame.buf[2 * i] << 8) | frame.buf[2 * i + 1];
    const unsigned r = ((pixel >> 11) & 31) << 3;
    const unsigned g = ((pixel >> 5) & 63) << 2;
    const unsigned b = (pixel & 31) << 3;
    gray[i] = (77U * r + 150U * g + 29U * b) >> 8;
  }
  return true;
}

} // namespace

bool guestQrObserve(const camera_fb_t &frame) {
  auto &d = decoder;
  const uint32_t now = millis();
  if (now - d.lastScan < 175) return d.presented[0] && now - d.lastSeen < 900;
  d.lastScan = now;
  if (!readFrame(frame)) return false;
  quirc_end(d.reader);
  for (int i = 0; i < quirc_count(d.reader); ++i) {
    quirc_extract(d.reader, i, d.code);
    if (quirc_decode(d.code, d.data) != QUIRC_SUCCESS) continue;
    if (d.data->payload_len != SmartHomeNet::GUEST_TOKEN_LENGTH ||
        memcmp(d.data->payload, SmartHomeNet::GUEST_PREFIX, sizeof(SmartHomeNet::GUEST_PREFIX) - 1) != 0) continue;
    if (memcmp(d.presented, d.data->payload, SmartHomeNet::GUEST_TOKEN_LENGTH) != 0) {
      memcpy(d.presented, d.data->payload, SmartHomeNet::GUEST_TOKEN_LENGTH);
      d.dispatched = false;
    }
    d.misses = 0;
    d.lastSeen = now;
    if (!d.dispatched && now - d.lastSend > 400) {
      d.lastSend = now;
      // A lost receipt leaves the gate decision uncertain. Require a new
      // physical presentation before issuing another distinct authorization.
      camNetSendEvent(SmartHomeNet::CAM_EVENT_GUEST_QR, -1, 0, d.presented, &d.dispatched);
    }
    return true;
  }
  if (d.presented[0] && d.misses < 8) ++d.misses;
  if (d.misses >= 5 && now - d.lastSeen >= 2200) {
    d.presented[0] = 0;
    d.dispatched = false;
  }
  return d.presented[0] && now - d.lastSeen < 900;
}
