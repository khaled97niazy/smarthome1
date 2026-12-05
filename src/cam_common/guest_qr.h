#pragma once
#include <esp_camera.h>

// Returns true while a guest QR is in view, whether or not the hub approves access.
bool guestQrObserve(const camera_fb_t &frame);
