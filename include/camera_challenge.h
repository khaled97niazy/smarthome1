#pragma once
#include <stdint.h>

namespace CameraChallenge {

// Call after sender and packet authentication. Consume only a matching fresh proof.
inline bool consume(bool &pending, uint32_t issued, uint32_t now,
                    bool sameEvent, bool sameChallenge) {
  if (!pending || now - issued > 1000 || !sameEvent || !sameChallenge) return false;
  pending = false;
  return true;
}

} // namespace CameraChallenge
