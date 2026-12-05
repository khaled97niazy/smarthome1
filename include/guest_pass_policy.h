#pragma once
#include <stdint.h>

namespace GuestPass {
constexpr uint64_t MaxValiditySeconds = 86400;

struct Policy {
  uint64_t expiry;
  uint32_t totalUses;
  uint32_t usesInGrant;
  bool repeat;
  bool revoked;
};

inline bool accepts(const Policy &pass, uint64_t now) {
  return now > 0 && now < pass.expiry && !pass.revoked &&
         (pass.repeat || pass.usesInGrant == 0) && pass.totalUses < UINT32_MAX;
}

inline bool setPolicy(Policy &pass, uint64_t now, uint64_t expiry, bool repeat, bool reactivate) {
  if (pass.revoked || now == 0 || expiry <= now || expiry - now > MaxValiditySeconds ||
      accepts(pass, now) == reactivate) return false;
  pass.expiry = expiry;
  pass.repeat = repeat;
  if (reactivate) pass.usesInGrant = 0;
  return true;
}
} // namespace GuestPass
