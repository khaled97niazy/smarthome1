#include "camera_challenge.h"

#define REQUIRE(condition) do { if (!(condition)) return __LINE__; } while (false)

#include "guest_pass_policy.h"

extern "C" int run() {
  using namespace GuestPass;
  Policy pass = {};
  REQUIRE(!accepts(pass, 1000));
  REQUIRE(!setPolicy(pass, 0, 1300, false, true));
  REQUIRE(!setPolicy(pass, 1000, 1000, false, true));
  REQUIRE(!setPolicy(pass, 1000, 1000 + MaxValiditySeconds + 1, false, true));

  REQUIRE(setPolicy(pass, 1000, 1300, false, true));
  REQUIRE(accepts(pass, 1299));
  REQUIRE(!accepts(pass, 1300));
  REQUIRE(!setPolicy(pass, 1200, 1500, true, true));
  REQUIRE(setPolicy(pass, 1200, 1500, true, false));
  ++pass.totalUses;
  ++pass.usesInGrant;
  REQUIRE(accepts(pass, 1400));

  REQUIRE(setPolicy(pass, 1400, 1550, false, false));
  REQUIRE(!accepts(pass, 1401));
  REQUIRE(setPolicy(pass, 1401, 1500, false, true));
  REQUIRE(pass.totalUses == 1 && pass.usesInGrant == 0);
  REQUIRE(accepts(pass, 1499));
  REQUIRE(!accepts(pass, 1500));
  REQUIRE(setPolicy(pass, 1500, 1600, true, true));

  pass.revoked = true;
  REQUIRE(!setPolicy(pass, 1550, 1700, true, true));
  REQUIRE(!accepts(pass, 1550));

  bool pending = false;
  REQUIRE(!CameraChallenge::consume(pending, 10, 11, true, true));
  pending = true;
  REQUIRE(!CameraChallenge::consume(pending, 10, 20, false, true));
  REQUIRE(!CameraChallenge::consume(pending, 10, 20, true, false));
  REQUIRE(!CameraChallenge::consume(pending, 10, 1011, true, true));
  REQUIRE(CameraChallenge::consume(pending, 10, 1010, true, true));
  REQUIRE(!CameraChallenge::consume(pending, 10, 1010, true, true));
  pending = true;
  REQUIRE(CameraChallenge::consume(pending, UINT32_MAX - 5, 5, true, true));
  return 0;
}

#ifndef __wasm__
int main() { return run(); }
#endif
