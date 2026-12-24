// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file portal_culler_test.cpp
 * @brief Unit tests for fs::spatial::PortalCuller room-cell occlusion culling.
 */

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "spatial/portal_culler.h"

namespace {

using namespace fs::spatial;
using fs::Box3;
using fs::Vector3;

int failures = 0;

#define CHECK(cond, ...)                                       \
  do {                                                         \
    if (!(cond)) {                                             \
      std::printf("FAIL (%s:%d): ", __FILE__, __LINE__);       \
      std::printf(__VA_ARGS__);                                \
      std::printf("\n");                                       \
      ++failures;                                              \
    }                                                          \
  } while (0)

[[nodiscard]] std::vector<std::uint32_t> sortedCopy(std::vector<std::uint32_t> values) {
  std::sort(values.begin(), values.end());
  return values;
}

[[nodiscard]] bool sameIds(const std::vector<std::uint32_t>& actual,
                           const std::vector<std::uint32_t>& expected) {
  return sortedCopy(actual) == sortedCopy(expected);
}

PortalCuller buildFourRoomBuilding() {
  PortalCuller culler;

  // Room 1: x in [-2, 2], y in [0, 3], z in [0, 6].
  culler.addRoom(1u, Box3(Vector3{-2.0, 0.0, 0.0}, Vector3{2.0, 3.0, 6.0}), "room_1");
  // Room 2: x in [-2, 2], y in [0, 3], z in [-6, 0].
  culler.addRoom(2u, Box3(Vector3{-2.0, 0.0, -6.0}, Vector3{2.0, 3.0, 0.0}), "room_2");
  // Room 3: x in [-2, 2], y in [0, 3], z in [-12, -6].
  culler.addRoom(3u, Box3(Vector3{-2.0, 0.0, -12.0}, Vector3{2.0, 3.0, -6.0}), "room_3");
  // Room 4: side room right of Room 2, x in [3, 9], y in [0, 3], z in [-6, 0].
  culler.addRoom(4u, Box3(Vector3{3.0, 0.0, -6.0}, Vector3{9.0, 3.0, 0.0}), "room_4");

  // Portal 10: Room 1 <-> Room 2 along -Z crossing z = 0.
  PortalGate p10{};
  p10.portal_id = 10u;
  p10.room_a = 1u;
  p10.room_b = 2u;
  p10.center.set(0.0, 1.5, 0.0);
  p10.right.set(1.0, 0.0, 0.0);
  p10.up.set(0.0, 1.0, 0.0);
  p10.half_width = 0.8;
  p10.half_height = 1.4;
  p10.open = true;
  culler.addPortal(p10);

  // Portal 20: Room 2 <-> Room 3 along -Z crossing z = -6.
  PortalGate p20{};
  p20.portal_id = 20u;
  p20.room_a = 2u;
  p20.room_b = 3u;
  p20.center.set(0.0, 1.5, -6.0);
  p20.right.set(1.0, 0.0, 0.0);
  p20.up.set(0.0, 1.0, 0.0);
  p20.half_width = 0.9;
  p20.half_height = 1.4;
  p20.open = true;
  culler.addPortal(p20);

  // Portal 30: Room 2 <-> Room 4 side right along +X at x = 2.5.
  PortalGate p30{};
  p30.portal_id = 30u;
  p30.room_a = 2u;
  p30.room_b = 4u;
  p30.center.set(2.5, 1.5, -3.0);
  p30.right.set(0.0, 0.0, 1.0);
  p30.up.set(0.0, 1.0, 0.0);
  p30.half_width = 0.9;
  p30.half_height = 1.4;
  p30.open = true;
  culler.addPortal(p30);

  return culler;
}

void testRoomLookupAndPortalState() {
  PortalCuller culler = buildFourRoomBuilding();

  CHECK(culler.findRoomForPoint(Vector3{0.0, 1.5, 3.0}) == 1u, "point in Room 1");
  CHECK(culler.findRoomForPoint(Vector3{0.0, 1.5, -3.0}) == 2u, "point in Room 2");
  CHECK(culler.findRoomForPoint(Vector3{0.0, 1.5, -9.0}) == 3u, "point in Room 3");
  CHECK(culler.findRoomForPoint(Vector3{6.0, 1.5, -3.0}) == 4u, "point in Room 4");

  // Outside all room boxes: should return nearest room by AABB distance.
  CHECK(culler.findRoomForPoint(Vector3{0.0, 1.5, 7.0}) == 1u,
        "point past Room 1 +Z resolves to Room 1");
  CHECK(culler.findRoomForPoint(Vector3{0.0, 1.5, -13.0}) == 3u,
        "point past Room 3 -Z resolves to Room 3");
  CHECK(culler.findRoomForPoint(Vector3{10.0, 1.5, -3.0}) == 4u,
        "point right of Room 4 resolves to Room 4");

  CHECK(culler.isPortalOpen(10u), "Portal 10 initially open");
  CHECK(culler.isPortalOpen(20u), "Portal 20 initially open");
  CHECK(culler.isPortalOpen(30u), "Portal 30 initially open");
  CHECK(!culler.isPortalOpen(999u), "unknown portal is reported closed");

  CHECK(culler.setPortalOpen(20u, false), "closing Portal 20 succeeds");
  CHECK(!culler.isPortalOpen(20u), "Portal 20 is closed");
  CHECK(culler.setPortalOpen(20u, true), "reopening Portal 20 succeeds");
  CHECK(culler.isPortalOpen(20u), "Portal 20 is open again");
  CHECK(!culler.setPortalOpen(999u, true), "unknown portal update returns false");
}

void testForwardFromRoom1() {
  const PortalCuller culler = buildFourRoomBuilding();
  const PortalQueryResult res =
      culler.evaluateVisibility(Vector3{0.0, 1.5, 3.0}, Vector3{0.0, 0.0, -1.0});

  CHECK(res.viewer_room_id == 1u, "viewer in Room 1");
  CHECK(res.isRoomVisible(1u), "Room 1 visible");
  CHECK(res.isRoomVisible(2u), "Room 2 visible");
  CHECK(res.isRoomVisible(3u), "Room 3 visible");
  CHECK(!res.isRoomVisible(4u), "off-angle Room 4 culled");
  CHECK(sameIds(res.visible_rooms, {1u, 2u, 3u}),
        "forward from Room 1 sees exactly Rooms 1, 2, 3");
  CHECK(sameIds(res.traversed_portals, {10u, 20u}),
        "forward from Room 1 traverses exactly Portals 10, 20");
  CHECK(res.rooms_culled == 1u, "exactly 1 room culled");
}

void testBackwardFromRoom1() {
  const PortalCuller culler = buildFourRoomBuilding();
  const PortalQueryResult res =
      culler.evaluateVisibility(Vector3{0.0, 1.5, 3.0}, Vector3{0.0, 0.0, 1.0});

  CHECK(res.viewer_room_id == 1u, "viewer in Room 1 looking backward");
  CHECK(res.isRoomVisible(1u), "Room 1 visible looking backward");
  CHECK(!res.isRoomVisible(2u), "Room 2 culled looking backward");
  CHECK(!res.isRoomVisible(3u), "Room 3 culled looking backward");
  CHECK(!res.isRoomVisible(4u), "Room 4 culled looking backward");
  CHECK(sameIds(res.visible_rooms, {1u}), "only Room 1 visible looking backward");
  CHECK(res.traversed_portals.empty(), "no portals traversed looking backward");
  CHECK(res.rooms_culled == 3u, "all other 3 rooms culled");
}

void testClosedDoorPortalCullsRoom3() {
  PortalCuller culler = buildFourRoomBuilding();
  CHECK(culler.setPortalOpen(20u, false), "close Portal 20");

  const PortalQueryResult res =
      culler.evaluateVisibility(Vector3{0.0, 1.5, 3.0}, Vector3{0.0, 0.0, -1.0});

  CHECK(res.isRoomVisible(1u), "Room 1 visible with Portal 20 closed");
  CHECK(res.isRoomVisible(2u), "Room 2 visible through Portal 10");
  CHECK(!res.isRoomVisible(3u), "Room 3 culled when Portal 20 is closed");
  CHECK(!res.isRoomVisible(4u), "Room 4 still culled off-angle");
  CHECK(sameIds(res.visible_rooms, {1u, 2u}),
        "closed Portal 20 limits visibility to Rooms 1, 2");
  CHECK(sameIds(res.traversed_portals, {10u}),
        "only Portal 10 traversed when Portal 20 closed");
  CHECK(res.rooms_culled == 2u, "Rooms 3 and 4 culled");
}

void testLookRightFromRoom2() {
  const PortalCuller culler = buildFourRoomBuilding();
  const PortalQueryResult res =
      culler.evaluateVisibility(Vector3{0.0, 1.5, -3.0}, Vector3{1.0, 0.0, 0.0});

  CHECK(res.viewer_room_id == 2u, "viewer in Room 2 looking right");
  CHECK(res.isRoomVisible(2u), "Room 2 visible");
  CHECK(res.isRoomVisible(4u), "Room 4 visible through side Portal 30");
  CHECK(!res.isRoomVisible(1u), "Room 1 culled looking right");
  CHECK(!res.isRoomVisible(3u), "Room 3 culled looking right");
  CHECK(sameIds(res.visible_rooms, {2u, 4u}),
        "looking right from Room 2 sees exactly Rooms 2, 4");
  CHECK(sameIds(res.traversed_portals, {30u}),
        "looking right from Room 2 traverses Portal 30");
  CHECK(res.rooms_culled == 2u, "Rooms 1 and 3 culled");
}

void testNearPlaneClipAndFallbackBasis() {
  const PortalCuller culler = buildFourRoomBuilding();

  // Eye positioned right at Portal 10 so corners straddle the near plane vz = 0.05.
  const PortalQueryResult straddle =
      culler.evaluateVisibility(Vector3{0.0, 1.5, 0.2}, Vector3{0.0, 0.0, -1.0});
  CHECK(straddle.isRoomVisible(1u) || straddle.isRoomVisible(2u),
        "near-plane straddling portal query is valid");
  CHECK(straddle.isRoomVisible(2u),
        "portal partially straddling near plane still admits Room 2");

  // Zero forward vector falls back to -Z safely.
  const PortalQueryResult zero_fwd =
      culler.evaluateVisibility(Vector3{0.0, 1.5, 3.0}, Vector3{0.0, 0.0, 0.0});
  CHECK(zero_fwd.isRoomVisible(2u), "zero forward fallback sees Room 2");
  CHECK(!zero_fwd.isRoomVisible(4u), "zero forward fallback culls Room 4");
}

void testEmptyCuller() {
  PortalCuller empty;
  CHECK(empty.findRoomForPoint(Vector3{0.0, 0.0, 0.0}) == 0u,
        "empty culler returns room 0");
  CHECK(!empty.setPortalOpen(1u, false), "empty culler portal update returns false");
  CHECK(!empty.isPortalOpen(1u), "empty culler has no open portals");

  const PortalQueryResult res =
      empty.evaluateVisibility(Vector3{0.0, 0.0, 0.0}, Vector3{0.0, 0.0, -1.0});
  CHECK(res.viewer_room_id == 0u, "empty culler viewer room is 0");
  CHECK(res.visible_rooms.empty(), "empty culler has no visible rooms");
  CHECK(res.traversed_portals.empty(), "empty culler has no traversed portals");
  CHECK(res.rooms_culled == 0u, "empty culler culls 0 rooms");

  empty.addRoom(1u, Box3(Vector3{-1.0, 0.0, -1.0}, Vector3{1.0, 3.0, 1.0}), "temp");
  empty.clear();
  CHECK(empty.rooms().empty(), "clear removes rooms");
  CHECK(empty.portals().empty(), "clear removes portals");
}

}  // namespace

int main() {
  testRoomLookupAndPortalState();
  testForwardFromRoom1();
  testBackwardFromRoom1();
  testClosedDoorPortalCullsRoom3();
  testLookRightFromRoom2();
  testNearPlaneClipAndFallbackBasis();
  testEmptyCuller();

  if (failures > 0) {
    std::printf("portal_culler_test: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("portal_culler_test: OK\n");
  return 0;
}
