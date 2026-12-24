// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Clean-room Portal / Room-Cell Occlusion Culler (`pe_spatial`) for multi-room
 * buildings, multi-story parking structures, and interior levels.
 *
 * Supports dynamic door-linked portals (`open = false` seals visibility cleanly)
 * and recursive screen-space frustum clipping across connected cells.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "engine/math/linear.h"
#include "engine/math/shapes.h"

namespace fs::spatial {

struct RoomCell {
  std::uint32_t room_id = 0;
  Box3 bounds{};
  std::string name;
};

struct PortalGate {
  std::uint32_t portal_id = 0;
  std::uint32_t room_a = 0;
  std::uint32_t room_b = 0;
  Vector3 center{};
  Vector3 right{1.0, 0.0, 0.0};
  Vector3 up{0.0, 1.0, 0.0};
  double half_width = 1.2;
  double half_height = 1.4;
  bool open = true;
};

struct PortalQueryResult {
  std::uint32_t viewer_room_id = 0;
  std::vector<std::uint32_t> visible_rooms;
  std::vector<std::uint32_t> traversed_portals;
  std::size_t rooms_culled = 0;

  [[nodiscard]] bool isRoomVisible(std::uint32_t room_id) const noexcept;
};

class PortalCuller {
 public:
  void clear();

  void addRoom(std::uint32_t room_id, const Box3& bounds, std::string name = "");
  void addPortal(const PortalGate& portal);

  /** Opens or closes a door-linked portal (closed portals block all visibility). */
  bool setPortalOpen(std::uint32_t portal_id, bool open) noexcept;
  [[nodiscard]] bool isPortalOpen(std::uint32_t portal_id) const noexcept;

  /** Locates the room containing `point` (or nearest room if outside all rooms, 0 if empty). */
  [[nodiscard]] std::uint32_t findRoomForPoint(const Vector3& point) const noexcept;

  /**
   * Evaluates visible room cells from `eye` looking along `forward` using
   * recursive clipped NDC portal rectangles up to `max_depth` hops.
   */
  [[nodiscard]] PortalQueryResult evaluateVisibility(const Vector3& eye,
                                                     const Vector3& forward,
                                                     double fov_y_rad = 1.0472,
                                                     double aspect = 1.7778,
                                                     int max_depth = 6) const;

  [[nodiscard]] const std::vector<RoomCell>& rooms() const noexcept { return rooms_; }
  [[nodiscard]] const std::vector<PortalGate>& portals() const noexcept { return portals_; }

 private:
  std::vector<RoomCell> rooms_;
  std::vector<PortalGate> portals_;
};

}  // namespace fs::spatial
