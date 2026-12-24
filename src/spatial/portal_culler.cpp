// SPDX-License-Identifier: AGPL-3.0-only
#include "spatial/portal_culler.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

namespace {

using fs::Box3;
using fs::Vector3;
using fs::spatial::PortalGate;
using fs::spatial::PortalQueryResult;

inline constexpr double kNearPlane = 0.05;

struct ClipRect {
  double min_x = -1.0;
  double max_x = 1.0;
  double min_y = -1.0;
  double max_y = 1.0;
};

struct ViewBasis {
  Vector3 fwd;
  Vector3 right;
  Vector3 up;
  double tan_half_x = 1.0;
  double tan_half_y = 1.0;
};

struct PortalNdcBounds {
  bool valid = false;
  double min_x = 0.0;
  double max_x = 0.0;
  double min_y = 0.0;
  double max_y = 0.0;
};

[[nodiscard]] bool containsId(const std::vector<std::uint32_t>& ids, std::uint32_t id) noexcept {
  return std::find(ids.begin(), ids.end(), id) != ids.end();
}

void appendUnique(std::vector<std::uint32_t>& ids, std::uint32_t id) {
  if (!containsId(ids, id)) {
    ids.push_back(id);
  }
}

[[nodiscard]] double axisDistanceSq(double value, double lo, double hi) noexcept {
  if (value < lo) {
    const double d = lo - value;
    return d * d;
  }
  if (value > hi) {
    const double d = value - hi;
    return d * d;
  }
  return 0.0;
}

[[nodiscard]] double boxDistanceSq(const Box3& box, const Vector3& point) noexcept {
  return axisDistanceSq(point.x, box.min.x, box.max.x) +
         axisDistanceSq(point.y, box.min.y, box.max.y) +
         axisDistanceSq(point.z, box.min.z, box.max.z);
}

[[nodiscard]] PortalNdcBounds projectPortalBounds(const PortalGate& portal,
                                                  const Vector3& eye,
                                                  const ViewBasis& basis) {
  PortalNdcBounds out{};

  Vector3 right = portal.right;
  const double right_len_sq = right.lengthSq();
  if (std::isfinite(right_len_sq) && right_len_sq > 1e-12) {
    right.multiplyScalar(1.0 / std::sqrt(right_len_sq));
  } else {
    right.set(1.0, 0.0, 0.0);
  }

  Vector3 up = portal.up;
  const double up_len_sq = up.lengthSq();
  if (std::isfinite(up_len_sq) && up_len_sq > 1e-12) {
    up.multiplyScalar(1.0 / std::sqrt(up_len_sq));
  } else {
    up.set(0.0, 1.0, 0.0);
  }

  const Vector3 right_offset = right * portal.half_width;
  const Vector3 up_offset = up * portal.half_height;

  const std::array<Vector3, 4> corners = {
      portal.center - right_offset - up_offset,
      portal.center + right_offset - up_offset,
      portal.center + right_offset + up_offset,
      portal.center - right_offset + up_offset,
  };

  std::array<Vector3, 4> view_poly{};
  for (std::size_t i = 0; i < 4; ++i) {
    const Vector3 rel = corners[i] - eye;
    view_poly[i].set(rel.dot(basis.right), rel.dot(basis.up), rel.dot(basis.fwd));
  }

  // Clip portal quadrilateral against the near plane vz >= kNearPlane.
  std::array<Vector3, 8> clipped{};
  std::size_t clipped_count = 0;
  for (std::size_t i = 0; i < 4; ++i) {
    const Vector3& cur = view_poly[i];
    const Vector3& prev = view_poly[(i + 3) % 4];
    const bool cur_in = cur.z >= kNearPlane;
    const bool prev_in = prev.z >= kNearPlane;
    if (cur_in != prev_in) {
      const double dz = cur.z - prev.z;
      double t = (std::fabs(dz) > 1e-12) ? ((kNearPlane - prev.z) / dz) : 0.0;
      t = std::clamp(t, 0.0, 1.0);
      Vector3 intersection = prev + (cur - prev) * t;
      if (intersection.z < kNearPlane) {
        intersection.z = kNearPlane;
      }
      clipped[clipped_count++] = intersection;
    }
    if (cur_in) {
      clipped[clipped_count++] = cur;
    }
  }

  if (clipped_count < 3) {
    return out;
  }

  double min_x = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
  bool has_valid_vertex = false;

  for (std::size_t i = 0; i < clipped_count; ++i) {
    const double vz = clipped[i].z;
    if (!std::isfinite(vz) || vz < kNearPlane) {
      continue;
    }
    const double ndc_x = clipped[i].x / (vz * basis.tan_half_x);
    const double ndc_y = clipped[i].y / (vz * basis.tan_half_y);
    if (!std::isfinite(ndc_x) || !std::isfinite(ndc_y)) {
      continue;
    }
    if (!has_valid_vertex) {
      min_x = max_x = ndc_x;
      min_y = max_y = ndc_y;
      has_valid_vertex = true;
    } else {
      min_x = std::min(min_x, ndc_x);
      max_x = std::max(max_x, ndc_x);
      min_y = std::min(min_y, ndc_y);
      max_y = std::max(max_y, ndc_y);
    }
  }

  if (!has_valid_vertex) {
    return out;
  }

  out.valid = true;
  out.min_x = min_x;
  out.max_x = max_x;
  out.min_y = min_y;
  out.max_y = max_y;
  return out;
}

void traversePortals(const std::vector<PortalGate>& portals,
                     const Vector3& eye,
                     const ViewBasis& basis,
                     std::uint32_t current_room,
                     const ClipRect& clip_rect,
                     int depth,
                     int max_depth,
                     std::vector<std::uint32_t>& visited_stack,
                     PortalQueryResult& result) {
  if (depth >= max_depth) {
    return;
  }

  for (const PortalGate& portal : portals) {
    if (!portal.open) {
      continue;
    }
    if (portal.room_a != current_room && portal.room_b != current_room) {
      continue;
    }

    const std::uint32_t next_room =
        (portal.room_a == current_room) ? portal.room_b : portal.room_a;

    if (containsId(visited_stack, next_room)) {
      continue;
    }

    const PortalNdcBounds pbounds = projectPortalBounds(portal, eye, basis);
    if (!pbounds.valid) {
      continue;
    }

    const double nx_min = std::max(clip_rect.min_x, pbounds.min_x);
    const double nx_max = std::min(clip_rect.max_x, pbounds.max_x);
    const double ny_min = std::max(clip_rect.min_y, pbounds.min_y);
    const double ny_max = std::min(clip_rect.max_y, pbounds.max_y);
    if (nx_min >= nx_max || ny_min >= ny_max) {
      continue;
    }

    appendUnique(result.visible_rooms, next_room);
    appendUnique(result.traversed_portals, portal.portal_id);

    const ClipRect narrowed{nx_min, nx_max, ny_min, ny_max};
    visited_stack.push_back(next_room);
    traversePortals(portals, eye, basis, next_room, narrowed, depth + 1, max_depth,
                    visited_stack, result);
    visited_stack.pop_back();
  }
}

}  // namespace

namespace fs::spatial {

bool PortalQueryResult::isRoomVisible(std::uint32_t room_id) const noexcept {
  return containsId(visible_rooms, room_id);
}

void PortalCuller::clear() {
  rooms_.clear();
  portals_.clear();
}

void PortalCuller::addRoom(std::uint32_t room_id, const Box3& bounds, std::string name) {
  rooms_.push_back(RoomCell{room_id, bounds, std::move(name)});
}

void PortalCuller::addPortal(const PortalGate& portal) {
  portals_.push_back(portal);
}

bool PortalCuller::setPortalOpen(std::uint32_t portal_id, bool open) noexcept {
  for (PortalGate& portal : portals_) {
    if (portal.portal_id == portal_id) {
      portal.open = open;
      return true;
    }
  }
  return false;
}

bool PortalCuller::isPortalOpen(std::uint32_t portal_id) const noexcept {
  for (const PortalGate& portal : portals_) {
    if (portal.portal_id == portal_id) {
      return portal.open;
    }
  }
  return false;
}

std::uint32_t PortalCuller::findRoomForPoint(const Vector3& point) const noexcept {
  if (rooms_.empty()) {
    return 0u;
  }

  for (const RoomCell& room : rooms_) {
    if (!room.bounds.isEmpty() && room.bounds.containsPoint(point)) {
      return room.room_id;
    }
  }

  std::uint32_t nearest_id = rooms_[0].room_id;
  double best_dist_sq = boxDistanceSq(rooms_[0].bounds, point);
  for (std::size_t i = 1; i < rooms_.size(); ++i) {
    const double dist_sq = boxDistanceSq(rooms_[i].bounds, point);
    if (dist_sq < best_dist_sq) {
      best_dist_sq = dist_sq;
      nearest_id = rooms_[i].room_id;
    }
  }
  return nearest_id;
}

PortalQueryResult PortalCuller::evaluateVisibility(const Vector3& eye,
                                                  const Vector3& forward,
                                                  double fov_y_rad,
                                                  double aspect,
                                                  int max_depth) const {
  PortalQueryResult result{};
  if (rooms_.empty()) {
    return result;
  }

  Vector3 fwd = forward;
  const double fwd_len_sq = fwd.lengthSq();
  if (!std::isfinite(fwd_len_sq) || fwd_len_sq < 1e-12) {
    fwd.set(0.0, 0.0, -1.0);
  } else {
    fwd.multiplyScalar(1.0 / std::sqrt(fwd_len_sq));
  }

  const Vector3 world_up(0.0, 1.0, 0.0);
  Vector3 cam_right;
  cam_right.crossVectors(fwd, world_up);
  const double right_len_sq = cam_right.lengthSq();
  if (!std::isfinite(right_len_sq) || right_len_sq < 1e-12) {
    cam_right.set(1.0, 0.0, 0.0);
  } else {
    cam_right.multiplyScalar(1.0 / std::sqrt(right_len_sq));
  }

  Vector3 cam_up;
  cam_up.crossVectors(cam_right, fwd);
  const double up_len_sq = cam_up.lengthSq();
  if (!std::isfinite(up_len_sq) || up_len_sq < 1e-12) {
    cam_up.set(0.0, 1.0, 0.0);
  } else {
    cam_up.multiplyScalar(1.0 / std::sqrt(up_len_sq));
  }

  const double safe_fov = std::isfinite(fov_y_rad) ? std::clamp(fov_y_rad, 0.2, 2.8) : 1.0472;
  const double safe_aspect = std::isfinite(aspect) ? std::max(0.25, aspect) : 1.7778;
  const double tan_half_y = std::tan(safe_fov * 0.5);
  const double tan_half_x = tan_half_y * safe_aspect;

  const ViewBasis basis{fwd, cam_right, cam_up, tan_half_x, tan_half_y};

  result.viewer_room_id = findRoomForPoint(eye);
  appendUnique(result.visible_rooms, result.viewer_room_id);

  std::vector<std::uint32_t> visited_stack;
  visited_stack.reserve(static_cast<std::size_t>(std::max(0, max_depth)) + 1u);
  visited_stack.push_back(result.viewer_room_id);

  const ClipRect full_clip{-1.0, 1.0, -1.0, 1.0};
  traversePortals(portals_, eye, basis, result.viewer_room_id, full_clip, 0, max_depth,
                  visited_stack, result);

  result.rooms_culled =
      (rooms_.size() >= result.visible_rooms.size())
          ? (rooms_.size() - result.visible_rooms.size())
          : 0u;
  return result;
}

}  // namespace fs::spatial
