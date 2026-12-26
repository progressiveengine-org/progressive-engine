// SPDX-License-Identifier: AGPL-3.0-only
#include "worldedit/camera.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

namespace fs::worldedit {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kMinPitch = 0.12;
constexpr double kMaxPitch = 1.5;
constexpr double kFlyMinPitch = -1.3;
constexpr double kFlyMaxPitch = 1.5;
}  // namespace

void EditCamera::setMode(const char* name) {
  const std::string to = name ? name : "";
  double ex = 0.0, ey = 0.0, ez = 0.0;
  eye(ex, ey, ez);
  const bool wasFree = fly || walk;
  top = (to == "top");
  walk = (to == "walk");
  fly = (to == "fly") || walk;
  if (fly) {
    if (!wasFree) dist = std::clamp(dist, std::max(minDist, 8.0), std::min(maxDist, 30.0));
    setEye(ex, ey, ez, yaw, pitch);
  } else if (wasFree) {
    pitch = std::clamp(pitch, 0.35, 1.35);
    dist = std::clamp(dist * 3.0, std::max(minDist, 12.0), std::min(maxDist, 250.0));
  }
}

void EditCamera::setEye(double ex, double ey, double ez, double yawTo, double pitchDown) {
  yaw = yawTo;
  if (!top) {
    pitch = (fly || walk) ? std::clamp(pitchDown, kFlyMinPitch, kFlyMaxPitch)
                          : std::clamp(pitchDown, kMinPitch, kMaxPitch);
  }
  const double p = pitchNow();
  const double flat = dist * std::cos(p);
  x = ex - std::sin(yaw) * flat;
  y = ey - dist * std::sin(p);
  z = ez - std::cos(yaw) * flat;
}

void EditCamera::lookAt(double px, double py, double pz, double ex, double ey, double ez) {
  x = px;
  y = py;
  z = pz;
  const double dx = px - ex;
  const double dy = py - ey;
  const double dz = pz - ez;
  const double flat = std::hypot(dx, dz);
  const double d = std::hypot(flat, dy);
  if (d > 2.0 && d < 600.0 && dy < -0.5) {
    dist = std::clamp(d, std::max(minDist, 12.0), std::min(maxDist, 250.0));
    yaw = std::atan2(-dx, -dz);
    pitch = std::clamp(std::atan2(-dy, flat), 0.35, 1.35);
  } else if (minDist < 1.0 && d > 1e-6) {
    dist = std::clamp(d, minDist, maxDist);
    yaw = std::atan2(-dx, -dz);
    pitch = std::clamp(std::atan2(-dy, flat), kMinPitch, kMaxPitch);
  } else {
    dist = 60.0;
    yaw = 0.6;
    pitch = 0.9;
  }
}

void EditCamera::setTop(bool on) {
  top = on;
  if (on) {
    fly = false;
    walk = false;
  }
}

void EditCamera::drag(double dx, double dy, double aspect) {
  const double a = (aspect > 0.0 && std::isfinite(aspect)) ? aspect : 1.0;
  if (top) {
    pan(dx, dy);
    return;
  }
  if (fly) {
    double ex = 0.0, ey = 0.0, ez = 0.0;
    eye(ex, ey, ez);
    setEye(ex, ey, ez, yaw + dx * 1.8 * a, pitch - dy * 1.6);
    return;
  }
  yaw -= dx * 3.2 * a;
  pitch = std::clamp(pitch + dy * 2.4, kMinPitch, kMaxPitch);
}

void EditCamera::pan(double dx, double dy) {
  if (fly && !top) {
    const double reach = walk ? 14.0 : std::max(6.0, dist);
    const double rx = std::cos(yaw);
    const double rz = -std::sin(yaw);
    x -= rx * dx * reach;
    z -= rz * dx * reach;
    if (walk) {
      x += -std::sin(yaw) * dy * reach;
      z += -std::cos(yaw) * dy * reach;
    } else {
      y += dy * reach;
    }
    return;
  }
  const double span = 2.0 * dist * std::tan(fov() * 0.5 * kPi / 180.0);
  const double fwd = dy * span / std::max(0.35, std::sin(pitchNow()));
  const double right = -dx * span;
  const double fx = -std::sin(yaw);
  const double fz = -std::cos(yaw);
  const double rx = std::cos(yaw);
  const double rz = -std::sin(yaw);
  x += fx * fwd + rx * right;
  z += fz * fwd + rz * right;
}

void EditCamera::zoom(double factor) {
  if (!(factor > 0.0) || !std::isfinite(factor)) return;
  if (fly && !top) {
    const double go = std::clamp((1.0 - factor) * std::max(10.0, dist) * 1.5, -60.0, 60.0);
    const double p = walk ? 0.0 : pitch;
    x += -std::sin(yaw) * std::cos(p) * go;
    z += -std::cos(yaw) * std::cos(p) * go;
    y += -std::sin(p) * go;
    return;
  }
  dist = std::clamp(dist * factor, minDist, maxDist);
}

void EditCamera::turn(double angle) {
  if (fly && !top) {
    double ex = 0.0, ey = 0.0, ez = 0.0;
    eye(ex, ey, ez);
    setEye(ex, ey, ez, yaw + angle, pitch);
    return;
  }
  yaw += angle;
}

void EditCamera::settle(const std::function<double(double x, double z)>& ground) {
  if (!ground) return;
  if (fly && !top) {
    double ex = 0.0, ey = 0.0, ez = 0.0;
    eye(ex, ey, ez);
    const double ge = ground(ex, ez);
    if (std::isfinite(ge) && (walk || ey < ge + 0.6)) {
      y += (walk ? ge + kEyeHeight : ge + 0.6) - ey;
    }
    return;
  }
  const double g = ground(x, z);
  if (std::isfinite(g)) y = g;
}

void EditCamera::eye(double& ex, double& ey, double& ez) const {
  const double p = pitchNow();
  const double flat = dist * std::cos(p);
  ex = x + std::sin(yaw) * flat;
  ey = y + dist * std::sin(p);
  ez = z + std::cos(yaw) * flat;
}

void EditCamera::applyTo(fs::Camera& cam, double aspect) const {
  double ex = 0.0, ey = 0.0, ez = 0.0;
  eye(ex, ey, ez);
  cam.fov = fov();
  cam.aspect = std::max(0.1, aspect);
  cam.position.set(ex, ey, ez);
  cam.lookAt(x, y, z);
  cam.updateProjectionMatrix();
  cam.updateMatrixWorld(true);
}

}  // namespace fs::worldedit
