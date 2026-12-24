// SPDX-License-Identifier: AGPL-3.0-only
#include "worldedit/camera.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace fs::worldedit {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kMinPitch = 0.08;
constexpr double kMaxPitch = 1.54;
constexpr double kFlyMinPitch = -1.2;
constexpr double kFlyMaxPitch = 1.3;
}  // namespace

void EditCamera::setMode(const char* name) {
  if (!name) return;
  const bool wantTop = std::strcmp(name, "top") == 0;
  const bool wantFly = std::strcmp(name, "fly") == 0;
  const bool wantWalk = std::strcmp(name, "walk") == 0;
  const bool wantFree = wantFly || wantWalk;
  const bool wasFree = (fly || walk) && !top;

  if (wantFree && !wasFree) {
    double ex = 0.0, ey = 0.0, ez = 0.0;
    eye(ex, ey, ez);
    top = false;
    fly = true;
    walk = wantWalk;
    setEye(ex, ey, ez, yaw, wantWalk ? 0.0 : std::clamp(pitch, kFlyMinPitch, kFlyMaxPitch));
    return;
  }

  top = wantTop;
  fly = wantFree;
  walk = wantWalk;
  if (!fly) {
    pitch = std::clamp(pitch, kMinPitch, kMaxPitch);
    dist = std::clamp(dist, minDist, maxDist);
  }
}

void EditCamera::setEye(double ex, double ey, double ez, double yawTo, double pitchDown) {
  yaw = yawTo;
  pitch = (fly && !top) ? std::clamp(pitchDown, kFlyMinPitch, kFlyMaxPitch)
                        : std::clamp(pitchDown, kMinPitch, kMaxPitch);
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
  const double dx = ex - px;
  const double dy = ey - py;
  const double dz = ez - pz;
  const double d = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (d > 1e-6) {
    dist = std::clamp(d, minDist, maxDist);
    yaw = std::atan2(dx, dz);
    const double flat = std::hypot(dx, dz);
    pitch = std::clamp(std::atan2(dy, flat), kMinPitch, kMaxPitch);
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
  (void)aspect;
  if (top) {
    pan(dx, dy);
    return;
  }
  if (fly) {
    double ex = 0.0, ey = 0.0, ez = 0.0;
    eye(ex, ey, ez);
    const double nextYaw = yaw - dx * 2.2;
    const double nextPitch = std::clamp(pitch + dy * 1.8, kFlyMinPitch, kFlyMaxPitch);
    setEye(ex, ey, ez, nextYaw, nextPitch);
    return;
  }
  yaw -= dx * 2.6;
  pitch = std::clamp(pitch + dy * 2.2, kMinPitch, kMaxPitch);
}

void EditCamera::pan(double dx, double dy) {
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
