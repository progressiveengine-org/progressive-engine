// LINK: engine core platform
// SPDX-License-Identifier: AGPL-3.0-only
/**
 * The sky (src/render/sky): the dome drawn behind everything, the sun's direction by the compass,
 * the light and the colours by how high the sun stands, the fog in the horizon's colour, and the
 * dome and the sun following the camera.  (The checks of the first draft's sky_test, on today's Sky;
 * the weather's changes to it are tests/game_weather_test.cpp's.)
 */
#include <cassert>
#include <cmath>
#include <cstdio>
#include <variant>

#include "engine/engine.h"
#include "engine/sky.h"

using namespace fs;

namespace {

bool near(double a, double b, double eps = 1e-9) { return std::fabs(a - b) <= eps; }

const Vector3& sunDir(const Sky& sky) { return std::get<Vector3>(sky.uSunDir->value); }
const Color& colorOf(const UniformPtr& u) { return std::get<Color>(u->value); }

}  // namespace

int main() {
  Sky sky;

  // the dome: the sky's own shader, drawn last among opaque geometry at far depth (z=w, LEQUAL) for Hi-Z cloud rejection
  assert(sky.dome && sky.dome->name == "sky" && sky.dome->material->name == "sky");
  assert(sky.dome->renderOrder == 1000 && !sky.dome->frustumCulled);
  assert(!sky.dome->material->depthWrite && sky.dome->material->depthTest && !sky.dome->material->fog && sky.dome->material->side == Side::Back);

  // the sun as it starts: high (52° in the south-west), a full day's light
  assert(sunDir(sky).y > 0.5 && near(sunDir(sky).length(), 1));
  assert(sunDir(sky).x < 0 && sunDir(sky).z > 0);   // (215°: south-west – south is +Z, west −X)
  assert(near(sky.sun->intensity, 3.2) && near(sky.hemi->intensity, 1.2));

  // the fog has the horizon's colour, so that what is far blends into the sky; it begins at 300 m and is thick at 2400 m
  assert(sky.fog->color.equals(colorOf(sky.uHorizon)));
  assert(sky.fog->near == 300 && sky.fog->far == 2400);

  // a sun just below the horizon: no sunlight, a dim sky, a darker zenith – and the fog still the horizon's colour
  const double dayZenith = colorOf(sky.uZenith).b;
  sky.setSun(-6, 180);
  assert(sky.sun->intensity < 0.1 && sky.hemi->intensity < 0.4);
  assert(colorOf(sky.uZenith).b < dayZenith);
  assert(sky.fog->color.equals(colorOf(sky.uHorizon)));
  // … and the light comes back with the sun: more at 10° than at the horizon, all of it from 18° on
  sky.setSun(0, 180);
  const double dawn = sky.sun->intensity;
  sky.setSun(10, 180);
  assert(sky.sun->intensity > dawn && sky.sun->intensity < 3.2);
  sky.setSun(18, 180);
  assert(near(sky.sun->intensity, 3.2));

  // the compass: north is −Z, east +X, south +Z (azimuth in degrees, 180 = south)
  sky.setSun(0, 90);
  assert(sunDir(sky).x > 0.99 && std::fabs(sunDir(sky).z) < 1e-6);
  sky.setSun(0, 0);
  assert(sunDir(sky).z < -0.99);
  sky.setSun(0, 180);
  assert(sunDir(sky).z > 0.99);
  // the light stands where the sun is
  sky.setSun(30, 90);
  Vector3 toLight = sky.sun->position.clone().normalize();
  assert(toLight.distanceTo(sunDir(sky)) < 1e-9);

  // follow(): the dome sits on the camera, the sun aims at the focus from 300 m along its direction (no shadows: not snapped)
  const std::shared_ptr<Camera> cam = perspectiveCamera(60, 1, 0.1, 1000);
  cam->position.set(100, 50, -20);
  const Vector3 focus(7, 3, -11);
  sky.follow(*cam, focus);
  assert(sky.dome->position.equals(Vector3(100, 50, -20)));
  assert(sky.sun->target->position.equals(focus));
  assert(sky.sun->position.distanceTo(focus.clone().addScaledVector(sunDir(sky), 300)) < 1e-9);
  sky.dome->updateMatrixWorld();
  Vector3 wp;
  sky.dome->getWorldPosition(wp);
  assert(near(wp.x, 100) && near(wp.y, 50) && near(wp.z, -20));

  std::printf("sky: all checks passed\n");
  return 0;
}
