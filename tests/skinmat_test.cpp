// SPDX-License-Identifier: AGPL-3.0-only
// LINK: engine core platform
/**
 * Unit tests for Progressive Engine's on-demand GGX PBR material upgrader (`engine/skinmat.h`).
 */
#include <cassert>
#include <cstdio>

#include "engine/engine.h"
#include "engine/skinmat.h"
#include "platform/plat.h"

using namespace fs;

int main() {
  // Start in non-detailed (phone) mode: maps factory must not run.
  skinmat::forgetDetailed();
  skinmat::setPhone(true);
  assert(!skinmat::detailed());
  assert(!skinmat::detailedChosen());

  int factoryCalls = 0;
  MaterialParams base;
  base.color = Color(0x8899aa);
  MaterialPtr paint = skinmat::make(base, [&] {
    factoryCalls++;
    skinmat::Maps m;
    m.roughness = 0.25;
    m.metallic = 0.85;
    m.allowNoMap = true;
    return m;
  });
  assert(paint != nullptr);
  assert(factoryCalls == 0);
  assert(paint->type == MaterialType::Lambert);
  assert(!skinmat::isDetailed(*paint));
  assert(skinmat::alive() >= 1u);

  // Turning detailed materials ON upgrades live materials in place to GGX Phong + ShaderPatch.
  skinmat::setDetailed(true);
  assert(skinmat::detailed());
  assert(skinmat::detailedChosen());
  assert(factoryCalls == 1);
  assert(paint->type == MaterialType::Phong);
  assert(skinmat::isDetailed(*paint));

  // Turning detailed materials OFF reverts live materials cleanly back to plain Lambert.
  skinmat::setDetailed(false);
  assert(!skinmat::detailed());
  assert(paint->type == MaterialType::Lambert);
  assert(!skinmat::isDetailed(*paint));

  // Matte dielectric with no textures stays plain Lambert even when detailed() is true.
  skinmat::setDetailed(true);
  MaterialPtr matte = skinmat::make(base, [] {
    skinmat::Maps m;
    m.roughness = 1.0;
    m.metallic = 0.0;
    m.allowNoMap = true;
    return m;
  });
  assert(matte->type == MaterialType::Lambert);
  assert(!skinmat::isDetailed(*matte));

  // Weak-pointer registry cleans up released materials cleanly.
  const size_t beforeDrop = skinmat::alive();
  paint.reset();
  matte.reset();
  skinmat::forgetDetailed();
  assert(skinmat::alive() < beforeDrop);

  std::printf("skinmat: all checks passed\n");
  return 0;
}
