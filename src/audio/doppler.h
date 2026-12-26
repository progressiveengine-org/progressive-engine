// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic acoustic Doppler shift and spatial listener concepts (`pe_audio`).
 */
#pragma once

#include <concepts>

namespace fs {

/**
 * Pitch multiplier for the acoustic Doppler effect:
 * `source` is source velocity toward the listener (m/s),
 * `listener` is listener velocity toward the source (m/s; negative: away).
 */
double doppler(double source, double listener);

/** Spatial listener (e.g. engine camera): world position `(x, z)` and right-axis matrixWorld elements. */
template <class Ear>
concept SirenEar = requires(const Ear& ear) {
  { ear.position.x } -> std::convertible_to<double>;
  { ear.position.z } -> std::convertible_to<double>;
  { ear.matrixWorld.elements[0] } -> std::convertible_to<double>;
};

template <class Ear>
concept AudioEar = SirenEar<Ear>;

namespace sirenDetail {

/** Dereference a moving emitter whether stored by value or by pointer. */
template <class Item>
const auto& carOf(const Item& item) {
  if constexpr (requires { item.id; }) return item;
  else return *item;
}

}  // namespace sirenDetail

}  // namespace fs
