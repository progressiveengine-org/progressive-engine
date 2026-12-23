// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Hybrid GPU skeletal animation & skinning for Progressive Engine.
 *
 * Uses three.js-compatible `RGBA32F` `boneTexture` uploads (`skinning_pars_vertex`)
 * so skeletons scale to 200+ bones without uniform-buffer limits on GLES 3.0 / WebGL 2.
 *
 * Hybrid pose sourcing:
 * - Keyframed `AnimationClip` tracks loaded from glTF 2.0 `animations[]` or authored in C++
 * - Direct procedural bone-matrix injection (`setProceduralBoneMatrices`, `blendProceduralBone`)
 *   for real-time rigs from `body-simulator`, IK, recoil impulses, or physics ragdolls
 * - Per-bone weight masks allowing lower-body clip locomotion blended with upper-body procedural aim
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "engine/engine.h"

namespace fs {

class Skeleton {
 public:
  std::vector<ObjectPtr> bones;
  std::vector<Matrix4> boneInverses;
  /** Tightly packed column-major 4x4 float matrices (`16 * bones.size()`). */
  std::vector<float> boneMatrices;
  /** RGBA32F GPU texture sampled by `getBoneMatrix()` in GLSL (`4 * bones` texels). */
  TexturePtr boneTexture;
  int boneTextureSize = 0;

  Skeleton() = default;
  Skeleton(std::vector<ObjectPtr> bones_, std::vector<Matrix4> inverses = {});

  /** Computes `boneInverses` from current `bones[i]->matrixWorld` if not provided. */
  void calculateInverses();

  /** Ensures `boneTexture` is allocated with power-of-two width divisible by 4. */
  void computeBoneTexture();

  /** Updates `boneMatrices` and `boneTexture` from the scene-graph `bones[i]->matrixWorld`. */
  void update();

  /**
   * Hybrid procedural injection: directly writes external bone transforms (e.g., from
   * `body-simulator` or IK). If `alreadyMultipliedByInverse` is false, each matrix is
   * post-multiplied by `boneInverses[i]`.
   */
  void setProceduralBoneMatrices(const std::vector<Matrix4>& matrices,
                                 bool alreadyMultipliedByInverse = false);

  /**
   * Blends a single bone's skin matrix toward a procedural transform by `alpha in [0, 1]`
   * (useful for upper-body aim/recoil layered over lower-body clip animations).
   */
  void blendProceduralBone(std::size_t boneIndex,
                           const Matrix4& proceduralMatrix,
                           double alpha,
                           bool alreadyMultipliedByInverse = false);
};

using SkeletonPtr = std::shared_ptr<Skeleton>;

class SkinnedMesh : public Mesh {
 public:
  Matrix4 bindMatrix;
  Matrix4 bindMatrixInverse;
  SkeletonPtr skeleton;

  SkinnedMesh();
  SkinnedMesh(GeometryPtr geo, MaterialPtr mat);
  SkinnedMesh(GeometryPtr geo, std::vector<MaterialPtr> mats);

  void bind(SkeletonPtr skel, const Matrix4* explicitBindMatrix = nullptr);
  void normalizeSkinWeights();
};

using SkinnedMeshPtr = std::shared_ptr<SkinnedMesh>;

enum class AnimPath : std::uint8_t {
  Translation = 0,
  Rotation = 1,
  Scale = 2,
};

enum class AnimInterpolation : std::uint8_t {
  Linear = 0,
  Step = 1,
  CubicSpline = 2,
};

struct AnimationTrack {
  int targetNodeIndex = -1;
  std::string targetNodeName;
  AnimPath path = AnimPath::Rotation;
  AnimInterpolation interpolation = AnimInterpolation::Linear;
  std::vector<float> times;
  /** Packed values: 3 floats/key for Translation/Scale, 4 floats/key (xyzw) for Rotation (3x for CubicSpline). */
  std::vector<float> values;
};

struct AnimationClip {
  std::string name;
  double duration = 0.0;
  std::vector<AnimationTrack> tracks;
};

/**
 * Multi-layer animation mixer supporting weighted clip blending and per-node masks
 * (e.g., locomotion clip on legs + aim/reload clip or procedural override on arms).
 */
class AnimationMixer {
 public:
  struct Layer {
    AnimationClip clip;
    double time = 0.0;
    double speed = 1.0;
    double weight = 1.0;
    bool loop = true;
    bool playing = true;
    /** Optional per-node mask matching `nodes.size()` (empty = all nodes weight 1.0). */
    std::vector<float> nodeMask;
  };

  explicit AnimationMixer(std::vector<ObjectPtr> nodes = {});

  void setNodes(std::vector<ObjectPtr> nodes);
  std::size_t addLayer(const AnimationClip& clip, double weight = 1.0, bool loop = true);
  void setLayerWeight(std::size_t layerIndex, double weight);
  void setLayerTime(std::size_t layerIndex, double timeSec);
  void setLayerNodeMask(std::size_t layerIndex, std::vector<float> mask);
  void clearLayers();

  [[nodiscard]] std::size_t layerCount() const noexcept { return layers_.size(); }
  [[nodiscard]] Layer* layer(std::size_t index) noexcept {
    return index < layers_.size() ? &layers_[index] : nullptr;
  }

  /** Advances playing layers by `dt` seconds and applies blended TRS onto bound `nodes`. */
  void update(double dt);

 private:
  std::vector<ObjectPtr> nodes_;
  std::vector<Vector3> restPos_;
  std::vector<Quaternion> restQuat_;
  std::vector<Vector3> restScale_;
  std::vector<Layer> layers_;
};

}  // namespace fs
