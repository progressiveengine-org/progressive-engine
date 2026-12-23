// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file skinning.cpp
 * @brief Hybrid GPU skeletal animation & skinning for Progressive Engine.
 *
 * Implements:
 * - `Skeleton`: inverse bind matrices, RGBA32F GPU `boneTexture` allocation/upload,
 *   scene-graph driven updates, and direct/procedural per-bone matrix injection/blending.
 * - `SkinnedMesh`: binding a skeleton and normalising per-vertex skin weights.
 * - `AnimationMixer`: multi-layer clip evaluation with Step, Linear (lerp / slerp),
 *   and CubicSpline (Hermite) interpolation, weighted overlay blending, and per-node masks.
 */
#include "engine/skinning.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace fs {

namespace {

/** Computes boneTexture width: ceil(sqrt(max(1, boneCount) * 4)), rounded up to a multiple of 4. */
int computeBoneTextureSize(std::size_t boneCount) {
  const double needed = static_cast<double>(std::max<std::size_t>(1, boneCount)) * 4.0;
  int size = static_cast<int>(std::ceil(std::sqrt(needed)));
  size = ((size + 3) / 4) * 4;
  return std::max(size, 4);
}

/** Writes a single bone skin matrix into both `boneMatrices` and the CPU backing `boneTexture->floatData`. */
void storeBoneMatrix(std::vector<float>& boneMatrices, TexturePtr& boneTexture, std::size_t boneIndex, const Matrix4& m) {
  const std::size_t need = (boneIndex + 1u) * 16u;
  if (boneMatrices.size() < need) boneMatrices.resize(need, 0.0f);
  for (int k = 0; k < 16; k++) {
    const float f = static_cast<float>(m.elements[k]);
    boneMatrices[boneIndex * 16u + static_cast<std::size_t>(k)] = f;
    if (boneTexture && boneTexture->floatData) {
      const std::size_t off = boneIndex * 16u + static_cast<std::size_t>(k);
      if (off < boneTexture->floatData->size()) (*boneTexture->floatData)[off] = f;
    }
  }
}

/** Reads a bone skin matrix from `boneMatrices` if present, else computes it from the bone's world matrix. */
Matrix4 computeCurrentBoneMatrix(const Skeleton& skel, std::size_t boneIndex) {
  Matrix4 m;
  const std::size_t off = boneIndex * 16u;
  if (skel.boneMatrices.size() >= off + 16u) {
    for (int k = 0; k < 16; k++) m.elements[k] = static_cast<double>(skel.boneMatrices[off + static_cast<std::size_t>(k)]);
    return m;
  }
  const Matrix4 inv = boneIndex < skel.boneInverses.size() ? skel.boneInverses[boneIndex] : Matrix4();
  if (boneIndex < skel.bones.size() && skel.bones[boneIndex]) {
    m.multiplyMatrices(skel.bones[boneIndex]->matrixWorld, inv);
  } else {
    m.copy(inv);
  }
  return m;
}

/** Evaluates a single animation track at `time` (seconds), updating the matching TRS component. */
bool evaluateTrack(const AnimationTrack& tr, double time, Vector3& outPos, Quaternion& outQuat, Vector3& outScale) {
  const std::size_t nKeys = tr.times.size();
  if (nKeys == 0 || tr.values.empty()) return false;
  const bool isRot = tr.path == AnimPath::Rotation;
  const std::size_t comps = isRot ? 4u : 3u;
  const std::size_t stride = tr.interpolation == AnimInterpolation::CubicSpline ? comps * 3u : comps;
  if (tr.values.size() < nKeys * stride) return false;

  auto readValue = [&](std::size_t keyIndex, double* dst) {
    std::size_t base = 0;
    if (tr.interpolation == AnimInterpolation::CubicSpline) {
      base = keyIndex * stride + comps;  // [inTangent, value, outTangent]
    } else {
      base = keyIndex * comps;
    }
    for (std::size_t c = 0; c < comps; c++) dst[c] = static_cast<double>(tr.values[base + c]);
  };
  auto readInTangent = [&](std::size_t keyIndex, double* dst) {
    const std::size_t base = keyIndex * stride;
    for (std::size_t c = 0; c < comps; c++) dst[c] = static_cast<double>(tr.values[base + c]);
  };
  auto readOutTangent = [&](std::size_t keyIndex, double* dst) {
    const std::size_t base = keyIndex * stride + comps * 2u;
    for (std::size_t c = 0; c < comps; c++) dst[c] = static_cast<double>(tr.values[base + c]);
  };
  auto assign = [&](const double* v) {
    if (tr.path == AnimPath::Translation) {
      outPos.set(v[0], v[1], v[2]);
    } else if (tr.path == AnimPath::Scale) {
      outScale.set(v[0], v[1], v[2]);
    } else {
      outQuat.set(v[0], v[1], v[2], v[3]);
      const double len = outQuat.length();
      if (len > 1e-12) outQuat.normalize();
      else outQuat.identity();
    }
  };

  double v0[4] = {0, 0, 0, 0};
  double v1[4] = {0, 0, 0, 0};

  if (nKeys == 1 || time <= static_cast<double>(tr.times.front())) {
    readValue(0, v0);
    assign(v0);
    return true;
  }
  if (time >= static_cast<double>(tr.times.back())) {
    readValue(nKeys - 1u, v0);
    assign(v0);
    return true;
  }

  // Locate interval [i, i+1] containing `time`.
  std::size_t i = 0;
  while (i + 1u < nKeys && static_cast<double>(tr.times[i + 1u]) < time) i++;
  if (i + 1u >= nKeys) i = nKeys - 2u;
  const double t0 = static_cast<double>(tr.times[i]);
  const double t1 = static_cast<double>(tr.times[i + 1u]);
  const double dt = t1 - t0;
  const double alpha = dt > 1e-12 ? std::clamp((time - t0) / dt, 0.0, 1.0) : 0.0;

  readValue(i, v0);
  readValue(i + 1u, v1);

  if (tr.interpolation == AnimInterpolation::Step) {
    assign(v0);
    return true;
  }

  if (tr.interpolation == AnimInterpolation::Linear) {
    if (isRot) {
      Quaternion qa(static_cast<double>(v0[0]), static_cast<double>(v0[1]), static_cast<double>(v0[2]), static_cast<double>(v0[3]));
      Quaternion qb(static_cast<double>(v1[0]), static_cast<double>(v1[1]), static_cast<double>(v1[2]), static_cast<double>(v1[3]));
      if (qa.lengthSq() > 1e-12) qa.normalize();
      if (qb.lengthSq() > 1e-12) qb.normalize();
      qa.slerp(qb, alpha);
      assign(qa.toArray().data());
    } else {
      double out[3];
      for (std::size_t c = 0; c < 3u; c++) out[c] = v0[c] + (v1[c] - v0[c]) * alpha;
      assign(out);
    }
    return true;
  }

  // CubicSpline (Hermite spline with glTF tangents)
  double m0[4] = {0, 0, 0, 0};
  double m1[4] = {0, 0, 0, 0};
  readOutTangent(i, m0);
  readInTangent(i + 1u, m1);
  const double a2 = alpha * alpha;
  const double a3 = a2 * alpha;
  const double h00 = 2.0 * a3 - 3.0 * a2 + 1.0;
  const double h10 = a3 - 2.0 * a2 + alpha;
  const double h01 = -2.0 * a3 + 3.0 * a2;
  const double h11 = a3 - a2;
  double out[4] = {0, 0, 0, 0};
  for (std::size_t c = 0; c < comps; c++) {
    out[c] = h00 * v0[c] + h10 * dt * m0[c] + h01 * v1[c] + h11 * dt * m1[c];
  }
  assign(out);
  return true;
}

/** Returns true if `tr` targets node index `nodeIndex` (or matches by name when a name is set). */
bool trackTargetsNode(const AnimationTrack& tr, std::size_t nodeIndex, const Object3D* node) {
  if (!tr.targetNodeName.empty()) {
    return node && node->name == tr.targetNodeName;
  }
  if (tr.targetNodeIndex >= 0) return static_cast<std::size_t>(tr.targetNodeIndex) == nodeIndex;
  return false;
}

/** Computes a clip's duration from its tracks if the declared duration is unset. */
double effectiveClipDuration(const AnimationClip& clip) {
  double dur = clip.duration;
  if (dur <= 0.0) {
    for (const AnimationTrack& tr : clip.tracks) {
      if (!tr.times.empty()) dur = std::max(dur, static_cast<double>(tr.times.back()));
    }
  }
  return dur;
}

}  // namespace

// ---------------------------------------------------------------------------
// Skeleton
// ---------------------------------------------------------------------------

Skeleton::Skeleton(std::vector<ObjectPtr> bones_, std::vector<Matrix4> inverses) : bones(std::move(bones_)), boneInverses(std::move(inverses)) {
  if (boneInverses.size() != bones.size()) {
    calculateInverses();
  }
  computeBoneTexture();
  if (!bones.empty()) {
    update();
  }
}

void Skeleton::calculateInverses() {
  boneInverses.resize(bones.size());
  for (std::size_t i = 0; i < bones.size(); i++) {
    if (bones[i]) {
      boneInverses[i].copy(bones[i]->matrixWorld);
      boneInverses[i].invert();
    } else {
      boneInverses[i].identity();
    }
  }
}

void Skeleton::computeBoneTexture() {
  const int size = computeBoneTextureSize(bones.size());
  boneTextureSize = size;
  const std::size_t texFloats = static_cast<std::size_t>(size) * static_cast<std::size_t>(size) * 4u;
  boneTexture = dataTextureFloat(std::vector<float>(texFloats, 0.0f), size, size, PixelFormat::RGBA);
  boneTexture->magFilter = Filter::Nearest;
  boneTexture->minFilter = Filter::Nearest;
  boneTexture->wrapS = Wrapping::ClampToEdge;
  boneTexture->wrapT = Wrapping::ClampToEdge;
  boneTexture->generateMipmaps = false;
  boneTexture->flipY = false;
  boneTexture->needsUpdate();
  boneMatrices.assign(bones.size() * 16u, 0.0f);
}

void Skeleton::update() {
  const int neededSize = computeBoneTextureSize(bones.size());
  if (!boneTexture || !boneTexture->floatData || boneTextureSize != neededSize) {
    computeBoneTexture();
  }
  const std::size_t count = bones.size();
  if (boneMatrices.size() != count * 16u) {
    boneMatrices.assign(count * 16u, 0.0f);
  }
  if (count == 0) {
    boneTexture->needsUpdate();
    return;
  }
  const Matrix4 identity;
  for (std::size_t i = 0; i < count; i++) {
    const Matrix4& inv = i < boneInverses.size() ? boneInverses[i] : identity;
    Matrix4 m;
    if (bones[i]) {
      m.multiplyMatrices(bones[i]->matrixWorld, inv);
    } else {
      m.copy(inv);
    }
    storeBoneMatrix(boneMatrices, boneTexture, i, m);
  }
  boneTexture->needsUpdate();
}

void Skeleton::setProceduralBoneMatrices(const std::vector<Matrix4>& matrices, bool alreadyMultipliedByInverse) {
  if (matrices.empty()) return;
  const int neededSize = computeBoneTextureSize(std::max(bones.size(), matrices.size()));
  if (!boneTexture || !boneTexture->floatData || boneTextureSize != neededSize) {
    computeBoneTexture();
  }
  if (boneMatrices.size() < bones.size() * 16u) {
    boneMatrices.assign(bones.size() * 16u, 0.0f);
  }
  const Matrix4 identity;
  const std::size_t count = matrices.size();
  for (std::size_t i = 0; i < count; i++) {
    Matrix4 m;
    if (alreadyMultipliedByInverse) {
      m.copy(matrices[i]);
    } else {
      const Matrix4& inv = i < boneInverses.size() ? boneInverses[i] : identity;
      m.multiplyMatrices(matrices[i], inv);
    }
    storeBoneMatrix(boneMatrices, boneTexture, i, m);
  }
  boneTexture->needsUpdate();
}

void Skeleton::blendProceduralBone(std::size_t boneIndex, const Matrix4& proceduralMatrix, double alpha, bool alreadyMultipliedByInverse) {
  const int neededSize = computeBoneTextureSize(std::max(bones.size(), boneIndex + 1u));
  if (!boneTexture || !boneTexture->floatData || boneTextureSize != neededSize) {
    computeBoneTexture();
  }
  if (boneMatrices.size() < (boneIndex + 1u) * 16u) {
    boneMatrices.resize(std::max(boneMatrices.size(), bones.size() * 16u), 0.0f);
    if (boneMatrices.size() < (boneIndex + 1u) * 16u) boneMatrices.resize((boneIndex + 1u) * 16u, 0.0f);
  }
  const double t = std::clamp(alpha, 0.0, 1.0);
  const Matrix4 identity;
  Matrix4 target;
  if (alreadyMultipliedByInverse) {
    target.copy(proceduralMatrix);
  } else {
    const Matrix4& inv = boneIndex < boneInverses.size() ? boneInverses[boneIndex] : identity;
    target.multiplyMatrices(proceduralMatrix, inv);
  }
  const Matrix4 current = computeCurrentBoneMatrix(*this, boneIndex);
  Matrix4 blended;
  for (int k = 0; k < 16; k++) {
    blended.elements[k] = current.elements[k] * (1.0 - t) + target.elements[k] * t;
  }
  storeBoneMatrix(boneMatrices, boneTexture, boneIndex, blended);
  boneTexture->needsUpdate();
}

// ---------------------------------------------------------------------------
// SkinnedMesh
// ---------------------------------------------------------------------------

SkinnedMesh::SkinnedMesh() : Mesh(ObjectType::SkinnedMesh, nullptr, nullptr) {}

SkinnedMesh::SkinnedMesh(GeometryPtr geo, MaterialPtr mat) : Mesh(ObjectType::SkinnedMesh, std::move(geo), std::move(mat)) {}

SkinnedMesh::SkinnedMesh(GeometryPtr geo, std::vector<MaterialPtr> mats) : Mesh(ObjectType::SkinnedMesh, std::move(geo), std::move(mats)) {}

void SkinnedMesh::bind(SkeletonPtr skel, const Matrix4* explicitBindMatrix) {
  if (explicitBindMatrix) {
    bindMatrix.copy(*explicitBindMatrix);
  } else {
    bindMatrix.copy(matrixWorld);
  }
  bindMatrixInverse.copy(bindMatrix);
  bindMatrixInverse.invert();
  skeleton = std::move(skel);
  if (skeleton) skeleton->computeBoneTexture();
}

void SkinnedMesh::normalizeSkinWeights() {
  if (!geometry) return;
  AttrPtr sw = geometry->getAttribute("skinWeight");
  if (!sw || sw->itemSize != 4) return;
  const std::size_t count = sw->count();
  for (std::size_t i = 0; i < count; i++) {
    const double x = sw->getX(i);
    const double y = sw->getY(i);
    const double z = sw->getZ(i);
    const double w = sw->getW(i);
    const double sum = x + y + z + w;
    if (sum > 1e-8) {
      sw->setXYZW(i, x / sum, y / sum, z / sum, w / sum);
    } else {
      sw->setXYZW(i, 1.0, 0.0, 0.0, 0.0);
    }
  }
  sw->needsUpdate();
}

// ---------------------------------------------------------------------------
// AnimationMixer
// ---------------------------------------------------------------------------

AnimationMixer::AnimationMixer(std::vector<ObjectPtr> nodes) { setNodes(std::move(nodes)); }

void AnimationMixer::setNodes(std::vector<ObjectPtr> nodes) {
  nodes_ = std::move(nodes);
  restPos_.resize(nodes_.size());
  restQuat_.resize(nodes_.size());
  restScale_.resize(nodes_.size());
  for (std::size_t i = 0; i < nodes_.size(); i++) {
    if (nodes_[i]) {
      restPos_[i] = nodes_[i]->position;
      restQuat_[i] = nodes_[i]->quaternion;
      restScale_[i] = nodes_[i]->scale;
    } else {
      restPos_[i] = Vector3(0, 0, 0);
      restQuat_[i] = Quaternion(0, 0, 0, 1);
      restScale_[i] = Vector3(1, 1, 1);
    }
  }
}

std::size_t AnimationMixer::addLayer(const AnimationClip& clip, double weight, bool loop) {
  Layer layer;
  layer.clip = clip;
  layer.clip.duration = effectiveClipDuration(clip);
  layer.weight = weight;
  layer.loop = loop;
  layer.playing = true;
  layer.time = 0.0;
  layer.speed = 1.0;
  layers_.push_back(std::move(layer));
  return layers_.size() - 1u;
}

void AnimationMixer::setLayerWeight(std::size_t layerIndex, double weight) {
  if (layerIndex < layers_.size()) layers_[layerIndex].weight = weight;
}

void AnimationMixer::setLayerTime(std::size_t layerIndex, double timeSec) {
  if (layerIndex < layers_.size()) layers_[layerIndex].time = timeSec;
}

void AnimationMixer::setLayerNodeMask(std::size_t layerIndex, std::vector<float> mask) {
  if (layerIndex < layers_.size()) layers_[layerIndex].nodeMask = std::move(mask);
}

void AnimationMixer::clearLayers() { layers_.clear(); }

void AnimationMixer::update(double dt) {
  // 1. Advance playing layers.
  for (Layer& layer : layers_) {
    if (!layer.playing) continue;
    layer.time += dt * layer.speed;
    const double dur = effectiveClipDuration(layer.clip);
    layer.clip.duration = dur;
    if (dur > 0.0) {
      if (layer.loop) {
        layer.time = std::fmod(layer.time, dur);
        if (layer.time < 0.0) layer.time += dur;
      } else {
        layer.time = std::clamp(layer.time, 0.0, dur);
      }
    }
  }
  if (nodes_.empty()) return;

  // 2. Blend active layers per node onto the bound nodes.
  for (std::size_t ni = 0; ni < nodes_.size(); ni++) {
    Object3D* node = nodes_[ni].get();
    Vector3 pos = restPos_[ni];
    Quaternion quat = restQuat_[ni];
    Vector3 scale = restScale_[ni];

    for (const Layer& layer : layers_) {
      if (!layer.playing) continue;
      const double layerW = std::clamp(layer.weight, 0.0, 1.0);
      if (layerW <= 0.0) continue;
      double maskW = 1.0;
      if (!layer.nodeMask.empty()) {
        maskW = ni < layer.nodeMask.size() ? std::clamp(static_cast<double>(layer.nodeMask[ni]), 0.0, 1.0) : 0.0;
      }
      const double eff = layerW * maskW;
      if (eff <= 0.0) continue;

      bool hasAny = false;
      Vector3 tPos = pos;
      Quaternion tQuat = quat;
      Vector3 tScale = scale;
      for (const AnimationTrack& tr : layer.clip.tracks) {
        if (!trackTargetsNode(tr, ni, node)) continue;
        if (evaluateTrack(tr, layer.time, tPos, tQuat, tScale)) hasAny = true;
      }
      if (hasAny) {
        pos.lerp(tPos, eff);
        quat.normalize();
        tQuat.normalize();
        quat.slerp(tQuat, eff);
        scale.lerp(tScale, eff);
      }
    }

    if (node) {
      node->position.copy(pos);
      node->quaternion.copy(quat);
      node->scale.copy(scale);
    }
  }
}

}  // namespace fs
