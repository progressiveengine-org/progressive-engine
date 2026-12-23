// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file skinning_test.cpp
 * @brief Unit and GPU verification tests for Skeleton, SkinnedMesh, AnimationMixer & glTF 2.0 skinning.
 */
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "engine/engine.h"
#include "engine/gltf.h"
#include "engine/renderer.h"
#include "engine/shaders.h"
#include "engine/skinning.h"
#include "platform/glhost.h"
#include "platform/json.h"

#if defined(FS_NATIVE_GL)
#include <GLES3/gl3.h>
#endif

using namespace fs;

namespace {

bool near(double a, double b, double eps = 1e-5) { return std::fabs(a - b) <= eps; }

void appendBytes(Bytes& dst, const void* src, size_t n) {
  const auto* p = static_cast<const uint8_t*>(src);
  dst.insert(dst.end(), p, p + n);
}

void appendU32(Bytes& dst, uint32_t v) {
  for (int i = 0; i < 4; i++) dst.push_back(static_cast<uint8_t>(v >> (8 * i)));
}

void testShaderVariantCompat() {
  ShaderParams base;
  base.type = MaterialType::Lambert;
  base.numDirLights = 1;
  ShaderParams skinned = base;
  skinned.skinning = true;

  // Backward compatibility: skinning=false must not inject skinning key suffix or USE_SKINNING.
  const std::string kBase = shaderKey(base);
  const std::string kSkin = shaderKey(skinned);
  assert(kBase != kSkin);
  assert(kBase.find("|s:") == std::string::npos);
  assert(kSkin.find("|s:1") != std::string::npos);

  std::string vsBase, fsBase, vsSkin, fsSkin;
  buildShader(base, vsBase, fsBase);
  buildShader(skinned, vsSkin, fsSkin);
  assert(vsBase.find("#define USE_SKINNING") == std::string::npos);
  assert(vsBase.find("in vec4 skinIndex;") == std::string::npos);
  assert(vsBase.find("in vec4 skinWeight;") == std::string::npos);
  assert(vsSkin.find("#define USE_SKINNING") != std::string::npos);
  assert(vsSkin.find("in vec4 skinIndex;") != std::string::npos);
  assert(vsSkin.find("in vec4 skinWeight;") != std::string::npos);

  // Custom attributes discovery must find skinIndex and skinWeight for custom VAO slots 9..10.
  const auto customs = customAttributes(vsSkin);
  bool foundIdx = false, foundWt = false;
  for (const std::string& c : customs) {
    if (c == "skinIndex") foundIdx = true;
    if (c == "skinWeight") foundWt = true;
  }
  assert(foundIdx && foundWt);

  std::string dvsBase, dfsBase, dvsSkin, dfsSkin;
  buildDepthShader(false, false, dvsBase, dfsBase);
  buildDepthShader(false, false, dvsSkin, dfsSkin, true);
  assert(dvsBase.find("USE_SKINNING") == std::string::npos);
  assert(dvsSkin.find("#define USE_SKINNING") != std::string::npos);
  assert(dvsSkin.find("in vec4 skinIndex;") != std::string::npos);
  assert(dvsSkin.find("in vec4 skinWeight;") != std::string::npos);
  assert(dvsSkin.find("boneTexture") != std::string::npos);
}

void testSkeletonAndProceduralBlend() {
  auto b0 = make<Object3D>();
  auto b1 = make<Object3D>();
  b0->position.set(0, 0, 0);
  b1->position.set(2, 0, 0);
  b0->add(b1);
  b0->updateMatrixWorld(true);

  auto skel = std::make_shared<Skeleton>(std::vector<ObjectPtr>{b0, b1});
  assert(skel->bones.size() == 2);
  assert(skel->boneInverses.size() == 2);
  assert(skel->boneTextureSize == 4);  // ceil(sqrt(2 * 4)) = 3 -> rounded up to multiple of 4 = 4
  assert(skel->boneTexture && skel->boneTexture->width == 4 && skel->boneTexture->height == 4);
  assert(skel->boneTexture->format == PixelFormat::RGBA && skel->boneTexture->type == PixelType::Float);
  assert(skel->boneTexture->magFilter == Filter::Nearest && skel->boneTexture->minFilter == Filter::Nearest);
  assert(skel->boneTexture->wrapS == Wrapping::ClampToEdge && skel->boneTexture->wrapT == Wrapping::ClampToEdge);
  assert(!skel->boneTexture->flipY);

  // At rest pose: world * inv = identity for both bones.
  assert(skel->boneMatrices.size() == 2 * 16);
  for (int i = 0; i < 16; i++) {
    const float expected = (i % 5 == 0) ? 1.0f : 0.0f;
    assert(near(skel->boneMatrices[static_cast<size_t>(i)], expected, 1e-6));
    assert(near(skel->boneMatrices[16 + static_cast<size_t>(i)], expected, 1e-6));
    assert(near((*skel->boneTexture->floatData)[static_cast<size_t>(i)], expected, 1e-6));
    assert(near((*skel->boneTexture->floatData)[16 + static_cast<size_t>(i)], expected, 1e-6));
  }

  // Move b1 to x = 3: its skin matrix (world * invBind) becomes translation (+1, 0, 0).
  b1->position.set(3, 0, 0);
  b0->updateMatrixWorld(true);
  const uint32_t verBefore = skel->boneTexture->version;
  skel->update();
  assert(skel->boneTexture->version == verBefore + 1);
  assert(near(skel->boneMatrices[12], 0.0));
  assert(near(skel->boneMatrices[16 + 12], 1.0, 1e-6));  // translation x in column 3
  assert(near((*skel->boneTexture->floatData)[16 + 12], 1.0f, 1e-6));

  // Procedural bone matrices: world translation (0, 0, 5) for bone 0, (2, 0, 7) for bone 1.
  Matrix4 w0, w1;
  w0.makeTranslation(0, 0, 5);
  w1.makeTranslation(2, 0, 7);
  skel->setProceduralBoneMatrices({w0, w1}, false);
  // bone0: w0 * inv0 = T(0,0,5) -> translation z = 5
  assert(near(skel->boneMatrices[14], 5.0, 1e-5));
  // bone1: w1 * T(-2,0,0) = T(0,0,7) -> translation x = 0, z = 7
  assert(near(skel->boneMatrices[16 + 12], 0.0, 1e-5));
  assert(near(skel->boneMatrices[16 + 14], 7.0, 1e-5));
  assert(near((*skel->boneTexture->floatData)[16 + 14], 7.0f, 1e-5));

  // Blend bone 1 halfway (alpha = 0.5) toward alreadyMultipliedByInverse T(4, 0, 0).
  Matrix4 procIdentitySpace;
  procIdentitySpace.makeTranslation(4, 0, 0);
  skel->blendProceduralBone(1, procIdentitySpace, 0.5, true);
  // Expected: 0.5 * T(0,0,7) + 0.5 * T(4,0,0) = T(2, 0, 3.5)
  assert(near(skel->boneMatrices[16 + 12], 2.0, 1e-5));
  assert(near(skel->boneMatrices[16 + 14], 3.5, 1e-5));
  assert(near((*skel->boneTexture->floatData)[16 + 12], 2.0f, 1e-5));
  assert(near((*skel->boneTexture->floatData)[16 + 14], 3.5f, 1e-5));
}

void testAnimationMixerLayeredMasking() {
  auto lower = make<Object3D>();
  auto upper = make<Object3D>();
  lower->name = "lower";
  upper->name = "upper";
  lower->position.set(0, 0, 0);
  upper->position.set(0, 1, 0);

  std::vector<ObjectPtr> nodes = {lower, upper};
  AnimationMixer mixer(nodes);

  // Clip 1: lower translation 0->(4,0,0) and upper rotation 0->90 deg around Y.
  AnimationClip clip1;
  clip1.name = "locomotion";
  clip1.duration = 1.0;

  AnimationTrack tLowerTrans;
  tLowerTrans.targetNodeIndex = 0;
  tLowerTrans.path = AnimPath::Translation;
  tLowerTrans.interpolation = AnimInterpolation::Linear;
  tLowerTrans.times = {0.0f, 1.0f};
  tLowerTrans.values = {0, 0, 0, 4, 0, 0};
  clip1.tracks.push_back(tLowerTrans);

  AnimationTrack tUpperRot;
  tUpperRot.targetNodeIndex = 1;
  tUpperRot.path = AnimPath::Rotation;
  tUpperRot.interpolation = AnimInterpolation::Linear;
  tUpperRot.times = {0.0f, 1.0f};
  tUpperRot.values = {0, 0, 0, 1, 0, static_cast<float>(std::sin(PI / 4.0)), 0, static_cast<float>(std::cos(PI / 4.0))};
  clip1.tracks.push_back(tUpperRot);

  // Clip 2: upper translation 0->(0, 0, 2), masked to upper node only (weight 0.5).
  AnimationClip clip2;
  clip2.name = "upperAim";
  clip2.duration = 1.0;
  AnimationTrack tUpperTrans;
  tUpperTrans.targetNodeIndex = 1;
  tUpperTrans.path = AnimPath::Translation;
  tUpperTrans.interpolation = AnimInterpolation::Step;
  tUpperTrans.times = {0.0f, 0.5f, 1.0f};
  tUpperTrans.values = {0, 1, 0, 0, 1, 2, 0, 1, 4};
  clip2.tracks.push_back(tUpperTrans);

  const size_t layer1 = mixer.addLayer(clip1, 1.0, false);
  const size_t layer2 = mixer.addLayer(clip2, 0.5, false);
  mixer.setLayerNodeMask(layer2, {0.0f, 1.0f});  // mask: lower=0, upper=1
  assert(layer1 == 0 && layer2 == 1 && mixer.layerCount() == 2);

  // Advance to t = 0.75s (three 0.25 steps).
  mixer.update(0.25);
  mixer.update(0.25);
  mixer.update(0.25);

  // lower: translation = (3, 0, 0); clip2 masked out so no z translation.
  assert(near(lower->position.x, 3.0, 1e-5));
  assert(near(lower->position.z, 0.0, 1e-5));

  // upper: clip1 Slerp gives rotation 67.5 deg about Y (half-angle 33.75 deg = 3*PI/16);
  // clip1 translation = rest (0,1,0), clip2 Step at t=0.75 gives (0,1,2), blended with weight 0.5 -> (0, 1, 1).
  const double expectAngleHalf = (3.0 * PI / 8.0) * 0.5;
  assert(near(upper->quaternion.y, std::sin(expectAngleHalf), 1e-5));
  assert(near(upper->quaternion.w, std::cos(expectAngleHalf), 1e-5));
  assert(near(upper->position.y, 1.0, 1e-5));
  assert(near(upper->position.z, 1.0, 1e-5));

  // Verify quaternion angle after seeking clip1 to t=0.5 (45 deg full -> PI/8 half-angle).
  mixer.setLayerTime(0, 0.5);
  mixer.setLayerWeight(1, 0.0);
  mixer.update(0.0);
  assert(near(upper->quaternion.y, std::sin(PI / 8.0), 1e-5));
  assert(near(upper->quaternion.w, std::cos(PI / 8.0), 1e-5));
}

/** Builds a valid in-memory skinned GLB with 2 joints, JOINTS_0/WEIGHTS_0, inverseBindMatrices and animation. */
Bytes buildSkinnedGlb() {
  // 4 vertices of a horizontal bar along +X from x=0 to x=1 (thickness in Y [-0.12, 0.12]).
  const float positions[4 * 3] = {
      0.0f, -0.12f, 0.0f,
      1.0f, -0.12f, 0.0f,
      1.0f,  0.12f, 0.0f,
      0.0f,  0.12f, 0.0f,
  };
  const float normals[4 * 3] = {
      0.0f, 0.0f, 1.0f,
      0.0f, 0.0f, 1.0f,
      0.0f, 0.0f, 1.0f,
      0.0f, 0.0f, 1.0f,
  };
  // JOINTS_0 as UNSIGNED_SHORT VEC4: left verts (0,0,0,0), right verts (1,0,0,0).
  const uint16_t joints[4 * 4] = {
      0, 0, 0, 0,
      1, 0, 0, 0,
      1, 0, 0, 0,
      0, 0, 0, 0,
  };
  // WEIGHTS_0 as FLOAT VEC4: full weight on primary joint.
  const float weights[4 * 4] = {
      1.0f, 0.0f, 0.0f, 0.0f,
      1.0f, 0.0f, 0.0f, 0.0f,
      1.0f, 0.0f, 0.0f, 0.0f,
      1.0f, 0.0f, 0.0f, 0.0f,
  };
  const uint16_t indices[6] = {0, 1, 2, 0, 2, 3};
  // Inverse bind matrices: joint 0 at origin -> I; joint 1 at (0.5, 0, 0) -> T(-0.5, 0, 0).
  const float ibm[2 * 16] = {
      1, 0, 0, 0,
      0, 1, 0, 0,
      0, 0, 1, 0,
      0, 0, 0, 1,
      1, 0, 0, 0,
      0, 1, 0, 0,
      0, 0, 1, 0,
      -0.5f, 0, 0, 1,
  };
  const float animTimes[2] = {0.0f, 1.0f};
  const float s45 = static_cast<float>(std::sin(PI / 4.0));
  const float c45 = static_cast<float>(std::cos(PI / 4.0));
  const float animRots[2 * 4] = {
      0.0f, 0.0f, 0.0f, 1.0f,
      0.0f, 0.0f, s45,  c45,
  };

  Bytes bin;
  auto addView = [&](const void* data, size_t len, int target = 0) -> int {
    while (bin.size() % 4) bin.push_back(0);
    const size_t off = bin.size();
    appendBytes(bin, data, len);
    return static_cast<int>(off);
  };

  const size_t posOff = addView(positions, sizeof positions, 34962);
  const size_t norOff = addView(normals, sizeof normals, 34962);
  const size_t jntOff = addView(joints, sizeof joints, 34962);
  const size_t wgtOff = addView(weights, sizeof weights, 34962);
  const size_t idxOff = addView(indices, sizeof indices, 34963);
  const size_t ibmOff = addView(ibm, sizeof ibm);
  const size_t timeOff = addView(animTimes, sizeof animTimes);
  const size_t rotOff = addView(animRots, sizeof animRots);
  while (bin.size() % 4) bin.push_back(0);

  auto viewObj = [&](size_t off, size_t len, int target) -> Json {
    Json bv = Json::makeObject();
    bv.set("buffer", Json(0));
    bv.set("byteOffset", Json(static_cast<double>(off)));
    bv.set("byteLength", Json(static_cast<double>(len)));
    if (target) bv.set("target", Json(target));
    return bv;
  };
  auto accObj = [&](int bv, int compType, int count, const char* type, bool norm = false) -> Json {
    Json a = Json::makeObject();
    a.set("bufferView", Json(bv));
    a.set("componentType", Json(compType));
    a.set("count", Json(count));
    a.set("type", Json(type));
    if (norm) a.set("normalized", Json(true));
    return a;
  };

  Json bufferViews = Json::makeArray();
  bufferViews.push(viewObj(posOff, sizeof positions, 34962));
  bufferViews.push(viewObj(norOff, sizeof normals, 34962));
  bufferViews.push(viewObj(jntOff, sizeof joints, 34962));
  bufferViews.push(viewObj(wgtOff, sizeof weights, 34962));
  bufferViews.push(viewObj(idxOff, sizeof indices, 34963));
  bufferViews.push(viewObj(ibmOff, sizeof ibm, 0));
  bufferViews.push(viewObj(timeOff, sizeof animTimes, 0));
  bufferViews.push(viewObj(rotOff, sizeof animRots, 0));

  Json accessors = Json::makeArray();
  accessors.push(accObj(0, 5126, 4, "VEC3"));        // 0 POSITION
  accessors.push(accObj(1, 5126, 4, "VEC3"));        // 1 NORMAL
  accessors.push(accObj(2, 5123, 4, "VEC4"));        // 2 JOINTS_0 (U16)
  accessors.push(accObj(3, 5126, 4, "VEC4"));        // 3 WEIGHTS_0 (F32)
  accessors.push(accObj(4, 5123, 6, "SCALAR"));      // 4 indices
  accessors.push(accObj(5, 5126, 2, "MAT4"));        // 5 inverseBindMatrices
  accessors.push(accObj(6, 5126, 2, "SCALAR", true));  // 6 anim times
  accessors.push(accObj(7, 5126, 2, "VEC4"));        // 7 anim rotation output

  Json prim = Json::makeObject();
  Json attrs = Json::makeObject();
  attrs.set("POSITION", Json(0));
  attrs.set("NORMAL", Json(1));
  attrs.set("JOINTS_0", Json(2));
  attrs.set("WEIGHTS_0", Json(3));
  prim.set("attributes", std::move(attrs));
  prim.set("indices", Json(4));
  prim.set("mode", Json(4));
  Json prims = Json::makeArray();
  prims.push(std::move(prim));
  Json mesh0 = Json::makeObject();
  mesh0.set("name", Json("BarMesh"));
  mesh0.set("primitives", std::move(prims));
  Json meshes = Json::makeArray();
  meshes.push(std::move(mesh0));

  // Nodes: 0=Root (children 1,2,3), 1=Joint0 (child 2), 2=Joint1 (translation [0.5,0,0]), 3=BarNode (mesh 0, skin 0)
  Json j1 = Json::makeObject();
  j1.set("name", Json("Joint0"));
  Json jc = Json::makeArray();
  jc.push(Json(2));
  j1.set("children", std::move(jc));

  Json j2 = Json::makeObject();
  j2.set("name", Json("Joint1"));
  Json jt = Json::makeArray();
  jt.push(Json(0.5));
  jt.push(Json(0.0));
  jt.push(Json(0.0));
  j2.set("translation", std::move(jt));

  Json n3 = Json::makeObject();
  n3.set("name", Json("BarNode"));
  n3.set("mesh", Json(0));
  n3.set("skin", Json(0));

  Json rootChildren = Json::makeArray();
  rootChildren.push(Json(1));
  rootChildren.push(Json(3));
  Json n0 = Json::makeObject();
  n0.set("name", Json("Root"));
  n0.set("children", std::move(rootChildren));

  Json nodes = Json::makeArray();
  nodes.push(std::move(n0));
  nodes.push(std::move(j1));
  nodes.push(std::move(j2));
  nodes.push(std::move(n3));

  Json jointsArr = Json::makeArray();
  jointsArr.push(Json(1));
  jointsArr.push(Json(2));
  Json skin0 = Json::makeObject();
  skin0.set("name", Json("ArmSkin"));
  skin0.set("joints", std::move(jointsArr));
  skin0.set("inverseBindMatrices", Json(5));
  Json skins = Json::makeArray();
  skins.push(std::move(skin0));

  Json target = Json::makeObject();
  target.set("node", Json(2));
  target.set("path", Json("rotation"));
  Json channel = Json::makeObject();
  channel.set("sampler", Json(0));
  channel.set("target", std::move(target));
  Json channels = Json::makeArray();
  channels.push(std::move(channel));

  Json sampler = Json::makeObject();
  sampler.set("input", Json(6));
  sampler.set("output", Json(7));
  sampler.set("interpolation", Json("LINEAR"));
  Json samplers = Json::makeArray();
  samplers.push(std::move(sampler));

  Json anim0 = Json::makeObject();
  anim0.set("name", Json("BendArm"));
  anim0.set("channels", std::move(channels));
  anim0.set("samplers", std::move(samplers));
  Json animations = Json::makeArray();
  animations.push(std::move(anim0));

  Json sceneNodes = Json::makeArray();
  sceneNodes.push(Json(0));
  Json scene0 = Json::makeObject();
  scene0.set("nodes", std::move(sceneNodes));
  Json scenes = Json::makeArray();
  scenes.push(std::move(scene0));

  Json asset = Json::makeObject();
  asset.set("version", Json("2.0"));
  asset.set("generator", Json("skinning_test"));

  Json buffers = Json::makeArray();
  Json buf0 = Json::makeObject();
  buf0.set("byteLength", Json(static_cast<double>(bin.size())));
  buffers.push(std::move(buf0));

  Json doc = Json::makeObject();
  doc.set("asset", std::move(asset));
  doc.set("scene", Json(0));
  doc.set("scenes", std::move(scenes));
  doc.set("nodes", std::move(nodes));
  doc.set("meshes", std::move(meshes));
  doc.set("skins", std::move(skins));
  doc.set("animations", std::move(animations));
  doc.set("accessors", std::move(accessors));
  doc.set("bufferViews", std::move(bufferViews));
  doc.set("buffers", std::move(buffers));

  std::string text = doc.stringify();
  while (text.size() % 4) text.push_back(' ');

  Bytes glb;
  const char magic[4] = {'g', 'l', 'T', 'F'};
  appendBytes(glb, magic, 4);
  appendU32(glb, 2u);
  const uint32_t totalLen = static_cast<uint32_t>(12 + 8 + text.size() + 8 + bin.size());
  appendU32(glb, totalLen);
  appendU32(glb, static_cast<uint32_t>(text.size()));
  appendU32(glb, 0x4E4F534Au);
  appendBytes(glb, text.data(), text.size());
  appendU32(glb, static_cast<uint32_t>(bin.size()));
  appendU32(glb, 0x004E4942u);
  appendBytes(glb, bin.data(), bin.size());
  return glb;
}

void testGltfSkinningRoundTrip() {
  const Bytes glb = buildSkinnedGlb();
  gltf::HierarchyModel hm;
  std::string why;
  const bool ok = gltf::parseGlbHierarchy(glb, hm, &why);
  if (!ok) std::printf("parseGlbHierarchy failed: %s\n", why.c_str());
  assert(ok);
  assert(hm.meshes.size() == 1 && hm.meshes[0].prims.size() == 1);
  assert(hm.meshes[0].prims[0].skinIndex.size() == 4 * 4);
  assert(hm.meshes[0].prims[0].skinWeight.size() == 4 * 4);
  assert(near(hm.meshes[0].prims[0].skinIndex[4], 1.0));       // vertex 1 joint 0 = 1
  assert(near(hm.meshes[0].prims[0].skinWeight[0], 1.0));      // vertex 0 weight 0 = 1
  assert(hm.skins.size() == 1 && hm.skins[0].joints.size() == 2);
  assert(hm.skins[0].inverseBindMatrices.size() == 2);
  assert(near(hm.skins[0].inverseBindMatrices[1].elements[12], -0.5));
  assert(hm.animations.size() == 1 && hm.animations[0].tracks.size() == 1);
  assert(hm.animations[0].duration == 1.0);

  gltf::BuiltHierarchy built = gltf::buildHierarchy(hm);
  assert(built.root != nullptr);
  assert(built.skeletons.size() == 1 && built.skeletons[0] != nullptr);
  assert(built.skeletons[0]->bones.size() == 2);
  assert(built.skinnedMeshes.size() == 1 && built.skinnedMeshes[0] != nullptr);
  assert(built.animations.size() == 1);

  SkinnedMeshPtr sm = built.skinnedMeshes[0];
  assert(sm->type == ObjectType::SkinnedMesh && sm->isSkinnedMesh() && sm->isMesh());
  assert(sm->skeleton == built.skeletons[0]);
  assert(sm->geometry->hasAttribute("skinIndex") && sm->geometry->hasAttribute("skinWeight"));

  // Advance AnimationMixer to t=1.0 (90 deg around Z on Joint1).
  std::vector<ObjectPtr> allNodes;
  built.root->traverse([&](Object3D& o) { allNodes.push_back(o.as<Object3D>()); });
  AnimationMixer mixer(allNodes);
  mixer.addLayer(built.animations[0], 1.0, false);
  mixer.update(1.0);
  built.root->updateMatrixWorld(true);

  const ObjectPtr joint1 = built.skeletons[0]->bones[1];
  assert(near(joint1->quaternion.z, std::sin(PI / 4.0), 1e-5));
  assert(near(joint1->quaternion.w, std::cos(PI / 4.0), 1e-5));

  built.skeletons[0]->update();
  // Joint1 world = T(0.5,0,0) * RotZ(90 deg); skin matrix = world * T(-0.5,0,0)
  // Maps (1,0,0) -> invBind (0.5,0,0) -> RotZ (0,0.5,0) -> world (0.5,0.5,0).
  Matrix4 skinMat;
  const float* bm = built.skeletons[0]->boneMatrices.data() + 16;
  for (int k = 0; k < 16; k++) skinMat.elements[k] = static_cast<double>(bm[k]);
  Vector3 v(1, 0, 0);
  v.applyMatrix4(skinMat);
  assert(near(v.x, 0.5, 1e-5));
  assert(near(v.y, 0.5, 1e-5));
}

#if defined(FS_NATIVE_GL)
void testGpuSkinningDeformation() {
  if (!plat::gl::createContext("skinning_test", 128, 128)) {
    std::printf("SKINNING_GPU: skipped (no native OpenGL ES 3 context)\n");
    return;
  }
  Renderer renderer;
  if (!renderer.init()) {
    std::printf("SKINNING_GPU: skipped (Renderer::init failed)\n");
    return;
  }
  renderer.setSize(128, 128);
  renderer.autoClear = true;

  // Build a 2-bone bar directly in world space: joint 0 at origin, joint 1 at (0.5, 0, 0).
  auto b0 = make<Object3D>();
  auto b1 = make<Object3D>();
  b0->position.set(0, 0, 0);
  b1->position.set(0.5, 0, 0);
  b0->add(b1);
  b0->updateMatrixWorld(true);

  auto skel = std::make_shared<Skeleton>(std::vector<ObjectPtr>{b0, b1});

  auto geo = make<BufferGeometry>();
  // Bar spanning x in [-0.25, 0.75], y in [-0.08, 0.08], centered around x=0.25 for camera view.
  // Shift bar so joint 0 is at x=-0.25 and joint 1 at x=0.25 to frame nicely around origin.
  // Simpler: keep vertices at x in [0, 1] and camera looking at (0.5, 0.25, 0).
  geo->setAttribute("position", attr(std::vector<float>{
      0.0f, -0.12f, 0.0f,
      1.0f, -0.12f, 0.0f,
      1.0f,  0.12f, 0.0f,
      0.0f,  0.12f, 0.0f,
  }, 3));
  geo->setAttribute("normal", attr(std::vector<float>{
      0.0f, 0.0f, 1.0f,
      0.0f, 0.0f, 1.0f,
      0.0f, 0.0f, 1.0f,
      0.0f, 0.0f, 1.0f,
  }, 3));
  geo->setAttribute("skinIndex", attr(std::vector<float>{
      0.0f, 0.0f, 0.0f, 0.0f,
      1.0f, 0.0f, 0.0f, 0.0f,
      1.0f, 0.0f, 0.0f, 0.0f,
      0.0f, 0.0f, 0.0f, 0.0f,
  }, 4));
  geo->setAttribute("skinWeight", attr(std::vector<float>{
      1.0f, 0.0f, 0.0f, 0.0f,
      1.0f, 0.0f, 0.0f, 0.0f,
      1.0f, 0.0f, 0.0f, 0.0f,
      1.0f, 0.0f, 0.0f, 0.0f,
  }, 4));
  geo->setIndex(std::vector<uint32_t>{0, 1, 2, 0, 2, 3});
  geo->computeBoundingSphere();

  auto sm = make<SkinnedMesh>(geo, basic({.color = Color(1, 1, 1), .fog = false}));
  sm->frustumCulled = false;
  sm->bind(skel);

  auto scene = make<Scene>();
  scene->add(sm);

  auto cam = perspectiveCamera(60.0, 1.0, 0.1, 100.0);
  cam->position.set(0.5, 0.25, 2.5);
  cam->lookAt(0.5, 0.25, 0.0);
  cam->updateMatrixWorld();
  renderer.setClearColor(Color(0, 0, 0), 1.0);

  std::vector<uint8_t> pixelsRest(128 * 128 * 4, 0);
  std::vector<uint8_t> pixelsBent(128 * 128 * 4, 0);

  // Pass 1: rest pose (bone0=I, bone1=T(0.5,0,0)).
  Matrix4 w0, w1Rest;
  w0.identity();
  w1Rest.makeTranslation(0.5, 0, 0);
  skel->setProceduralBoneMatrices({w0, w1Rest}, false);
  renderer.render(*scene, *cam);
  renderer.readPixels(0, 0, 128, 128, pixelsRest.data());

  // Pass 2: bend joint 1 by +90 deg around Z.
  Matrix4 w1Bent;
  Matrix4 rotZ;
  rotZ.makeRotationZ(PI / 2.0);
  w1Bent.makeTranslation(0.5, 0, 0);
  w1Bent.multiply(rotZ);
  skel->setProceduralBoneMatrices({w0, w1Bent}, false);
  renderer.render(*scene, *cam);
  renderer.readPixels(0, 0, 128, 128, pixelsBent.data());

  int restLit = 0, bentLit = 0, diffPixels = 0;
  double restMaxY = 0.0, bentMaxY = 0.0;
  for (int y = 0; y < 128; y++) {
    for (int x = 0; x < 128; x++) {
      const size_t idx = (static_cast<size_t>(y) * 128u + static_cast<size_t>(x)) * 4u;
      const int rA = pixelsRest[idx], gA = pixelsRest[idx + 1], bA = pixelsRest[idx + 2];
      const int rB = pixelsBent[idx], gB = pixelsBent[idx + 1], bB = pixelsBent[idx + 2];
      if (rA + gA + bA > 60) {
        restLit++;
        restMaxY = std::max(restMaxY, static_cast<double>(y));
      }
      if (rB + gB + bB > 60) {
        bentLit++;
        bentMaxY = std::max(bentMaxY, static_cast<double>(y));
      }
      if (std::abs(rA - rB) + std::abs(gA - gB) + std::abs(bA - bB) > 60) diffPixels++;
    }
  }
  std::printf("SKINNING_GPU: restLit=%d bentLit=%d diffPixels=%d restMaxY=%.0f bentMaxY=%.0f\n",
              restLit, bentLit, diffPixels, restMaxY, bentMaxY);
  assert(restLit > 100);
  assert(bentLit > 100);
  assert(diffPixels > 200);
  assert(bentMaxY > restMaxY + 10.0);
}
#endif

}  // namespace

int main() {
  testShaderVariantCompat();
  testSkeletonAndProceduralBlend();
  testAnimationMixerLayeredMasking();
  testGltfSkinningRoundTrip();
#if defined(FS_NATIVE_GL)
  testGpuSkinningDeformation();
#else
  std::printf("SKINNING_GPU: skipped (built without FS_NATIVE_GL)\n");
#endif
  std::printf("skinning_test: all checks passed\n");
  return 0;
}
