#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-only
# Downloads compact CC0 1K kitchen assets (3D glTF models, PBR textures, and studio HDRI)
# from Poly Haven (https://polyhaven.com, CC0 1.0) into demos/kitchen_fluids/assets/ (~11 MB total).
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ASSET_DIR="${ROOT_DIR}/demos/kitchen_fluids/assets"

python3 - "${ASSET_DIR}" <<'PY'
import json
import os
import sys
import urllib.request
from pathlib import Path

asset_dir = Path(sys.argv[1])
headers = {"User-Agent": "progressive-engine-kitchen-demo/1.0"}

def fetch_json(url: str) -> dict:
    req = urllib.request.Request(url, headers=headers)
    with urllib.request.urlopen(req, timeout=20) as r:
        return json.loads(r.read())

def download(url: str, dst: Path) -> None:
    if dst.is_file() and dst.stat().st_size > 0:
        return
    dst.parent.mkdir(parents=True, exist_ok=True)
    print(f"[fetch] {dst.relative_to(asset_dir)} <- {url}")
    req = urllib.request.Request(url, headers=headers)
    with urllib.request.urlopen(req, timeout=30) as r, open(dst, "wb") as f:
        f.write(r.read())

# 1. HDRI
hdri_info = fetch_json("https://api.polyhaven.com/files/brown_photostudio_02")
download(hdri_info["hdri"]["1k"]["hdr"]["url"], asset_dir / "hdri/brown_photostudio_02_1k.hdr")

# 2. PBR Textures (1K jpg)
for tex_id in ("kitchen_wood", "interior_tiles"):
    info = fetch_json(f"https://api.polyhaven.com/files/{tex_id}")
    for chan, suffix in (("Diffuse", "diff"), ("Rough", "rough"), ("nor_gl", "nor_gl")):
        node = info.get(chan, {}).get("1k", {}).get("jpg")
        if node and "url" in node:
            download(node["url"], asset_dir / f"textures/{tex_id}_{suffix}_1k.jpg")

# 3. 3D glTF 1K Models (exact manifest includes from Poly Haven API)
for model_id in ("food_apple_01", "food_lime_01", "wooden_cutting_board", "jug_01", "ceramic_vase_01"):
    info = fetch_json(f"https://api.polyhaven.com/files/{model_id}")
    g = info["gltf"]["1k"]["gltf"]
    model_dir = asset_dir / "models" / model_id
    download(g["url"], model_dir / f"{model_id}_1k.gltf")
    for rel_path, inc in g.get("include", {}).items():
        download(inc["url"], model_dir / rel_path)

total_bytes = sum(p.stat().st_size for p in asset_dir.rglob("*") if p.is_file())
print(f"Poly Haven CC0 kitchen assets ready in {asset_dir} ({total_bytes / (1024*1024):.2f} MB).")
PY
