#!/usr/bin/env python3
"""Create an independent four-car setup on the ORIGINAL Sepang track (no static obstacles).

Copies Sepang_map.png/.yaml into the external simulator workspace and writes
config/sim_4cars_original.yaml. Does NOT modify the working five-obstacle
config/sim_4cars.yaml nor the existing one- or two-car simulator settings.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import re
import shutil

ROOT = Path(__file__).resolve().parents[1]
ORIGINAL_MAP = "Sepang_map"
OBSTACLE_CONFIG = "sim_4cars.yaml"
OUTPUT_CONFIG = "sim_4cars_original.yaml"

def main() -> None:
    parser = argparse.ArgumentParser(
        description="Configure four synchronized F1TENTH vehicles on original Sepang."
    )
    parser.add_argument("--workspace", type=Path, required=True,
                        help="External four-car simulator, e.g. ~/F1Tenth-4Cars")
    args = parser.parse_args()
    workspace = args.workspace.expanduser().resolve()
    pkg = workspace / "src" / "f1tenth_gym_ros"
    maps_dir = pkg / "maps"
    configs_dir = pkg / "config"
    base_config = configs_dir / OBSTACLE_CONFIG
    target_config = configs_dir / OUTPUT_CONFIG
    if not base_config.is_file():
        parser.error(f"Working four-car simulator config not found: {base_config}")
    sources = [ROOT / "maps" / f"{ORIGINAL_MAP}.{ext}" for ext in ("png", "yaml")]
    for src in sources:
        if not src.is_file():
            parser.error(f"Original Sepang map missing: {src}")
    text = base_config.read_text(encoding="utf-8")
    new_path = maps_dir / ORIGINAL_MAP
    replacements = {
        "map_path": f"'{new_path}'",
        "map_img_ext": "'.png'",
        "num_agent": "4",
    }
    for key, value in replacements.items():
        pattern = rf"(?m)^(\s*{re.escape(key)}\s*:)\s*[^\n]*$"
        if len(re.findall(pattern, text)) != 1:
            parser.error(f"Expected exactly one '{key}:' in {base_config}")
        text = re.sub(pattern, lambda m, v=value: m.group(1) + " " + v,
                      text, count=1)
    # Explicitly ensure four initial poses exist before writing a usable setup.
    for key in ("sx", "sy", "stheta", "sx1", "sy1", "stheta1",
                "sx2", "sy2", "stheta2", "sx3", "sy3", "stheta3"):
        if not re.search(rf"(?m)^\s*{key}\s*:", text):
            parser.error(f"Four-car initial pose key missing: {key}")
    maps_dir.mkdir(parents=True, exist_ok=True)
    for src in sources:
        shutil.copy2(src, maps_dir / src.name)
    if target_config.exists():
        shutil.copy2(target_config, str(target_config) + ".bak")
    target_config.write_text(text, encoding="utf-8")
    print("ORIGINAL SEPANG READY: 4 vehicles, no five static obstacles.")
    print(f"Map: {new_path}.png")
    print(f"Launch config: {target_config}")
    print(f"Five-obstacle config preserved: {base_config}")
    print("Keep the four-car lap timer and synchronized V3.9 start gate unchanged.")

if __name__ == "__main__":
    main()
