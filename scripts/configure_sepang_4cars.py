#!/usr/bin/env python3
"""Prepare a separate F1TENTH dev-humble four-car Sepang configuration.

Copies the five-obstacle map to the simulator and writes sim_4cars.yaml.
Does not overwrite the simulator's existing sim.yaml.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[1]
NAME = "Sepang_5obs_map"


def main() -> None:
    parser = argparse.ArgumentParser(description="Configure Sepang with four cars.")
    parser.add_argument("--workspace", required=True, type=Path,
                        help="Four-car ROS workspace (e.g. ~/F1Tenth-4Cars)")
    args = parser.parse_args()
    ws = args.workspace.expanduser().resolve()
    pkg = ws / "src" / "f1tenth_gym_ros"
    maps = pkg / "maps"
    config_dir = pkg / "config"
    if not config_dir.is_dir():
        parser.error(f"Simulator config folder does not exist: {config_dir}")
    for extension in (".png", ".yaml"):
        src = ROOT / "maps" / f"{NAME}{extension}"
        if not src.is_file():
            parser.error(f"Missing repository map file: {src}")
        maps.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, maps / src.name)
    config_path = config_dir / "sim_4cars.yaml"
    if config_path.exists():
        backup = config_path.with_name(config_path.name + ".bak")
        shutil.copy2(config_path, backup)
        print(f"Previous configuration backed up to: {backup}")
    config_path.write_text(
        f"map_path: '{maps / NAME}'\n"
        "map_img_ext: '.png'\n"
        "num_agent: 4\n"
        "sx: -14.14\nsy: -1.14\nstheta: 0.08\n"
        "sx1: -9.16\nsy1: -0.74\nstheta1: 0.08\n"
        "sx2: -4.18\nsy2: -0.34\nstheta2: 0.08\n"
        "sx3: 0.80\nsy3: 0.06\nstheta3: 0.08\n",
        encoding="utf-8",
    )
    print(f"Four-car simulator configuration: {config_path}")
    print("Verify all four starting poses on Sepang in RViz.")


if __name__ == "__main__":
    main()
