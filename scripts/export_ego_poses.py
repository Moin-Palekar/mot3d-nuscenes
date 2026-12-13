#!/usr/bin/env python3
"""Export the ego car's pose at every keyframe of one nuScenes scene.

The ROS detection player reads this file and publishes where the ego car is,
so a 3D viewer can follow it. Each pose comes from the keyframe's LIDAR_TOP
sweep, the same one scripts/plot_bev.py uses.

Output: a JSON object mapping sample_token to
  {"translation": [x, y, z], "rotation": [w, x, y, z]}
in nuScenes global coordinates.

Usage:
  scripts/export_ego_poses.py --scene scene-0103 [--out data/ego_poses/scene-0103.json]
"""
import argparse
import json
import os

from nuscenes import NuScenes


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scene", default="scene-0103")
    parser.add_argument("--out", help="default: <dataroot>/ego_poses/<scene>.json")
    parser.add_argument("--dataroot", default="data")
    parser.add_argument("--version", default="v1.0-trainval")
    args = parser.parse_args()
    out = args.out or os.path.join(args.dataroot, "ego_poses", f"{args.scene}.json")

    nusc = NuScenes(version=args.version, dataroot=args.dataroot, verbose=False)
    scene = next((s for s in nusc.scene if s["name"] == args.scene), None)
    if scene is None:
        raise SystemExit(f"scene {args.scene} not found")

    poses = {}
    token = scene["first_sample_token"]
    while token:
        sample = nusc.get("sample", token)
        lidar = nusc.get("sample_data", sample["data"]["LIDAR_TOP"])
        pose = nusc.get("ego_pose", lidar["ego_pose_token"])
        poses[token] = {"translation": pose["translation"], "rotation": pose["rotation"]}
        token = sample["next"]

    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as f:
        json.dump(poses, f, indent=1)
    print(f"{len(poses)} poses -> {out}")


if __name__ == "__main__":
    main()
