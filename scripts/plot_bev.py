#!/usr/bin/env python3
"""Draw bird's-eye-view (BEV) frames of one scene and stitch them into a GIF.

Each frame shows the area around the ego car, seen from above:
  green  = tracked box matched to a real object (label = track ID)
  red    = real object with no tracked box near it (missed)
  orange = tracked box with no real object near it (invented)
A tracked box and a real object match when they have the same class and their
centres are less than 2 m apart, the same rule the nuScenes scorer uses.

Usage:
  scripts/plot_bev.py <submission.json> <output_dir> [--scene scene-0103]
"""
import argparse
import json
import math
import os

import matplotlib

matplotlib.use("Agg")  # draw to files, no window
import matplotlib.pyplot as plt
from matplotlib.patches import Patch, Polygon
from nuscenes import NuScenes
from nuscenes.eval.tracking.utils import category_to_tracking_name
from PIL import Image

MATCH_DISTANCE = 2.0  # m
GREEN, RED, ORANGE = "#2e9e44", "#d62728", "#ff9f1c"


def yaw_from_quaternion(q):
    """Heading angle (rad) from a nuScenes [w, x, y, z] rotation."""
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def footprint(xy, size, yaw):
    """Four corners of a box seen from above. size is [width, length, height]."""
    half_w, half_l = size[0] / 2.0, size[1] / 2.0
    c, s = math.cos(yaw), math.sin(yaw)
    corners = []
    for along, across in ((half_l, half_w), (half_l, -half_w),
                          (-half_l, -half_w), (-half_l, half_w)):
        corners.append((xy[0] + along * c - across * s,
                        xy[1] + along * s + across * c))
    return corners


def match(tracks, truths):
    """Greedy closest-first matching. Returns (matched track idx, matched truth idx)."""
    pairs = []
    for i, track in enumerate(tracks):
        for j, truth in enumerate(truths):
            if track["cls"] != truth["cls"]:
                continue
            distance = math.dist(track["xy"], truth["xy"])
            if distance < MATCH_DISTANCE:
                pairs.append((distance, i, j))
    pairs.sort()
    matched_tracks, matched_truths = set(), set()
    for _, i, j in pairs:
        if i in matched_tracks or j in matched_truths:
            continue
        matched_tracks.add(i)
        matched_truths.add(j)
    return matched_tracks, matched_truths


def to_view(xy, yaw, ego_xy, ego_yaw):
    """World position and heading -> picture coordinates with the ego car at
    (0, 0) pointing up: x = metres to the right, y = metres ahead."""
    dx, dy = xy[0] - ego_xy[0], xy[1] - ego_xy[1]
    c, s = math.cos(ego_yaw), math.sin(ego_yaw)
    ahead = c * dx + s * dy
    left = -s * dx + c * dy
    # Heading measured from the picture's x axis: "straight ahead" points up (+90 deg).
    return (-left, ahead), yaw - ego_yaw + math.pi / 2.0


def in_view(xy, view_range):
    return abs(xy[0]) <= view_range and abs(xy[1]) <= view_range


def load_truths(nusc, sample, ego_xy, ego_yaw, view_range):
    truths = []
    for token in sample["anns"]:
        ann = nusc.get("sample_annotation", token)
        cls = category_to_tracking_name(ann["category_name"])
        if cls is None or ann["num_lidar_pts"] + ann["num_radar_pts"] == 0:
            continue
        xy, yaw = to_view(ann["translation"][:2], yaw_from_quaternion(ann["rotation"]),
                          ego_xy, ego_yaw)
        if not in_view(xy, view_range):
            continue
        truths.append({"cls": cls, "xy": xy, "size": ann["size"], "yaw": yaw})
    return truths


def load_tracks(boxes, ego_xy, ego_yaw, view_range, min_score, short_ids):
    tracks = []
    for box in boxes:
        if box["tracking_score"] < min_score:
            continue
        xy, yaw = to_view(box["translation"][:2], yaw_from_quaternion(box["rotation"]),
                          ego_xy, ego_yaw)
        if not in_view(xy, view_range):
            continue
        # Short label: 1, 2, 3, ... in order of first appearance in this scene.
        label = short_ids.setdefault(box["tracking_id"], str(len(short_ids) + 1))
        tracks.append({"cls": box["tracking_name"], "xy": xy, "size": box["size"],
                       "yaw": yaw, "id": label})
    return tracks


def draw_frame(path, title, view_range, tracks, truths, matched_tracks,
               matched_truths):
    fig, ax = plt.subplots(figsize=(8, 8), dpi=100)
    for j, truth in enumerate(truths):
        if j not in matched_truths:
            ax.add_patch(Polygon(footprint(truth["xy"], truth["size"], truth["yaw"]),
                                 closed=True, fill=False, edgecolor=RED, linewidth=1.5))
    for i, track in enumerate(tracks):
        color = GREEN if i in matched_tracks else ORANGE
        ax.add_patch(Polygon(footprint(track["xy"], track["size"], track["yaw"]),
                             closed=True, fill=False, edgecolor=color, linewidth=1.5))
        if i in matched_tracks:
            ax.text(track["xy"][0], track["xy"][1] + 1.5, track["id"],
                    fontsize=7, color=GREEN, ha="center")
    ax.add_patch(Polygon(footprint((0.0, 0.0), [1.9, 4.5, 1.5], math.pi / 2.0),
                         closed=True, facecolor="black", edgecolor="black"))
    ax.set_xlim(-view_range, view_range)
    ax.set_ylim(-view_range, view_range)
    ax.set_aspect("equal")
    ax.set_xlabel("metres to the right of the ego car")
    ax.set_ylabel("metres ahead of the ego car")
    ax.set_title(title, fontsize=10)
    ax.legend(handles=[Patch(edgecolor=GREEN, fill=False, label="tracked (ID)"),
                       Patch(edgecolor=RED, fill=False, label="missed"),
                       Patch(edgecolor=ORANGE, fill=False, label="invented"),
                       Patch(color="black", label="ego car")],
              loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("submission", help="tracking results json")
    parser.add_argument("output_dir", help="where frames and the GIF go")
    parser.add_argument("--scene", default="scene-0103")
    parser.add_argument("--min-score", type=float, default=0.4,
                        help="hide tracked boxes below this score")
    parser.add_argument("--range", type=float, default=30.0, dest="view_range",
                        help="half-width of the view around the ego car, m")
    parser.add_argument("--dataroot", default="data")
    parser.add_argument("--version", default="v1.0-trainval")
    args = parser.parse_args()

    with open(args.submission) as f:
        results = json.load(f)["results"]
    nusc = NuScenes(version=args.version, dataroot=args.dataroot, verbose=False)
    scene = next((s for s in nusc.scene if s["name"] == args.scene), None)
    if scene is None:
        raise SystemExit(f"scene {args.scene} not found")
    os.makedirs(args.output_dir, exist_ok=True)

    frame_paths = []
    totals = {"matched": 0, "missed": 0, "invented": 0}
    short_ids = {}
    token = scene["first_sample_token"]
    while token:
        sample = nusc.get("sample", token)
        lidar = nusc.get("sample_data", sample["data"]["LIDAR_TOP"])
        pose = nusc.get("ego_pose", lidar["ego_pose_token"])
        ego_xy = pose["translation"][:2]
        ego_yaw = yaw_from_quaternion(pose["rotation"])

        truths = load_truths(nusc, sample, ego_xy, ego_yaw, args.view_range)
        tracks = load_tracks(results.get(token, []), ego_xy, ego_yaw, args.view_range,
                             args.min_score, short_ids)
        matched_tracks, matched_truths = match(tracks, truths)
        missed = len(truths) - len(matched_truths)
        invented = len(tracks) - len(matched_tracks)
        totals["matched"] += len(matched_tracks)
        totals["missed"] += missed
        totals["invented"] += invented

        k = len(frame_paths)
        title = (f"{args.scene}  frame {k + 1}   matched {len(matched_tracks)}  "
                 f"missed {missed}  invented {invented}")
        path = os.path.join(args.output_dir, f"frame_{k:03d}.png")
        draw_frame(path, title, args.view_range, tracks, truths, matched_tracks,
                   matched_truths)
        frame_paths.append(path)
        token = sample["next"]

    images = [Image.open(p) for p in frame_paths]
    gif_path = os.path.join(args.output_dir, f"{args.scene}.gif")
    images[0].save(gif_path, save_all=True, append_images=images[1:],
                   duration=500, loop=0)  # 500 ms = real time at 2 Hz
    print(f"{len(frame_paths)} frames, matched {totals['matched']}, "
          f"missed {totals['missed']}, invented {totals['invented']}")
    print(f"gif: {gif_path}")


if __name__ == "__main__":
    main()