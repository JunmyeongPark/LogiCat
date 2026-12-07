# logicat_perception

PC-side `/detect` action server (`logicat_interfaces/action/Detect`). Minimal version (2026-12-07, S2).

```bash
ros2 run logicat_perception detect_server            # real robot defaults: /camera/... compressed topics
ros2 run logicat_perception detect_server --ros-args -p compressed:=false \
  -p color_topic:=/camera/color/image_raw -p depth_topic:=/camera/aligned_depth_to_color/image_raw
```

Per goal: `frames` fresh synced color + aligned-depth pairs (0 = `default_frames`, 5) → per-pixel depth median →
jaw mask (`config/wrist_jaw_mask.png`, 640x480) → floor RANSAC → cylinder/box fits (`floor.py`, `shape_fit.py`,
moved from `tools/floor_objects.py`, `tools/shape_fit.py`) → class by shape and size (`classify.py`). With
`detect_bins`, AprilTag 36h11 → `object_class "bin_tag"`, `tag_id` (`tags.py`).

| Result | Meaning |
|---|---|
| `fault H03` | fewer than `frames` pairs (or no camera_info) within `frame_timeout` |
| `fault F12`, `floor_valid false` | too few depth points, plane inliers < `min_plane_inliers`, camera < `min_camera_height` above it |
| `floor_plane` | n·p + d = 0, camera optical frame, n toward the camera (d = camera height) |
| object `yaw` | long axis on the floor, CCW from the camera forward direction, folded to (-90°, 90°]; 0 when standing |
| tag `yaw` | direction the tag faces (out of its face), CCW from forward; `position` = tag centre (depth, else PnP) |

Classes: box → `carton`; cylinder 118–145 mm → `can`; longer → `bottle`; shorter standing → `bottle` (low
confidence); shorter lying → `unknown` (partial view). No VLM yet: `classify.py` is where its probabilities go.

Parameters: `color_topic`, `depth_topic`, `info_topic`, `compressed`, `frame_id` ("" = image header), `jaw_mask`
("" = package mask, "none" = off), `default_frames`, `frame_timeout`, `sync_slop`, `min_plane_inliers`,
`min_camera_height`, `max_object_height` (0.25 m; taller clusters such as bins are not objects), `tag_size`
(**0.10 m temporary**: measure the printed tags), `tag_ids` ([30, 31, 32]; empty = any), and the fit settings of
`floor.DEFAULTS` (`min_height`, `max_range`, `ignore_bottom`, `edge_dz`, `group_m`, `min_piece`, `min_pixels`,
`min_range`, `fit`, `edge_min_pixels`, `step`).

Test: `python3 -m pytest test/test_classify.py` (rules only; no camera, no real-robot test yet).
