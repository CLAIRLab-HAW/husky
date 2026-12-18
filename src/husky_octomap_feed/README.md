# husky_octomap_feed

The wrist D435's depth as a throttled PointCloud2, from which move_group's occupancy map monitor
(`PointCloudOctomapUpdater`) keeps a voxel octree: raycasts clear freed space, any shape is captured at voxel
resolution, and MoveIt masks the collision objects the workstation pushes (cubes, floor slab, obstacle boxes) out of
it (`PlanningSceneMonitor`'s `exclude*FromOctree`).

| What | Where |
|---|---|
| The node, `/octomap_feed` | `husky_octomap_feed/node.py`; parameters `camera_ns` (or `depth_topic`, `info_topic`, `cloud_topic`), `rate_hz` (5), `stride` (2), `min_depth` (0.3 m), `max_depth` (2.5 m), `enabled` |
| The conversion, ROS-free | `husky_octomap_feed/feed.py` (`depth_to_cloud`, `--selftest`) |
| `launch/octomap_feed.launch.py` | what robot.yaml's `platform.extras.launch` starts, with `namespace`; respawns the node |

**Why a node of its own** rather than the RealSense driver's `pointcloud.enable` or `depth_image_proc`:

- The camera runs at 30 fps, and octomap insertion at 30 Hz eats the onboard computer. The feed throttles to `rate_hz`
  and subsamples by `stride`: 320x240 points at 5 Hz are comfortable for the updater.
- `DepthImageOctomapUpdater`, which reads depth directly, filters the robot out by OpenGL offscreen rendering, fragile
  on the headless onboard computer. `PointCloudOctomapUpdater` filters geometrically, without GL, but needs a
  PointCloud2.
- No extra apt package, no composition: rclpy and numpy are there.

The cloud is published in the camera's optical frame, with the depth image's frame and stamp; the updater transforms it
into `octomap_frame`. The publisher is RELIABLE, which matches reliable and best-effort subscribers alike; the
subscriptions take the camera's sensor-data QoS.

## Build and run

```bash
cd ~/husky && colcon build --packages-select husky_octomap_feed
ros2 run husky_octomap_feed octomap_feed --ros-args -p camera_ns:=/a200_0553/sensors/camera_0
python3 src/husky_octomap_feed/husky_octomap_feed/feed.py --selftest
```

`ros2 param set /octomap_feed enabled false` stops the clouds; the panel's octomap switch does the same. `stride`,
`min_depth` and `max_depth` apply at the next frame; the topics and `rate_hz` are read-only, fixed at startup.

## Running Tests

`tests/octomap_feed/` at the repository root: the conversion and the launch's executable. ROS-free.
