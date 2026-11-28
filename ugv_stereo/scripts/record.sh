#!/bin/bash
# Record a stereo session for replaying at your desk.
#
# Webcams: records the JPEG camera images (about 2-3 MB/s for both cameras,
# roughly 150 MB a minute), camera info and TF: everything needed to recompute
# the disparity and point cloud later with different settings.
# RealSense: records the depth image (lossless PNG), the JPEG colour image (if
# colour is on), camera info, the camera's IMU and TF.
# Also records the IMU if /imu is being published. Extra topics can be added as arguments:
#   ./scripts/record.sh /corridor/state /corridor/debug_image
# Stop with Ctrl+C. Recordings go to ~/bags/stereo_YYYYMMDD_HHMMSS/.
set -e
source /opt/ros/humble/setup.bash 2>/dev/null || true
out=~/bags/stereo_$(date +%Y%m%d_%H%M%S)
mkdir -p ~/bags
available=$(ros2 topic list 2>/dev/null)
has() { grep -qx "$1" <<< "$available"; }
if has /camera/camera/depth/image_rect_raw; then
  rs=/camera/camera
  topics=($rs/depth/image_rect_raw/compressedDepth $rs/depth/camera_info /tf_static)
  for t in $rs/color/image_raw/compressed $rs/color/camera_info $rs/imu $rs/extrinsics/depth_to_color; do
    has "$t" && topics+=("$t")
  done
else
  topics=(/stereo_sync/left/image_raw/compressed /stereo_sync/right/image_raw/compressed
          /stereo_sync/left/camera_info /stereo_sync/right/camera_info /tf_static)
fi
if has /imu; then topics+=(/imu); fi
# row following: what the follower saw and what the driver did
for t in /corridor/state /corridor/debug_image /row_drive/status; do has "$t" && topics+=("$t"); done
true
echo "Recording to $out"
echo "Topics: ${topics[*]} $*"
df -h ~ | tail -1 | awk '{print "Free disk space: " $4}'
exec ros2 bag record -o "$out" "${topics[@]}" "$@"
