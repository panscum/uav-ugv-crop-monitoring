#!/bin/bash
# Record a stereo session for replaying at your desk.
#
# Records the JPEG camera images (about 2-3 MB/s for both cameras, roughly
# 150 MB a minute), camera info and TF: everything needed to recompute the
# disparity and point cloud later with different settings. Also records the
# IMU if /imu is being published. Extra topics can be added as arguments:
#   ./scripts/record.sh /corridor/state /corridor/debug_image
# Stop with Ctrl+C. Recordings go to ~/bags/stereo_YYYYMMDD_HHMMSS/.
set -e
source /opt/ros/humble/setup.bash 2>/dev/null || true
out=~/bags/stereo_$(date +%Y%m%d_%H%M%S)
mkdir -p ~/bags
topics=(/stereo_sync/left/image_raw/compressed /stereo_sync/right/image_raw/compressed
        /stereo_sync/left/camera_info /stereo_sync/right/camera_info /tf_static)
if ros2 topic list 2>/dev/null | grep -qx /imu; then topics+=(/imu); fi
echo "Recording to $out"
echo "Topics: ${topics[*]} $*"
df -h ~ | tail -1 | awk '{print "Free disk space: " $4}'
exec ros2 bag record -o "$out" "${topics[@]}" "$@"
