#!/bin/bash
# Set the cameras by hand. Not needed when stereo_capture.py is running: it applies
# these settings itself (see the README). Useful for checking the cameras on their own.
#
# Notes:
#  - Focus must stay fixed: autofocus changes the focal length and breaks calibration.
#  - exposure_auto_priority=0 stops the camera lowering its frame rate in dim light.
#  - The newer C920 (046d:0892) only accepts discrete exposure steps
#    (39, 78, 156, 312, 625...) and rounds other values down.
#  - power_line_frequency=1 is 50 Hz mains (Pakistan); use 2 for 60 Hz.
set_cam () {  # device exposure gain
  v4l2-ctl -d "$1" -c focus_auto=0
  v4l2-ctl -d "$1" -c focus_absolute=0
  v4l2-ctl -d "$1" -c exposure_auto=1
  v4l2-ctl -d "$1" -c exposure_auto_priority=0
  v4l2-ctl -d "$1" -c exposure_absolute="$2"
  v4l2-ctl -d "$1" -c gain="$3"
  v4l2-ctl -d "$1" -c brightness=128
  v4l2-ctl -d "$1" -c white_balance_temperature_auto=0
  v4l2-ctl -d "$1" -c white_balance_temperature=5000
  v4l2-ctl -d "$1" -c power_line_frequency=1
}
set_cam /dev/cam_left  300 100   # older C920 (046d:082d)
set_cam /dev/cam_right 312 100   # newer C920 (046d:0892)
