#!/bin/sh
# Fixed focus/exposure/white balance for the Logitech webcam.
# Install: sudo cp cam-setup.sh /usr/local/bin/ && sudo chmod +x /usr/local/bin/cam-setup.sh
DEV=${1:-/dev/video0}
v4l2-ctl -d "$DEV" -c focus_auto=0
v4l2-ctl -d "$DEV" -c focus_absolute=0
v4l2-ctl -d "$DEV" -c exposure_auto_priority=0
v4l2-ctl -d "$DEV" -c exposure_auto=1
v4l2-ctl -d "$DEV" -c exposure_absolute=20
v4l2-ctl -d "$DEV" -c white_balance_temperature_auto=0
v4l2-ctl -d "$DEV" -c white_balance_temperature=5500
