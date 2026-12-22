#!/bin/bash
set -eu
cd "$HOME/lidar"
test "$(id -un)" = HwHiAiUser
stop=laser_v1/STOP
pin=/sys/class/gpio/gpio84
exec 9>laser_v1/.manual_scan.lock
flock -n 9 || { echo 'Launcher busy'; exit 1; }
preflight(){
 for unit in lidar-scan01-1222 lidar-manual; do
  case "$(systemctl show -p ActiveState --value "$unit.service")" in inactive|failed) ;; *) echo "Busy: $unit"; exit 1;; esac
 done
 test -f "$stop" && test ! -L "$stop" && test ! -s "$stop" || { echo 'STOP missing or unexpected'; exit 1; }
 test "$(cat "$pin/direction")" = out && test "$(cat "$pin/value")" = 1 || { echo 'GPIO84 not ready'; exit 1; }
 test -c /dev/ttyIMU && test -c /dev/ttyLIDARMOTOR || exit 1
 if fuser /dev/ttyIMU /dev/ttyLIDARMOTOR 2>/dev/null; then echo 'Serial busy'; exit 1; fi
 test "$(df -Pk captures | awk 'END {print $4}')" -gt 5500000 || { echo 'Disk space low'; exit 1; }
}
preflight
if [[ ${1:-} == --check ]]; then echo 'Preflight OK (no motion)'; exit; fi
test "$#" = 0
stamp=$(stat -c '%i %y' "$stop")
echo 'Return to +30 at 0.5 deg/30 rpm, then scan 0.1 deg, legacy +30 to -81. Motor and laser will activate.'
read -r -p 'Confirm clear travel, enclosed beam, supervision and power cutoff. Type START: ' reply
[[ $reply == START ]] || exit 1
sudo -v
preflight
[[ $(stat -c '%i %y' "$stop") == "$stamp" ]] || exit 1
mv "$stop" "laser_v1/STOP.previous.$(date +%s%N)"
trap 'touch laser_v1/STOP' EXIT
sudo -n systemd-run --unit=lidar-manual --collect --working-directory="$PWD" -p RuntimeMaxSec=4350 -p 'ExecStopPost=/bin/sh -c "echo 1 > /sys/class/gpio/gpio84/value; touch laser_v1/STOP"' -p "StandardOutput=append:$PWD/captures/manual-scan.log" -p StandardError=inherit /usr/bin/python3 -Bu laser_v1/guard_corrected.py
trap - EXIT
echo 'Log: ~/lidar/captures/manual-scan.log'
