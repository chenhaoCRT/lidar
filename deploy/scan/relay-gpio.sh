#!/bin/sh
# Laser relay on GPIO84: make it an output driven high, i.e. relay released, laser off.
#
# scan-web.service runs this as root before the console starts. The GPIO bank that holds line 84
# registers a few seconds into the boot, later than the service starts (measured: the service ran
# at 8.3 s and the kernel answered "invalid GPIO 84"), so the export is retried for up to a minute.
# systemd ignores a final failure; the page then reports GPIO84 未初始化.
# "high" sets direction and level in one step, so the relay-off level is never driven in between.
#
#   relay-gpio.sh [line] [seconds]      defaults: 84 and 60
set -u
line=${1:-84}
seconds=${2:-60}
pin=/sys/class/gpio/gpio$line
waited=0
while [ "$waited" -lt "$seconds" ]; do
	if [ -d "$pin" ] || echo "$line" 2>/dev/null > /sys/class/gpio/export; then
		if echo high > "$pin/direction" 2>/dev/null; then exit 0; fi
	fi
	waited=$((waited+1))
	sleep 1
done
echo "relay-gpio: GPIO$line could not be exported after ${seconds} s" >&2
exit 1
