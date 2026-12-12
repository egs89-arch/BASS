#!/bin/bash
# Starts can0 for the Fish Lite PCB. setup.sh installs this as /usr/local/sbin/bass-can-up and
# bass-can.service runs it at boot. Settings are in /etc/default/bass-can.
#
# CAN_BITRATE=auto: listen at each bitrate without transmitting (not even acknowledge bits, so a
# wrong guess can't disturb the bus) until real frames arrive, then start normally at that bitrate.

IFACE=can0
CAN_BITRATE="${CAN_BITRATE:-auto}"
BITRATES="1000000 500000 250000 125000"
NET_DIR="${NET_DIR:-/sys/class/net}"
STATUS_FILE="${STATUS_FILE:-/run/bass-can/status}"

# Shown in the web page's System Check, and in the log when it changes
LAST=""
status() {
    echo "$1" > "$STATUS_FILE"
    [ "$1" = "$LAST" ] || echo "$1"
    LAST="$1"
}

# bring_up <bitrate> <listen-only: on|off>
bring_up() {
    ip link set "$IFACE" down
    ip link set "$IFACE" type can bitrate "$1" listen-only "$2" restart-ms 100 &&
        ip link set "$IFACE" up
}

# Three frames with good checksums can't be received by chance at the wrong bitrate
hears_frames() {
    [ "$(candump -n 3 -T 1500 "$IFACE" 2>/dev/null | wc -l)" -ge 3 ]
}

start_normally() {
    if ! bring_up "$1" off; then
        status "could not start $IFACE at $1 bit/s"
        exit 1      # systemd tries again
    fi
    status "$IFACE up at $1 bit/s"
    exit 0
}

for _ in $(seq 15); do
    [ -e "$NET_DIR/$IFACE" ] && break
    sleep 1
done
if [ ! -e "$NET_DIR/$IFACE" ]; then
    echo "$IFACE not found: check the converter's SPI wiring and its 3V and 5V supply, then reboot."
    exit 2          # the driver only looks for the chip at boot, so trying again is pointless
fi

if [ "$CAN_BITRATE" != "auto" ]; then
    start_normally "$CAN_BITRATE"
fi

while true; do
    status "searching for the bitrate, is the PCB powered?"
    for rate in $BITRATES; do
        if ! bring_up "$rate" on; then
            status "could not start $IFACE at $rate bit/s"
            exit 1
        fi
        if hears_frames; then
            start_normally "$rate"
        fi
    done
done
