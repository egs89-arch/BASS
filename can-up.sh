#!/bin/bash
# Starts can0 for the Fish Lite PCB. setup.sh installs this as /usr/local/sbin/bass-can-up and
# bass-can.service runs it at boot. Settings are in /etc/default/bass-can.
#
# CAN_BITRATE=auto: listen at each bitrate without transmitting (not even acknowledge bits, so a
# wrong guess can't disturb the bus) until the PCB's IMU messages arrive, then start normally.
#
# If the converter doesn't answer, its driver is restarted (which resets the chip) until it does,
# so fixing a wire doesn't need a reboot.

IFACE=can0
CAN_BITRATE="${CAN_BITRATE:-auto}"
BITRATES="500000 1000000 250000 125000"     # the Fish Lite V0.5 runs at 500000
SPI_DEVICE=spi0.0
DRIVER_DIR="${DRIVER_DIR:-/sys/bus/spi/drivers/mcp251x}"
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

# Any message isn't proof of the right bitrate: until something acknowledges it, the PCB repeats
# one message nonstop, and at a wrong bitrate that pattern can pass as valid messages with other
# IDs. So only count the PCB's own: accel 201-20F and gyro 301-30F (6 bytes), quat 401-40F (8).
IMU_MESSAGE=' ([23]0[1-9A-F] +\[6\]|40[1-9A-F] +\[8\]) +[0-9A-F]{2} '
hears_pcb() {
    [ "$(candump -n 10 -T 1500 "$IFACE,200:7F0,300:7F0,400:7F0" 2>/dev/null | grep -cE "$IMU_MESSAGE")" -ge 3 ]
}

start_normally() {
    bring_up "$1" off || return 1
    status "$IFACE up at $1 bit/s"
    exit 0
}

retry_converter() {
    status "converter not answering, check its wiring (retrying)"
    sleep 5
    if [ -d "$DRIVER_DIR" ]; then
        # Either write can fail: unbind if the driver had already given up, bind if the chip is silent
        { echo "$SPI_DEVICE" > "$DRIVER_DIR/unbind"; } 2>/dev/null
        { echo "$SPI_DEVICE" > "$DRIVER_DIR/bind"; } 2>/dev/null
        sleep 1
    fi
}

if [ "$CAN_BITRATE" != "auto" ] && ! [[ "$CAN_BITRATE" =~ ^[1-9][0-9]*$ ]]; then
    status "CAN_BITRATE=$CAN_BITRATE in /etc/default/bass-can is not a number or auto"
    exit 2      # 2 = systemd doesn't try again
fi

for _ in $(seq 15); do
    [ -e "$NET_DIR/$IFACE" ] && break
    sleep 1
done
if [ ! -e "$NET_DIR/$IFACE" ] && [ ! -d "$DRIVER_DIR" ]; then
    status "CAN driver not loaded, run setup.sh and reboot"
    exit 2
fi

while true; do
    if [ ! -e "$NET_DIR/$IFACE" ]; then
        retry_converter
        continue
    fi
    if [ "$CAN_BITRATE" != "auto" ]; then
        start_normally "$CAN_BITRATE"
        retry_converter     # only reached if it didn't start
        continue
    fi
    for rate in $BITRATES; do
        if ! bring_up "$rate" on; then
            retry_converter
            break
        fi
        status "searching for the bitrate, is the PCB powered?"
        if hears_pcb; then
            start_normally "$rate"
            retry_converter     # only reached if it didn't start
            break
        fi
    done
done
