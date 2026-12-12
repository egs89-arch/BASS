#!/bin/bash
# Checks can-up.sh's bitrate search and converter recovery with fake Linux CAN tools (no hardware).
# Run:  bash tests/simulation/test_can_up.sh     (Linux, or Git Bash on Windows)

SCRIPT="$(cd "$(dirname "$0")/../.." && pwd)/can-up.sh"
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
FAILED=0
mkdir -p "$T/bin" "$T/net"

# ip: logs each call and remembers the bitrate. "up" fails while $T/stuck exists.
cat > "$T/bin/ip" << 'EOF'
#!/bin/bash
echo "$*" >> "$T/log"
for ((i = 1; i <= $#; i++)); do
    if [ "${!i}" = bitrate ]; then j=$((i + 1)); echo "${!j}" > "$T/rate"; fi
done
[ -e "$T/stuck" ] && [ "${*: -1}" = up ] && exit 1
exit 0
EOF
# candump: prints $T/heard_<bitrate>, after $SILENT_TRIES empty listens (a PCB powered on late)
cat > "$T/bin/candump" << 'EOF'
#!/bin/bash
echo x >> "$T/listens"
[ "$(wc -l < "$T/listens")" -gt "${SILENT_TRIES:-0}" ] || exit 0
cat "$T/heard_$(cat "$T/rate")" 2>/dev/null
EOF
# sleep: no waiting. Stands in for the driver: after $RESETS_NEEDED restarts the converter answers.
cat > "$T/bin/sleep" << 'EOF'
#!/bin/bash
if [ -s "$T/driver/bind" ]; then
    : > "$T/driver/bind"; echo x >> "$T/resets"
    if [ "$(wc -l < "$T/resets")" -ge "${RESETS_NEEDED:-1}" ]; then mkdir -p "$T/net/can0"; rm -f "$T/stuck"; fi
fi
exit 0
EOF
chmod +x "$T/bin/"*

new_boot() {    # converter present and answering, nothing on the bus
    rm -rf "$T"/{log,listens,rate,status,resets,stuck,driver,net} "$T"/heard_*
    mkdir -p "$T/driver" "$T/net/can0"; touch "$T/log" "$T/resets"
}
hear() { for _ in 1 2 3 4; do echo "$2"; done >> "$T/heard_$1"; }     # hear <bitrate> <candump line>
run() {         # run VAR=value...: sets CODE, OUT and STATUS
    OUT=$(env PATH="$T/bin:$PATH" T="$T" NET_DIR="$T/net" DRIVER_DIR="$T/driver" STATUS_FILE="$T/status" \
        "$@" timeout "${LIMIT:-60}" bash "$SCRIPT" 2>&1)
    CODE=$?
    STATUS=$(cat "$T/status" 2>/dev/null)
}
check() {
    if [ "$2" = "$3" ]; then echo "PASS $1"; else echo "FAIL $1: got '$2', expected '$3'"; FAILED=1; fi
}
last_type() { grep type "$T/log" | tail -1; }
resets() { wc -l < "$T/resets" | tr -d ' '; }

ACCEL='  can0  202   [6]  00 04 FF A8 03 BE'

echo "--- bitrate search"
for rate in 1000000 500000 250000 125000; do
    new_boot; hear $rate "$ACCEL"; run CAN_BITRATE=auto
    check "auto finds $rate" "$CODE $STATUS" "0 can0 up at $rate bit/s"
    check "  then leaves listen-only" "$(last_type)" "link set can0 type can bitrate $rate listen-only off restart-ms 100"
    check "  and never transmitted before that" "$(grep -c 'listen-only off' "$T/log")" 1
done
for msg in '301   [6]  00 01 00 02 00 03' '40F   [8]  00 00 00 00 00 00 40 00'; do
    new_boot; hear 250000 "  can0  $msg"; run CAN_BITRATE=auto
    check "gyro/quaternion messages count too (${msg%% *})" "$STATUS" "can0 up at 250000 bit/s"
done
new_boot; hear 500000 "$ACCEL"; run SILENT_TRIES=9
check "unset means auto, and a PCB powered on late is found" "$CODE $STATUS" "0 can0 up at 500000 bit/s"
check "  without repeating the log line" "$(echo "$OUT" | grep -c searching)" 1

echo "--- false messages recorded from a real 500000 bit/s PCB at the wrong bitrates"
recorded() {
    hear 1000000 '  can0  031D131F   [8]  remote request'
    hear 1000000 '  can0       0C0   [8]  remote request'
    hear 1000000 '  can0       0C7   [8]  78 2B 42 6E EE 13 9A D9'
    hear 250000 '  can0  019   [1]  F0'
}
new_boot; recorded; LIMIT=3 run CAN_BITRATE=auto
check "none of them is accepted" "$(grep -c 'listen-only off' "$T/log") $STATUS" "0 searching for the bitrate, is the PCB powered?"
new_boot; recorded; hear 500000 "$ACCEL"; run CAN_BITRATE=auto SILENT_TRIES=1
check "PCB silent on the first 500000 try: false messages skipped, then found" "$CODE $STATUS" "0 can0 up at 500000 bit/s"
for bad in '202   [6]  remote request' '202   [2]  00 04' '200   [6]  00 04 FF A8 03 BE' '00000202   [6]  00 04 FF A8 03 BE'; do
    new_boot; hear 1000000 "  can0  $bad"; LIMIT=3 run CAN_BITRATE=auto
    check "not accepted: $bad" "$(grep -c 'listen-only off' "$T/log")" 0
done

echo "--- fixed bitrate"
new_boot; run CAN_BITRATE=250000
check "used as is" "$CODE $(last_type)" "0 link set can0 type can bitrate 250000 listen-only off restart-ms 100"
check "  without listening first" "$(ls "$T/listens" 2>/dev/null)" ""
for bad in fast 0 50k; do
    new_boot; run CAN_BITRATE=$bad
    check "CAN_BITRATE=$bad is refused" "$CODE $(echo "$STATUS" | grep -c 'not a number')" "2 1"
done

echo "--- converter not answering"
for setting in 500000 auto; do
    new_boot; hear 500000 "$ACCEL"; touch "$T/stuck"; run CAN_BITRATE=$setting RESETS_NEEDED=3
    check "can0 won't start ($setting): recovers after 3 driver restarts" "$CODE $(resets) $STATUS" "0 3 can0 up at 500000 bit/s"
    check "  logged once" "$(echo "$OUT" | grep -c 'not answering')" 1
    new_boot; rmdir "$T/net/can0"; hear 500000 "$ACCEL"; run CAN_BITRATE=$setting RESETS_NEEDED=2
    check "missing at boot ($setting): found without a reboot" "$CODE $(resets) $STATUS" "0 2 can0 up at 500000 bit/s"
done
new_boot; rmdir "$T/net/can0"; LIMIT=3 run CAN_BITRATE=500000 RESETS_NEEDED=1000000
check "never answers: keeps trying and says why" "$CODE $STATUS" "124 converter not answering, check its wiring (retrying)"
new_boot; rmdir "$T/net/can0" "$T/driver"; run CAN_BITRATE=500000
check "driver not loaded: stops and says what to do" "$CODE $STATUS" "2 CAN driver not loaded, run setup.sh and reboot"

[ $FAILED = 0 ] && echo "RESULT: ALL PASSED" || echo "RESULT: FAILED"
exit $FAILED
