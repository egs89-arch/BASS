#!/bin/bash
# Checks can-up.sh's bitrate search with fake "ip" and "candump" commands (no CAN hardware).
# Run:  bash tests/simulation/test_can_up.sh     (Linux, or Git Bash on Windows)

SCRIPT="$(cd "$(dirname "$0")/../.." && pwd)/can-up.sh"
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
FAILED=0
mkdir -p "$T/bin" "$T/net"

# ip: logs each call and remembers the bitrate. candump: only "hears" frames at $PCB_RATE,
# and only after $SILENT_TRIES failed listens (a PCB that is powered on late).
cat > "$T/bin/ip" << 'EOF'
#!/bin/bash
echo "$*" >> "$T/log"
for ((i = 1; i <= $#; i++)); do
    if [ "${!i}" = bitrate ]; then j=$((i + 1)); echo "${!j}" > "$T/rate"; fi
done
[ "$IP_FAILS" = 1 ] && [ "${*: -1}" = up ] && exit 1
exit 0
EOF
cat > "$T/bin/candump" << 'EOF'
#!/bin/bash
echo x >> "$T/listens"
[ "$(wc -l < "$T/listens")" -gt "${SILENT_TRIES:-0}" ] || exit 0
if [ "$(cat "$T/rate")" = "$PCB_RATE" ]; then for i in 1 2 3; do echo "can0 201 [6] 00"; done; fi
EOF
printf '#!/bin/bash\n' > "$T/bin/sleep"
chmod +x "$T/bin/"*

# run VAR=value...: one boot; sets CODE, OUT and STATUS
run() {
    rm -f "$T/log" "$T/listens" "$T/rate" "$T/status"; touch "$T/log"
    OUT=$(env PATH="$T/bin:$PATH" T="$T" NET_DIR="$T/net" STATUS_FILE="$T/status" "$@" timeout 60 bash "$SCRIPT" 2>&1)
    CODE=$?
    STATUS=$(cat "$T/status" 2>/dev/null)
}
check() {
    if [ "$2" = "$3" ]; then echo "PASS $1"; else echo "FAIL $1: got '$2', expected '$3'"; FAILED=1; fi
}
last_type() { grep type "$T/log" | tail -1; }

run CAN_BITRATE=auto
check "no converter: exit 2 (no pointless retries)" "$CODE" 2

mkdir "$T/net/can0"
for rate in 1000000 500000 250000 125000; do
    run CAN_BITRATE=auto PCB_RATE=$rate
    check "auto finds $rate" "$CODE $STATUS" "0 can0 up at $rate bit/s"
    check "  then leaves listen-only" "$(last_type)" "link set can0 type can bitrate $rate listen-only off restart-ms 100"
    check "  and never transmitted before that" "$(grep -c 'listen-only off' "$T/log")" 1
done

run PCB_RATE=500000 SILENT_TRIES=9
check "unset means auto, and a PCB powered on late is found" "$CODE $STATUS" "0 can0 up at 500000 bit/s"
check "  without repeating the log line" "$(echo "$OUT" | grep -c searching)" 1

run CAN_BITRATE=250000 PCB_RATE=1000000
check "a fixed bitrate is used as is" "$CODE $(last_type)" "0 link set can0 type can bitrate 250000 listen-only off restart-ms 100"
check "  without listening first" "$(ls "$T/listens" 2>/dev/null)" ""

run CAN_BITRATE=auto IP_FAILS=1
check "can0 won't start: exit 1 (systemd retries)" "$CODE" 1

[ $FAILED = 0 ] && echo "RESULT: ALL PASSED" || echo "RESULT: FAILED"
exit $FAILED
