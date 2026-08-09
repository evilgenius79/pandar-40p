#!/bin/bash
# Record a rig bag WITH a hard preflight gate.
#
#   record.sh              # preflight, then launch with record:=true
#   record.sh --force      # record anyway (e.g. deliberately lidar-less)
#
# Exists because of 2026-08-09: a full sensor check passed, then a USB
# replug (fixing the IMU) silently knocked the GNSS off the bus, and two
# outdoor runs recorded zero GPS. A node dying inside ros2 launch is
# silent -- the launch carries on without it. This gate checks the actual
# hardware immediately before recording, every time, so a stale "it was
# fine earlier" can never happen again. Any physical touch to the rig
# invalidates all earlier checks; this makes that automatic.

FORCE=0
[ "$1" = "--force" ] && FORCE=1
FAIL=0

say() { printf "  %-28s %s\n" "$1" "$2"; }

echo "----- preflight (hardware, right now) -----"

if ping -c1 -W2 192.168.1.201 >/dev/null 2>&1; then
    say "lidar 192.168.1.201" "ok"
else
    say "lidar 192.168.1.201" "UNREACHABLE"; FAIL=1
fi

if ls /dev/serial/by-id/ 2>/dev/null | grep -q "Espressif_USB_JTAG"; then
    say "IMU bridge (XIAO)" "enumerated"
else
    say "IMU bridge (XIAO)" "NOT ON USB"; FAIL=1
fi

if ls /dev/serial/by-id/ 2>/dev/null | grep -q "1a86_USB_Single_Serial"; then
    say "GNSS (LG290P)" "enumerated"
else
    say "GNSS (LG290P)" "NOT ON USB"; FAIL=1
fi

for d in /dev/video2 /dev/video4; do
    if [ -e "$d" ]; then say "camera $d" "present"
    else say "camera $d" "MISSING"; FAIL=1; fi
done

FREE_GB=$(df --output=avail -BG "$HOME" | tail -1 | tr -dc 0-9)
if [ "$FREE_GB" -lt 50 ]; then
    say "disk" "only ${FREE_GB}G free"; FAIL=1
else
    say "disk" "${FREE_GB}G free (~$((FREE_GB/165))h with cameras)"
fi

echo
if [ "$FAIL" -ne 0 ] && [ "$FORCE" -ne 1 ]; then
    echo "PREFLIGHT FAILED -- fix the hardware above, or 'record.sh --force'"
    echo "to record without it (the missing topics will simply be absent)."
    exit 1
fi
[ "$FAIL" -ne 0 ] && echo "(forced past preflight failures)"

echo "preflight ok -- launching with record:=true"
echo "status page: http://100.117.193.108:8080"
exec ros2 launch "$HOME/pandar-40p/launch/rig.launch.py" record:=true
