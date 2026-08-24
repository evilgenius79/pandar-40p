#!/bin/bash
# Lock (or unlock) both rig cameras to identical manual exposure.
#
#   lock_exposure.sh            # lock both at current light (auto-measured)
#   lock_exposure.sh 156 120    # lock both at explicit exposure + gain
#   lock_exposure.sh auto       # back to auto everything
#
# WHY: colorization stitches colors from both cameras and many moments.
# On auto, the two cameras choose different exposures (observed: A darker
# than B on 2026-08-08) and each drifts as the view changes -- that becomes
# brightness seams painted permanently into the map. Lock BEFORE a color
# run, in the light you will record in; unlock after.
#
# Control map for the ELP OG02B10 boards (v4l2-ctl --list-ctrls, verified
# 2026-08-09): auto_exposure menu 3=aperture-priority(auto) 1=manual;
# exposure_time_absolute 1..10000; gain 0..255; white_balance_automatic.
# White balance gets locked too -- color temperature seams are as visible
# as brightness seams.
#
# The settings do NOT persist across unplug/reboot. rig_status does not
# check them; run this right before recording a color run.

set -e
DEVS="/dev/video2 /dev/video4"

if [ "$1" = "auto" ]; then
    for d in $DEVS; do
        v4l2-ctl -d "$d" --set-ctrl auto_exposure=3
        v4l2-ctl -d "$d" --set-ctrl white_balance_automatic=1
        echo "$d: back to auto exposure + auto white balance"
    done
    exit 0
fi

if [ -n "$1" ]; then
    EXP="$1"; GAIN="${2:-120}"
else
    # measure: let camera A choose for the current light, then copy its
    # numbers to both. A tends darker than B, so this errs bright-safe.
    v4l2-ctl -d /dev/video2 --set-ctrl auto_exposure=3
    # stream a few frames so AE settles (v4l2 AE only runs while streaming)
    v4l2-ctl -d /dev/video2 \
        --set-fmt-video=width=3200,height=1200,pixelformat=MJPG \
        --stream-mmap=4 --stream-count=45 --stream-to=/dev/null 2>/dev/null
    EXP=$(v4l2-ctl -d /dev/video2 --get-ctrl exposure_time_absolute | awk '{print $2}')
    GAIN=$(v4l2-ctl -d /dev/video2 --get-ctrl gain | awk '{print $2}')
    echo "measured from camera A in current light: exposure=$EXP gain=$GAIN"
fi

WB=$(v4l2-ctl -d /dev/video2 --get-ctrl white_balance_temperature 2>/dev/null | awk '{print $2}')
WB=${WB:-4600}

for d in $DEVS; do
    v4l2-ctl -d "$d" --set-ctrl auto_exposure=1
    v4l2-ctl -d "$d" --set-ctrl exposure_time_absolute="$EXP"
    v4l2-ctl -d "$d" --set-ctrl gain="$GAIN"
    v4l2-ctl -d "$d" --set-ctrl white_balance_automatic=0
    v4l2-ctl -d "$d" --set-ctrl white_balance_temperature="$WB" 2>/dev/null || true
    echo "$d: LOCKED exposure=$EXP gain=$GAIN wb=$WB"
done
echo
echo "Both cameras locked identically. Run 'lock_exposure.sh auto' when done."

# --- verification: grab a frame from each camera and check the keeper
# half's brightness. 2026-08-09's outdoor run recorded for 40 minutes with
# both cameras locked hot (means 184-250, clipped white, unrecoverable)
# and nothing noticed until processing. Sanity range: mean 90-170.
echo
echo "verifying locked exposure with real frames..."
python3 - <<'PYEOF'
import subprocess, numpy as np, cv2
for cam,dev,half in (("A","/dev/video2","L"),("B","/dev/video4","R")):
    raw=subprocess.run(["v4l2-ctl","-d",dev,
        "--set-fmt-video=width=3200,height=1200,pixelformat=MJPG",
        "--stream-mmap=4","--stream-count=6","--stream-to=-"],
        capture_output=True,timeout=20).stdout
    e=raw.rfind(b"\xff\xd9"); s=raw.rfind(b"\xff\xd8",0,e)
    img=None if e<0 or s<0 else cv2.imdecode(np.frombuffer(raw[s:e+2],np.uint8),cv2.IMREAD_COLOR)
    if img is None:
        print(f"  cam {cam}: could not grab a frame (device busy? rig already launched?)")
        continue
    w=img.shape[1]//2
    keep=img[:,:w] if half=="L" else img[:,w:]
    m=keep.mean()
    verdict="OK" if 90<=m<=170 else ("TOO BRIGHT - will clip, redo with covers OFF" if m>170 else "TOO DARK")
    print(f"  cam {cam} keeper mean {m:.0f}  ->  {verdict}")
PYEOF
echo "(90-170 is healthy; outside that, fix and re-run before recording)"
