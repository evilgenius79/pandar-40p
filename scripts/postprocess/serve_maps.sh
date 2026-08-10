#!/bin/bash
# Serve the Potree map gallery on :8090.
#
#   serve_maps.sh          # start serving ~/potree_maps
#
# VIEWING:
#   yourself, any device on the tailnet:   http://100.117.193.108:8090
#   the public — two options:
#     1. Tailscale Funnel (zero cost, serves from this laptop):
#          sudo tailscale funnel --bg 8090
#        gives a public https://lidar-scanner.<tailnet>.ts.net URL.
#        The laptop must be on for the map to be up.
#     2. Static hosting (GitHub Pages / Cloudflare Pages): copy a map's
#        folder (html + libs + pointclouds) into any static host. Always
#        up, but re-upload per update. Better once maps stabilize.
#
# ADDING A MAP (after colorize.py):
#   python3 ~/pandar-40p/scripts/postprocess/ply2las.py <map>_color.ply /tmp/m.las
#   ~/PotreeConverter/build/PotreeConverter /tmp/m.las \
#       -o ~/potree_maps/<name> --generate-page <name>
#   (then refresh the gallery: this script regenerates index.html on start)

set -e
ROOT="$HOME/potree_maps"
mkdir -p "$ROOT"

# regenerate a simple gallery index
{
  echo "<!doctype html><html><head><meta name=viewport content='width=device-width,initial-scale=1'>"
  echo "<title>rig maps</title><style>body{font:18px system-ui;background:#111;color:#ddd;padding:2em}a{color:#7cf;display:block;padding:.5em 0;font-size:1.3em}</style></head><body><h1>Pandar40P rig — maps</h1>"
  for d in "$ROOT"/*/; do
    n=$(basename "$d")
    if [ "$n" = "videos" ]; then
      echo "<a href='/videos/'>videos &amp; stills</a>"; continue
    fi
    page=$(ls "$d"/*.html 2>/dev/null | head -1)
    [ -n "$page" ] && echo "<a href='/$n/$(basename "$page")'>$n</a>"
  done
  echo "</body></html>"
} > "$ROOT/index.html"

echo "maps gallery: http://100.117.193.108:8090"
# NOT python -m http.server: it ignores Range headers, and Potree reads its
# octree via thousands of ranged requests -- each would download the whole
# octree.bin (562 MB for the street map). serve_maps_http.py is the same
# thing plus single-range support.
exec python3 "$HOME/pandar-40p/scripts/postprocess/serve_maps_http.py" "$ROOT" 8090
