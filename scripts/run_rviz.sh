#!/usr/bin/env bash
# Open RViz with the Airy display config (fixed 0-255 intensity colour scale, 2 px points).
# Needs a display: run from the machine's desktop or over `ssh -X`.
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
exec rviz2 -d "$AIRY_ROOT/airy.rviz"
