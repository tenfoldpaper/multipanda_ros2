#!/bin/bash
# Usage: run_demo.bash [all | rate | loop | switch | controllers ...]
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
source /opt/ros/humble/setup.bash
source "$HOME/multipanda_ws/install/setup.bash"
exec python3 mpanda_demo.py "$@"
