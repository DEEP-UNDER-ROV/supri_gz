#!/bin/bash
if [ -n "${ZSH_VERSION:-}" ]; then
    echo "Error: setup.sh must be run with bash (./setup.sh), not sourced/run in zsh." >&2
    echo "In zsh, use 'source /opt/ros/jazzy/setup.zsh' instead of setup.bash." >&2
    return 1 2>/dev/null || exit 1
fi
if [ -n "${BASH_VERSION:-}" ] && [ "${BASH_SOURCE[0]:-}" != "$0" ]; then
    echo "Error: do not source setup.sh; run './setup.sh' directly." >&2
    return 1
fi

set -eu

if [ "$EUID" -eq 0 ]; then
    echo "Do not run as root; the script calls sudo where needed." >&2
    exit 1
fi

git submodule update --init --recursive

sudo apt-get update
sudo apt-get install -y \
    build-essential git rsync ccache \
    python-is-python3 python3-dev python3-pip pipx python3-rosdep \
    libxml2-dev libxslt1-dev \
    libunwind-dev libgz-sim8-dev libgz-rendering8-dev \
    rapidjson-dev libopencv-dev \
    libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
    gstreamer1.0-plugins-good gstreamer1.0-plugins-ugly \
    python3-gi gir1.2-gstreamer-1.0 python3-opencv python3-numpy

[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update

set +u
source /opt/ros/jazzy/setup.bash
set -u

rosdep install --from-paths . --ignore-src -r -y

python3 -m pip install --user --break-system-packages \
    "future>=1.0.0" "empy==3.3.4" pexpect pymavlink

pipx install MAVProxy || pipx upgrade MAVProxy
pipx ensurepath

python3 -c "import em, future; assert tuple(map(int, future.__version__.split('.')[:2])) >= (1, 0)"
python3 -c "import pexpect, pymavlink, cv2, numpy, gi; gi.require_version('Gst', '1.0'); from gi.repository import Gst"

echo "Done. Open a new terminal so ~/.local/bin is on PATH, then run:"
echo "  source /opt/ros/jazzy/setup.bash && colcon build --base-paths ."
