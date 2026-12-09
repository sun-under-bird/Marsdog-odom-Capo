#!/usr/bin/env bash
set -eo pipefail

repo="$(cd "$(dirname "$0")/.." && pwd)"
mode="${1:-}"
if [[ "$mode" != plot && "$mode" != record && "$mode" != rviz ]]; then
    printf 'Usage: %s {plot|record|rviz} [arguments]\n' "$0" >&2
    exit 2
fi
shift

domain="${MARSDOG_CAPO_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-173}}"
localhost="${ROS_LOCALHOST_ONLY:-1}"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="$domain" ROS_LOCALHOST_ONLY="$localhost"
export PYTHONNOUSERSITE=1
if [[ "$mode" == rviz ]]; then
    # Prefer Jammy's Mesa for this process while keeping ROS's Cyclone DDS first.
    ros_lib=/opt/ros/humble/lib
    system_lib=/usr/lib/aarch64-linux-gnu
    export LD_LIBRARY_PATH="$ros_lib/aarch64-linux-gnu:$ros_lib:$system_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    export QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
    export LIBGL_DRIVERS_PATH="$system_lib/dri"
    export __GLX_VENDOR_LIBRARY_NAME=mesa
    export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/50_mesa.json
    unset GBM_BACKENDS_PATH LIBGL_DRIRC_PATH
    exec rviz2 "$@"
fi

runtime="$HOME/rqt_plot_runtime"
plot=/opt/ros/humble/lib/rqt_plot/rqt_plot
if [[ -r "$runtime$plot" ]]; then
    export AMENT_PREFIX_PATH="$runtime/opt/ros/humble${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
    export PYTHONPATH="$runtime/usr/lib/python3/dist-packages:$runtime/opt/ros/humble/lib/python3.10/site-packages:/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
    plot="$runtime$plot"
fi

if [[ "$mode" == record ]]; then
    exec /usr/bin/python3 "$repo/scripts/record_odom_closure.py" "$@"
fi
exec /usr/bin/python3 "$plot" "$@"
