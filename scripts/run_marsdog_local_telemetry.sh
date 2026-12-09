#!/usr/bin/env bash
set -eo pipefail

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
install_root="$repo/.runtime/install"
mode="${1:-}"
case "$mode" in
  bridge|bridge-ros|cmd-vel) shift ;;
  *) printf 'Usage: %s {bridge|bridge-ros|cmd-vel} [arguments]\n' "$0" >&2; exit 2 ;;
esac

config="${MARSDOG_CAPO_CONFIG:-$repo/config/marsdog_hardware.yaml}"
if [[ "$mode" != cmd-vel && ! -r "$config" ]]; then
  printf 'CAPO config unavailable: %s\n' "$config" >&2
  exit 1
fi
if [[ ! -r "$install_root/setup.sh" ]]; then
  printf 'Build CAPO first: bash %s/scripts/build_onboard.sh\n' "$repo" >&2
  exit 1
fi

runtime_root="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
state_socket="${MARSDOG_CAPO_SOCKET:-$runtime_root/marsdog-capo/lowstate.sock}"
socket_dir="$(dirname "$state_socket")"
if [[ "$state_socket" != /* || "$socket_dir" == / ]]; then
  printf 'Use an absolute LowState socket path in a private directory\n' >&2
  exit 2
fi
if [[ ! -d "$socket_dir" ]]; then
  mkdir -m 700 -- "$socket_dir"
fi
if [[ -L "$socket_dir" || "$(stat -c '%u:%a' -- "$socket_dir")" != "$(id -u):700" ]]; then
  printf 'The socket directory must belong to this user and have mode 700\n' >&2
  exit 1
fi

source /opt/ros/humble/setup.bash
source "$install_root/setup.sh"
export ROS_DOMAIN_ID="${MARSDOG_CAPO_ROS_DOMAIN_ID:-173}" ROS_LOCALHOST_ONLY=1
if [[ "$(ros2 pkg prefix fusion_estimator)" != "$install_root/fusion_estimator" ]]; then
  printf 'The fusion_estimator package resolved outside this workspace\n' >&2
  exit 1
fi

command_socket="$socket_dir/cmd_vel.sock"
if [[ "$mode" == cmd-vel ]]; then
  exec ros2 run fusion_estimator marsdog_cmd_vel_relay.py \
    --ros-args -p "socket_path:=$command_socket" "$@"
fi

relay_options=()
if [[ "$mode" == bridge-ros ]]; then
  relay_options=(enable_command_relay:=true "command_socket:=$command_socket")
fi
exec ros2 launch fusion_estimator marsdog_capo_hardware.launch.py \
  "config:=$config" "local_state_socket:=$state_socket" \
  startup_timeout_s:=90 "${relay_options[@]}" "$@"
