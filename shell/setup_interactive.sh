#!/usr/bin/env bash
# kmpc 容器交互壳：查 topic / 调试用。不做 launch、不 enable。
#
# 位置故意放在 workspaces/kmpc/shell/，不在 release 的 deployment.entries 里。
# 发布只允许改 releases/<ver>/ 和 entries 里那几条 symlink；禁止删/覆盖本目录。
#
# 用法：
#   主机: ./start_kmpc.sh
#   容器内: source /home/nvidia/workspaces/kmpc/shell/setup_interactive.sh

_KMPC_SHELL="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_KMPC_WS="$(cd "${_KMPC_SHELL}/.." && pwd)"
_KMPC_ENV="${_KMPC_WS}/releases/current/kmpc/env.sh"

if [[ ! -f "${_KMPC_ENV}" ]]; then
  echo "[setup_interactive] 缺少 ${_KMPC_ENV}；先切 current 再进壳" >&2
  return 1 2>/dev/null || exit 1
fi

# shellcheck disable=SC1090
source "${_KMPC_ENV}" || return 1 2>/dev/null || exit 1

_KMPC_RELEASE="$(cd "$(dirname "${_KMPC_ENV}")" && pwd -P)"
# 1027 SDK 把 RobotStateCollectionRobot 加了 velocity/torque；交互 echo 必须用这套 IDL。
# kmpc 容器只挂了 workspaces/kmpc，不能 source integrate 里的 SDK。
_KMPC_XOIP_1027="${_KMPC_WS}/.deps/xoip_overlay_20261027/xoip_ros2"
if [[ -d "${_KMPC_XOIP_1027}/share/xoip_ros2" ]]; then
  export AMENT_PREFIX_PATH="${_KMPC_XOIP_1027}${AMENT_PREFIX_PATH:+:${AMENT_PREFIX_PATH}}"
  export LD_LIBRARY_PATH="${_KMPC_XOIP_1027}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
  for _KMPC_PY in "${_KMPC_XOIP_1027}"/lib/python*/site-packages "${_KMPC_XOIP_1027}"/lib/python*/dist-packages "${_KMPC_XOIP_1027}"/local/lib/python*/dist-packages; do
    if [[ -d "${_KMPC_PY}" ]]; then export PYTHONPATH="${_KMPC_PY}${PYTHONPATH:+:${PYTHONPATH}}"; fi
  done
  unset _KMPC_PY
fi
unset _KMPC_XOIP_1027
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"
unset ROS_LOCALHOST_ONLY
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-${_KMPC_RELEASE}/fastdds_wired.xml}"

if ! command -v ros2 >/dev/null 2>&1; then
  echo "[setup_interactive] ros2 仍不在 PATH，env.sh 未生效: ${_KMPC_ENV}" >&2
  return 1 2>/dev/null || exit 1
fi

echo "[setup_interactive] release=${_KMPC_RELEASE}"
echo "[setup_interactive] ROS_DOMAIN_ID=${ROS_DOMAIN_ID} FastDDS=${FASTRTPS_DEFAULT_PROFILES_FILE}"
echo "[setup_interactive] xoip_ros2=20261027 ros2=$(command -v ros2)  — 例: ros2 topic echo /joint_states_collection --once"
