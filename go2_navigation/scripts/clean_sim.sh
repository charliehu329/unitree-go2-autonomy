#!/usr/bin/env bash
# 清理本项目残留的仿真进程（后台启动或崩溃后留下的孤儿节点）。
#
# 用法：
#   bash scripts/clean_sim.sh          # 清理
#   bash scripts/clean_sim.sh --check  # 只报告，不杀
#
# 为什么按 /proc/<pid>/exe 而不是命令行匹配：
#   --symlink-install 下 CHAMP 可执行文件的真实路径在 build-classic/，
#   只匹配 install-classic 会全部漏掉；而 pkill -f 会误杀自己这条 shell。
set -uo pipefail

check_only=0
[[ ${1:-} == --check ]] && check_only=1

self=$$
targets=()
for link in /proc/[0-9]*/exe; do
  pid=${link#/proc/}; pid=${pid%/exe}
  [[ $pid == "$self" ]] && continue
  exe=$(readlink -f "$link" 2>/dev/null) || continue
  case "$exe" in
    */project_ws/build-classic/*|*/project_ws/install-classic/*|*/gzserver*|*/gzclient*|*/ekf_node|*/component_container_isolated|*/spawn_entity.py|*/set_initial_pose.py)
      targets+=("$pid") ;;
  esac
done

# ros2 launch 父进程的 exe 是 /usr/bin/python3，只能从命令行识别
for cmd in /proc/[0-9]*/cmdline; do
  pid=${cmd#/proc/}; pid=${pid%/cmdline}
  [[ $pid == "$self" ]] && continue
  tr '\0' ' ' <"$cmd" 2>/dev/null | grep -q 'ros2 launch go2_navigation' || continue
  targets+=("$pid")
done

if [[ ${#targets[@]} -eq 0 ]]; then
  echo "[clean_sim] 没有残留进程"
else
  echo "[clean_sim] 发现 ${#targets[@]} 个残留进程："
  for pid in "${targets[@]}"; do
    printf '  %-7s %s\n' "$pid" "$(cat /proc/"$pid"/comm 2>/dev/null || echo '?')"
  done
  if [[ $check_only -eq 0 ]]; then
    kill -TERM "${targets[@]}" 2>/dev/null
    sleep 3
    left=()
    for pid in "${targets[@]}"; do kill -0 "$pid" 2>/dev/null && left+=("$pid"); done
    [[ ${#left[@]} -gt 0 ]] && kill -KILL "${left[@]}" 2>/dev/null && sleep 1
    echo "[clean_sim] 已清理"
  fi
fi

if ss -lntp 2>/dev/null | grep -q 11345; then
  echo "[clean_sim] 警告：Gazebo master 端口 11345 仍被占用"
  ss -lntp 2>/dev/null | grep 11345
  exit 1
fi
echo "[clean_sim] 端口 11345 空闲"
