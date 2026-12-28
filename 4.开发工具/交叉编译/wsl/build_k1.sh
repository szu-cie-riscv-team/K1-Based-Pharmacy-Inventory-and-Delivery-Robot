#!/usr/bin/env bash
# Wrapper around `k1 build`: sync robo_k1 sources, cross-compile, and verify the desktop ZIP.
set -euo pipefail

ENV_ROOT="${K1_CROSS_HOME:-$HOME/k1-cross}"
K1="$ENV_ROOT/bin/k1"
if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  cat <<'EOF'
用法: build_k1.sh [k1 参数...]

封装 `k1 build`：同步 robo_k1 源码与 extra_source → WSL colcon 交叉编译 → 校验桌面 ZIP。
不带参数等价于 `k1 build`；也支持 `--packages-up-to`、`--packages-select`、`--workspace`、`--zip`、`--clean` 等参数。
环境变量 K1_CROSS_HOME 可指定交叉环境根目录（默认 $HOME/k1-cross）。
EOF
  if [[ -x "$K1" ]]; then
    exec "$K1" --help
  fi
  exit 0
fi
[[ -x "$K1" ]] || { echo "未找到 k1 工具: $K1；请先运行 setup_cross_env.sh" >&2; exit 1; }
export K1_CROSS_HOME="$ENV_ROOT"
if [[ $# -eq 0 ]]; then
  set -- build
fi
case "$1" in
  build|sync|config) cmd=("$@") ;;
  *) cmd=(build "$@") ;;
esac

start_epoch="$(date +%s)"
"$K1" "${cmd[@]}"

if [[ "${cmd[0]}" != "build" ]]; then
  exit 0
fi

zip_path="$(K1_CROSS_HOME="$ENV_ROOT" "$K1" config | sed -n 's/^ZIP: //p' | head -n 1)"
if [[ -z "$zip_path" || ! -f "$zip_path" ]]; then
  echo "构建命令返回成功，但未找到 ZIP: ${zip_path:-<未配置>}" >&2
  exit 1
fi
mtime="$(stat -c %Y "$zip_path")"
if (( mtime + 5 < start_epoch )); then
  echo "警告: ZIP 修改时间为 $(date -d "@$mtime" '+%F %T')，早于本次构建开始时间；请检查是否输出了新包。" >&2
fi
size="$(stat -c %s "$zip_path")"
windows_path="$(wslpath -w "$zip_path" 2>/dev/null || printf '%s' "$zip_path")"
echo "ZIP: $zip_path"
echo "Windows: $windows_path"
echo "大小: $size 字节"
