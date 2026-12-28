#!/usr/bin/env bash
# Shared helpers for the K1Muse board-side helper scripts.
# Source this file from board/*.sh: source "$(dirname "$0")/lib/common.sh"

K1_BOARD_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
K1_CROSS_DIR="$(cd -- "$K1_BOARD_DIR/.." && pwd)"
K1_REPO_ROOT="$(cd -- "$K1_CROSS_DIR/../.." && pwd)"
K1_SOURCE_ROOT="$K1_REPO_ROOT/2.上位机/源码文件"
K1_BOARD_CONFIG_DIR="$K1_REPO_ROOT/2.上位机/板端配置"

log()  { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*"; }
warn() { printf '[%s] WARN: %s\n' "$(date +%H:%M:%S)" "$*" >&2; }
die()  { printf '[%s] ERROR: %s\n' "$(date +%H:%M:%S)" "$*" >&2; exit 1; }

have_cmd() { command -v "$1" >/dev/null 2>&1; }

k1_user_home() {
  if [[ -n "${K1_USER_HOME:-}" ]]; then
    printf '%s\n' "$K1_USER_HOME"
  elif [[ -n "${SUDO_USER:-}" && "${SUDO_USER}" != "root" ]]; then
    getent passwd "$SUDO_USER" | cut -d: -f6
  else
    printf '%s\n' "$HOME"
  fi
}

k1_user_name() {
  if [[ -n "${SUDO_USER:-}" && "${SUDO_USER}" != "root" ]]; then
    printf '%s\n' "$SUDO_USER"
  else
    id -un
  fi
}

k1_chown_cache() {
  local user home
  user="$(k1_user_name)"
  home="$(k1_user_home)"
  if [[ "${EUID}" -eq 0 && -n "${user}" && "${user}" != "root" ]]; then
    chown -R "${user}:${user}" "$@" 2>/dev/null || true
  fi
}

require_root() {
  if [[ "${EUID}" -ne 0 ]]; then
    die "需要 root 权限，请使用 sudo bash \"$0\" $* 运行。"
  fi
}

init_log() {
  local name="$1" home dir
  home="$(k1_user_home)"
  dir="${K1_LOG_DIR:-$home/k1-build-logs}"
  mkdir -p "$dir"
  K1_LOG_FILE="$dir/${name}_$(date +%Y%m%d_%H%M%S).log"
  exec > >(tee -a "$K1_LOG_FILE") 2>&1
  log "日志: $K1_LOG_FILE"
}

sha256_file() {
  sha256sum "$1" | awk '{print $1}'
}

# Create a timestamped binary cache directory that works for both root and user runs.
k1_cache_dir() {
  local home
  home="$(k1_user_home)"
  printf '%s\n' "${K1_DEPS_DIR:-$home/k1-deps}"
}

# Apply a patch once. The patch must already be relative to DIR (git-style -p1).
apply_patch_once() {
  local dir="$1" patch_file="$2"
  [[ -d "$dir" ]] || die "补丁目标目录不存在: $dir"
  [[ -f "$patch_file" ]] || die "补丁文件不存在: $patch_file"
  if patch --dry-run -R -p1 -d "$dir" -s -f < "$patch_file" >/dev/null 2>&1; then
    log "补丁已应用，跳过: $(basename "$patch_file")"
    return 0
  fi
  if ! patch --dry-run -p1 -d "$dir" -s -f < "$patch_file" >/dev/null 2>&1; then
    die "补丁无法应用（源码版本不符或已有冲突）: $(basename "$patch_file") -> $dir"
  fi
  patch -p1 -d "$dir" -s -f < "$patch_file"
  log "已应用补丁: $(basename "$patch_file")"
}

# Download URL to a file atomically with retries; skips when a non-empty file exists.
download_file() {
  local url="$1" dest="$2"
  if [[ -s "$dest" ]]; then
    log "使用已缓存下载: $dest"
    return 0
  fi
  mkdir -p "$(dirname "$dest")"
  local part="${dest}.part.$$"
  log "下载: $url"
  curl -fL --retry 3 --retry-delay 2 --connect-timeout 20 -o "$part" "$url" \
    || { rm -f "$part"; die "下载失败: $url"; }
  mv -f "$part" "$dest"
}

# Fetch a pinned GitHub archive into DIR, stripping its top-level directory.
fetch_source_archive() {
  local name="$1" url="$2" dest="$3"
  if [[ -f "$dest/.k1-source-ok" && "${K1_FORCE_SOURCE:-0}" != "1" ]]; then
    log "源码已存在，跳过下载: $name"
    return 0
  fi
  local archive="$DEPS_ROOT/archives/${name}.tar.gz"
  download_file "$url" "$archive"
  local tmp="${dest}.tmp.$$"
  rm -rf "$tmp"
  mkdir -p "$tmp"
  log "解压源码: $name"
  tar -xzf "$archive" -C "$tmp" --strip-components=1
  rm -rf "$dest"
  mv "$tmp" "$dest"
  touch "$dest/.k1-source-ok"
}

# Verify one file against optional size and sha256. Empty expected values are skipped.
verify_file() {
  local path="$1" size="${2:-}" sha="${3:-}"
  [[ -f "$path" ]] || return 1
  if [[ -n "$size" ]]; then
    local actual_size
    actual_size="$(stat -c %s "$path")"
    [[ "$actual_size" == "$size" ]] || return 1
  fi
  if [[ -n "$sha" ]]; then
    [[ "$(sha256_file "$path")" == "$sha" ]] || return 1
  fi
  return 0
}
