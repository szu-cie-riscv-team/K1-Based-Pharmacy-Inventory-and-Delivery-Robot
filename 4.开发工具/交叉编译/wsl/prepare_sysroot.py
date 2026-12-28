#!/usr/bin/env python3
"""Extract and prepare a K1 board sysroot archive for cross compilation under WSL."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time

ARCHIVE_SUFFIXES = ('.tar.zst', '.tar.gz', '.tgz', '.tar')
CMAKE_PREFIX_PATTERN = re.compile(
    r'(?P<boundary>[\s";(])(?P<path>/(?:usr/(?:local|lib|include|share)'
    r'|opt/(?:ros/humble|opencv-spacemit|k1muse-deps)'
    r'|home/[A-Za-z0-9._-]+/AI_SDK/ai-sdk/output/staging))(?=/|[";\s)])')
BASE_REQUIRED = [
    'usr/include/stdio.h',
    'usr/include/python3.12/Python.h',
    'usr/lib/riscv64-linux-gnu/crt1.o',
    'usr/lib/riscv64-linux-gnu/libc.so',
    'usr/lib/riscv64-linux-gnu/libc.so.6',
    'usr/lib/ld-linux-riscv64-lp64d.so.1',
    'usr/lib/riscv64-linux-gnu/libstdc++.so.6',
    'usr/lib/riscv64-linux-gnu/libpython3.12.so',
    'usr/lib/riscv64-linux-gnu/libyaml-cpp.so',
    'usr/lib/riscv64-linux-gnu/libQt5Core.so',
    'usr/share/cmake/nanoflann/nanoflannConfig.cmake',
    'opt/ros/humble/share/rclcpp/cmake/rclcppConfig.cmake',
    'opt/ros/humble/lib/librclcpp.so',
    'opt/ros/humble/share/vision_msgs/cmake/vision_msgsConfig.cmake',
    'opt/ros/humble/share/robot_localization/package.xml',
    'opt/ros/humble/share/nav2_bringup/package.xml',
    'opt/ros/humble/share/slam_toolbox/package.xml',
    'usr/include/onnxruntime_cxx_api.h',
    'usr/include/spacemit_ort_env.h',
    'usr/lib/libonnxruntime.so',
    'usr/lib/libspacemit_ep.so',
    'opt/opencv-spacemit/include/opencv4/opencv2/core.hpp',
    'opt/opencv-spacemit/lib/libopencv_core.so',
    'opt/k1muse-deps/sherpa-onnx/1.13.1/lib/libsherpa-onnx-core.a',
    'opt/k1muse-deps/sherpa-onnx/1.13.1/lib/cmake/K1MuseSherpa/K1MuseSherpaConfig.cmake',
    'opt/k1muse-deps/sherpa-onnx/1.13.1/include/sherpa-onnx/csrc/keyword-spotter.h',
    'usr/local/lib/librealsense2.so',
    'usr/local/lib/cmake/realsense2/realsense2Config.cmake',
    'usr/local/include/librealsense2/rs.hpp',
    'usr/include/llama.h',
    'usr/include/llama-cpp.h',
    'usr/lib/libllama.so',
    'usr/lib/libllama-common.so',
    'usr/lib/libggml.so',
    'usr/lib/libggml-base.so',
    'usr/lib/libggml-cpu.so',
    'usr/lib/libggml-spacemit.so',
]
AI_SDK_REQUIRED = [
    'include/asr_service.h',
    'include/vad_service.h',
    'lib/libasr.a',
    'lib/libstt.a',
    'lib/libsensevoice.a',
    'lib/libzipformer.a',
    'lib/libvad.a',
    'lib/libsilero_vad.a',
    'lib/libkaldi-native-fbank-core.a',
    'lib/libkissfft-float.a',
]


def log(message):
    print('[prepare-sysroot] ' + message, flush=True)


def sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for block in iter(lambda: handle.read(4 * 1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def default_name(archive):
    name = archive.name
    for suffix in ARCHIVE_SUFFIXES:
        if name.endswith(suffix):
            return name[:-len(suffix)]
    return archive.stem


def read_sidecar(archive):
    sidecar = Path(str(archive) + '.sha256')
    if not sidecar.is_file():
        raise RuntimeError('缺少 sha256 sidecar: ' + str(sidecar))
    first = sidecar.read_text(encoding='utf-8', errors='replace').split()
    if not first or not re.fullmatch(r'[0-9a-fA-F]{64}', first[0]):
        raise RuntimeError('sha256 sidecar 内容格式错误: ' + str(sidecar))
    return first[0].lower()


def extract(archive, destination):
    log('解压 ' + str(archive) + ' -> ' + str(destination))
    if archive.name.endswith(('.tar.zst', '.tzst')):
        command = ['tar', '--zstd', '-xf', str(archive), '-C', str(destination), '--no-same-owner']
    elif archive.name.endswith(('.tar.gz', '.tgz')):
        command = ['tar', '-xzf', str(archive), '-C', str(destination), '--no-same-owner']
    elif archive.name.endswith('.tar'):
        command = ['tar', '-xf', str(archive), '-C', str(destination), '--no-same-owner']
    else:
        raise RuntimeError('不支持的归档后缀（需要 .tar.zst/.tar.gz/.tar）: ' + archive.name)
    subprocess.run(command, check=True)


def relocate_symlinks(sysroot):
    changes = []
    absolute_relinked = []
    for directory, dirs, files in os.walk(sysroot, followlinks=False):
        for name in dirs + files:
            path = Path(directory) / name
            if not path.is_symlink():
                continue
            original = os.readlink(path)
            rel_parent = path.parent.relative_to(sysroot)
            if original.startswith('/'):
                target = sysroot / original.lstrip('/')
                relative = os.path.relpath(target, path.parent)
                path.unlink()
                path.symlink_to(relative)
                changes.append({'path': str(path.relative_to(sysroot)),
                                'original': original, 'prepared': relative})
                absolute_relinked.append(path)
                continue
            # Lexical escape check for relative links.
            lexical = os.path.normpath(os.path.join(str(rel_parent), original))
            if lexical == '..' or lexical.startswith('../') or os.path.isabs(lexical):
                raise RuntimeError('软链接越出 sysroot: ' + str(path.relative_to(sysroot)) + ' -> ' + original)
    broken_optional = []
    for path in absolute_relinked:
        if path.exists():
            continue
        name = path.name
        rel = str(path.relative_to(sysroot))
        essential = ('.so' in name or name.endswith('.a')
                     or rel.startswith(('usr/bin/', 'usr/sbin/', 'usr/local/bin/', 'usr/lib/', 'usr/local/lib/')))
        if essential:
            raise RuntimeError('绝对软链接改为相对后指向不存在目标: ' + rel)
        broken_optional.append(rel)
    if broken_optional:
        log('警告: %d 个非库/非可执行软链接在排除无关文档目录后悬空（保留相对链接）' % len(broken_optional))
    return changes


def validate_links(sysroot):
    invalid = []
    for directory, dirs, files in os.walk(sysroot, followlinks=False):
        for name in dirs + files:
            path = Path(directory) / name
            if not path.is_symlink():
                continue
            target = os.readlink(path)
            rel = str(path.relative_to(sysroot))
            resolved = path.resolve()
            if not resolved.is_relative_to(sysroot.resolve()):
                invalid.append({'path': rel, 'reason': 'escapes sysroot', 'target': target})
                continue
            if target.startswith('/'):
                invalid.append({'path': rel, 'reason': 'absolute link remains', 'target': target})
                continue
            if ('.so' in name or name.endswith('.a')) and not path.exists():
                invalid.append({'path': rel, 'reason': 'broken library link', 'target': target})
    return invalid


def relocate_cmake(sysroot):
    changed = []
    tops = ['opt/ros/humble', 'opt/opencv-spacemit', 'opt/k1muse-deps', 'usr/lib', 'usr/local', 'usr/share']
    home_stagings = [str(p.relative_to(sysroot)) for p in sysroot.glob('home/*/AI_SDK/ai-sdk/output/staging') if p.is_dir()]
    tops += home_stagings
    for top in tops:
        root = sysroot / top
        if not root.is_dir():
            continue
        for path in root.rglob('*.cmake'):
            rel = str(path.relative_to(sysroot))
            if rel.startswith('usr/share/cmake-') or path.is_symlink() or not path.is_file():
                continue
            try:
                original = path.read_text(encoding='utf-8')
            except UnicodeDecodeError:
                continue
            replacements = 0
            lines = []
            for line in original.splitlines(keepends=True):
                if not line.lstrip().startswith('#'):
                    line, count = CMAKE_PREFIX_PATTERN.subn(
                        lambda m: m.group('boundary') + '${CMAKE_SYSROOT}' + m.group('path'), line)
                    replacements += count
                lines.append(line)
            result = ''.join(lines)
            if result != original:
                path.write_text(result, encoding='utf-8')
                changed.append({'path': rel, 'replacements': replacements,
                                'before_sha256': hashlib.sha256(original.encode()).hexdigest(),
                                'after_sha256': hashlib.sha256(result.encode()).hexdigest()})
    return changed


def validate_required(sysroot):
    required = list(BASE_REQUIRED)
    ai_root = None
    candidates = [p for p in sysroot.glob('home/*/AI_SDK/ai-sdk/output/staging') if p.is_dir()]
    if not candidates:
        raise RuntimeError('缺少 AI SDK staging 目录（home/*/AI_SDK/ai-sdk/output/staging）')
    ai_root = candidates[0]
    for rel in AI_SDK_REQUIRED:
        required.append(str((ai_root / rel).relative_to(sysroot)))
    missing = []
    escaped = []
    root_resolved = sysroot.resolve()
    for rel in required:
        path = sysroot / rel
        if not path.is_file():
            missing.append(rel)
            continue
        if not path.resolve().is_relative_to(root_resolved):
            escaped.append(rel)
    if missing:
        raise RuntimeError('sysroot 缺少必需文件:\n  - ' + '\n  - '.join(missing))
    if escaped:
        raise RuntimeError('必需文件链接越出 sysroot: ' + ', '.join(escaped))
    return required, str(ai_root.relative_to(sysroot))


def read_target_python(sysroot):
    config = sysroot / 'usr/lib/python3.12/_sysconfigdata__riscv64-linux-gnu.py'
    if not config.is_file():
        raise RuntimeError('缺少目标 Python _sysconfigdata__riscv64-linux-gnu.py')
    namespace = {}
    exec(compile(config.read_text(encoding='utf-8'), str(config), 'exec'), namespace)
    keys = ['SOABI', 'EXT_SUFFIX', 'VERSION', 'LDLIBRARY', 'MULTIARCH']
    data = {key: namespace['build_time_vars'].get(key) for key in keys}
    if data['SOABI'] != 'cpython-312-riscv64-linux-gnu':
        raise RuntimeError('目标 Python SOABI 不符合预期: ' + str(data))
    return data


def write_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cross-home', type=Path,
                        default=Path(os.environ.get('K1_CROSS_HOME', '~/k1-cross')).expanduser(),
                        help='WSL 交叉环境根目录（默认 $K1_CROSS_HOME 或 ~/k1-cross）')
    parser.add_argument('--archive', type=Path, required=True, help='板端导出的 sysroot tar 文件')
    parser.add_argument('--name', default='', help='快照名（默认取自归档文件名）')
    parser.add_argument('--replace', action='store_true', help='替换同名快照（不影响其他快照）')
    args = parser.parse_args()

    cross_home = args.cross_home.expanduser().resolve()
    archive = args.archive.expanduser().resolve()
    if not archive.is_file():
        raise RuntimeError('归档不存在: ' + str(archive))
    if cross_home == Path('/') or str(cross_home).startswith('/mnt/'):
        raise RuntimeError('cross-home 必须位于 WSL Linux 文件系统，不能是 / 或 /mnt/*: ' + str(cross_home))
    name = args.name or default_name(archive)
    if not re.fullmatch(r'[A-Za-z0-9._-]+', name) or name in ('.', '..'):
        raise RuntimeError('快照名只允许字母、数字、点、下划线和连字符: ' + name)

    expected_sha = read_sidecar(archive)
    log('校验归档 SHA-256 ...')
    actual_sha = sha256(archive)
    if actual_sha != expected_sha:
        raise RuntimeError('归档 SHA-256 与 sidecar 不一致: ' + actual_sha + ' != ' + expected_sha)

    sysroots = cross_home / 'sysroots'
    sysroots.mkdir(parents=True, exist_ok=True)
    snapshot = sysroots / name
    metadata_dir = snapshot / '.k1-sysroot-metadata'
    prepared_marker = metadata_dir / 'prepared.json'
    if snapshot.exists():
        if prepared_marker.is_file() and not args.replace:
            prepared = json.loads(prepared_marker.read_text(encoding='utf-8'))
            if prepared.get('archive_sha256') == actual_sha:
                log('同名快照已准备完成，复用: ' + str(snapshot))
                switch_sysroot_link(cross_home, snapshot)
                print(json.dumps({'snapshot': str(snapshot), 'reused': True,
                                  'archive_sha256': actual_sha}, ensure_ascii=False, indent=2))
                return 0
        if not args.replace:
            raise RuntimeError('快照目录已存在且不完整或来源不同: ' + str(snapshot) + '（使用 --replace 重新解压）')
        log('替换同名快照: ' + str(snapshot))
        shutil.rmtree(snapshot)

    temp = sysroots / ('.' + name + '.tmp.' + str(os.getpid()))
    if temp.exists():
        shutil.rmtree(temp)
    temp.mkdir(parents=True)
    try:
        extract(archive, temp)
        if not (temp / 'usr/include/stdio.h').is_file():
            raise RuntimeError('归档内容不像板端 sysroot（缺 usr/include/stdio.h）')
        link_changes = relocate_symlinks(temp)
        cmake_changes = relocate_cmake(temp)
        required, ai_sdk_rel = validate_required(temp)
        target_python = read_target_python(temp)
        invalid = validate_links(temp)
        if invalid:
            sample = json.dumps(invalid[:10], ensure_ascii=False)
            raise RuntimeError('sysroot 链接校验失败（%d 项）: %s' % (len(invalid), sample))
        if snapshot.exists():
            shutil.rmtree(snapshot)
        temp.rename(snapshot)
    except Exception:
        shutil.rmtree(temp, ignore_errors=True)
        raise

    metadata_dir = snapshot / '.k1-sysroot-metadata'
    metadata_dir.mkdir(parents=True, exist_ok=True)
    write_json(metadata_dir / 'archive.json', {
        'archive_name': archive.name,
        'archive_bytes': archive.stat().st_size,
        'archive_sha256': actual_sha,
        'prepared_at': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
    })
    write_json(metadata_dir / 'symlink-relocations.json', link_changes)
    write_json(metadata_dir / 'cmake-relocations.json', cmake_changes)
    write_json(metadata_dir / 'target-python.json', target_python)
    summary = {
        'snapshot': str(snapshot),
        'archive_sha256': actual_sha,
        'ai_sdk_staging': ai_sdk_rel,
        'required_files_verified': len(required),
        'relocated_symlinks': len(link_changes),
        'cmake_files_changed': len(cmake_changes),
        'cmake_replacements': sum(item['replacements'] for item in cmake_changes),
        'target_python': target_python,
    }
    write_json(prepared_marker, summary)
    switch_sysroot_link(cross_home, snapshot)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


def switch_sysroot_link(cross_home, snapshot):
    link = cross_home / 'sysroot'
    if link.exists() and not link.is_symlink():
        raise RuntimeError('cross-home/sysroot 不是软链接，拒绝覆盖: ' + str(link))
    temp_link = cross_home / ('.sysroot.new.' + str(os.getpid()))
    if temp_link.exists() or temp_link.is_symlink():
        temp_link.unlink()
    temp_link.symlink_to(os.path.relpath(snapshot, cross_home))
    os.replace(temp_link, link)
    log('稳定链接已切换: ' + str(link) + ' -> ' + os.path.relpath(snapshot, cross_home))


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (RuntimeError, OSError, subprocess.CalledProcessError, ValueError) as error:
        print('[prepare-sysroot] ERROR: ' + str(error), file=sys.stderr)
        sys.exit(1)
