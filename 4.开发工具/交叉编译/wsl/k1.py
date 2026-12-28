#!/usr/bin/python3
"""Sync Windows sources, build with colcon for K1, and export a Unix ZIP."""
import argparse
import configparser
import fcntl
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import stat
import struct
import subprocess
import sys
import tempfile
import time
import zipfile


def run(args, **kwargs):
    print('+ ' + shlex.join(map(str, args)), flush=True)
    return subprocess.run(list(map(str, args)), check=True, **kwargs)


def linux_path(value):
    if re.match(r'^[A-Za-z]:[\\/]', value):
        value = subprocess.check_output(['wslpath', '-u', value], text=True).strip()
    return Path(value).expanduser().resolve()


def parallel_plan(jobs, workers, executor, package_count=None):
    """Share a total compiler-job budget across colcon's package workers."""
    if str(jobs).lower() == 'auto':
        jobs = len(os.sched_getaffinity(0)) if hasattr(os, 'sched_getaffinity') else (os.cpu_count() or 1)
    else:
        jobs = int(jobs)
    if jobs <= 0 or workers <= 0:
        raise ValueError('--jobs 和 --parallel-workers 必须大于 0（jobs 也可设为 auto）')
    workers = 1 if executor == 'sequential' else min(workers, jobs)
    if package_count is not None:
        workers = min(workers, package_count)
    return jobs, workers, max(1, jobs // workers)


def prepare_workspace(workspace, state, profile, packages, clean=False):
    """Commit cache identity before building, so a failure can resume safely."""
    removed = set(state.get('source_packages', [])) - set(packages)
    if clean or removed or (state.get('profile') and state['profile'] != profile):
        print('清理本工具生成的 build_k1/k1_install，避免缓存或旧包残留。', flush=True)
        for name in ('build_k1', 'k1_install'):
            path = workspace / name
            if path.exists():
                shutil.rmtree(path)
    path = workspace / '.k1-cross-workspace.json'
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps({'managed': True, 'profile': profile,
                                     'source_packages': packages}, indent=2))
    temporary.replace(path)


def colcon_arguments(args):
    """Keep colcon's package selectors and combine its CMake arguments."""
    forwarded, selection, cmake = [], [], []
    i = 0
    while i < len(args):
        arg = args[i]
        if arg in ('--symlink-install', '--build-base', '--install-base', '--log-base',
                   '--base-paths', '--paths') or any(arg.startswith(p + '=') for p in
                   ('--build-base', '--install-base', '--log-base', '--base-paths', '--paths')):
            raise ValueError(f'{arg} 由 k1 管理；源码路径使用 --source，工作区使用 --workspace。部署包使用复制安装。')
        if arg == '--cmake-args':
            i += 1
            while i < len(args) and not args[i].startswith('--'):
                cmake.append(args[i])
                i += 1
            continue
        forwarded.append(arg)
        if arg.startswith('--packages-') or arg == '--allow-overriding':
            selection.append(arg)
            i += 1
            while i < len(args) and not args[i].startswith('-'):
                forwarded.append(args[i])
                selection.append(args[i])
                i += 1
            continue
        i += 1
    return forwarded, selection, cmake


def cross_environment(root, install, jobs):
    env = os.environ.copy()
    for key in ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH',
                'PYTHONPATH', 'LD_LIBRARY_PATH', 'PYTHONHOME'):
        env.pop(key, None)
    env['K1_OVERLAY_PREFIX'] = str(install)
    script = 'source "$1" >/dev/null && /usr/bin/python3 -c "import os,json; print(json.dumps(dict(os.environ)))"'
    env = json.loads(subprocess.check_output(
        ['bash', '--noprofile', '--norc', '-c', script, 'k1-env', str(root / 'env-k1.sh')],
        env=env, text=True))
    env['MAKEFLAGS'] = f'-j{jobs}'
    env['CMAKE_BUILD_PARALLEL_LEVEL'] = str(jobs)
    return env


def list_packages(sources, build, env, selection=()):
    output = subprocess.check_output(['/usr/bin/colcon', 'list', '--ignore-user-meta',
        '--base-paths', *[str(s) for s in sources], '--build-base', str(build),
        '--names-only', *selection], env=env, text=True)
    return output.splitlines()


def preflight(packages, sysroot, cmake):
    """Report known target gaps, including nodes otherwise silently skipped."""
    missing = []
    if 'k1muse_voice' in packages:
        roots = [sysroot / 'usr', sysroot / 'usr/local',
                 sysroot / 'home/bianbu/AI_SDK/ai-sdk/output/staging']
        roots += list(sysroot.glob('home/*/AI_SDK/ai-sdk/output/staging'))
        for arg in cmake:
            if arg.startswith('-DSPACEMIT_AI_SDK_ROOT='):
                value = Path(arg.split('=', 1)[1])
                roots += [value, sysroot / str(value).lstrip('/')]
        for header in ('asr_service.h', 'vad_service.h'):
            if not any((p / 'include' / header).is_file() for p in roots):
                missing.append('语音 AI_SDK: ' + header)
    if 'realsense2_camera' in packages:
        configs = list(sysroot.glob('usr/**/realsense2Config.cmake'))
        configs += list(sysroot.glob('usr/**/realsense2-config.cmake'))
        configs += [Path(arg.split('=', 1)[1]) / 'realsense2Config.cmake'
                    for arg in cmake if arg.startswith('-Drealsense2_DIR=')]
        if not any(path.is_file() for path in configs):
            missing.append('RealSense: RISC-V librealsense2 开发 SDK / realsense2Config.cmake')
    index = sysroot / 'opt/ros/humble/share/ament_index/resource_index/packages'
    if 'k1muse_perception' in packages and 'vision_msgs' not in packages:
        configs = [sysroot / 'opt/ros/humble/share/vision_msgs/cmake/vision_msgsConfig.cmake']
        configs += [Path(arg.split('=', 1)[1]) / 'vision_msgsConfig.cmake'
                    for arg in cmake if arg.startswith('-Dvision_msgs_DIR=')]
        if not any(path.is_file() for path in configs):
            missing.append('感知消息依赖: vision_msgs（板端安装 ros-humble-vision-msgs 后同步到 sysroot）')
    if 'k1muse_bringup' in packages and 'robot_localization' not in packages and not (index / 'robot_localization').exists():
        missing.append('EKF 运行依赖: robot_localization（板端和 sysroot 尚未安装）')
    if missing:
        raise ValueError('缺少目标依赖，停止构建和打包：\n  - ' + '\n  - '.join(missing)
                         + '\n补齐依赖后重跑 k1 build；局部构建可用 --packages-select 或 --packages-up-to。')


def verify_outputs(install, packages):
    for pkg, binary in (('k1muse_voice', 'voice_input'), ('k1muse_perception', 'yolo_detector')):
        if pkg in packages and not (install / 'lib' / pkg / binary).is_file():
            raise ValueError(f'{pkg} 未生成 {binary}，不能把条件跳过的构建当作完整成功。')
    count = 0
    for path in install.rglob('*'):
        if path.is_symlink():
            if not path.resolve().is_relative_to(install) or not path.exists():
                raise ValueError('安装目录含无效或外部软链接: ' + str(path))
        elif path.is_file():
            with path.open('rb') as file:
                header = file.read(20)
            if header.startswith(b'\x7fELF'):
                machine = struct.unpack('<H' if header[5] == 1 else '>H', header[18:20])[0]
                if machine != 243:
                    raise ValueError('安装目录混入非 RISC-V ELF: ' + str(path))
                count += 1
    return count


def publish_zip(install, destination, sysroot, compression_level=1):
    """Preserve symlinks/modes and fix target prefixes only in archive content."""
    prefixes = sorted({str(sysroot), str(sysroot.resolve())}, key=len, reverse=True)
    destination.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=destination.name + '.', suffix='.part', dir=destination.parent)
    os.close(fd)
    try:
        with zipfile.ZipFile(temporary, 'w', zipfile.ZIP_DEFLATED, compresslevel=compression_level) as output:
            for path in sorted([install, *install.rglob('*')]):
                rel = path.relative_to(install.parent)
                if '__pycache__' in rel.parts or path.suffix in ('.pyc', '.pyo'):
                    continue
                mode = path.lstat().st_mode
                name = rel.as_posix() + ('/' if stat.S_ISDIR(mode) else '')
                info = zipfile.ZipInfo(name, time.localtime(max(path.lstat().st_mtime, 315532800))[:6])
                info.create_system = 3
                info.external_attr = mode << 16
                info.compress_type = zipfile.ZIP_DEFLATED
                info._compresslevel = compression_level
                if stat.S_ISLNK(mode):
                    output.writestr(info, os.readlink(path).encode())
                elif stat.S_ISDIR(mode):
                    output.writestr(info, b'')
                elif path.suffix in ('.cmake', '.sh', '.bash', '.zsh', '.dsv'):
                    content = path.read_bytes()
                    for prefix in prefixes:
                        content = content.replace(prefix.encode() + b'/', b'/')
                    output.writestr(info, content)
                else:
                    with path.open('rb') as source, output.open(info, 'w', force_zip64=True) as target:
                        shutil.copyfileobj(source, target)
        with zipfile.ZipFile(temporary) as archive:
            bad = archive.testzip()
            if bad:
                raise ValueError('ZIP 校验失败: ' + bad)
            if b'/opt/ros/humble' not in archive.read('k1_install/setup.bash'):
                raise ValueError('部署 ZIP 缺少板端 ROS underlay 路径')
        os.replace(temporary, destination)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def prepare_install(install, sysroot):
    prefixes = sorted({str(sysroot), str(sysroot.resolve())}, key=len, reverse=True)
    for name in ('setup.bash', 'setup.sh', 'setup.zsh'):
        path = install / name
        if path.is_file():
            content = path.read_text()
            for prefix in prefixes:
                content = content.replace(prefix + '/', '/')
            path.write_text(content)
    for path in install.rglob('*'):
        if path.is_symlink() and os.readlink(path).startswith('/'):
            target = path.resolve()
            if target.is_relative_to(install):
                path.unlink()
                path.symlink_to(os.path.relpath(target, path.parent))


def main():
    root = Path(os.environ.get('K1_CROSS_HOME', '~/k1-cross')).expanduser().resolve()
    parser = argparse.ArgumentParser(description='K1: 自动同步 Windows 源码 → WSL colcon 交叉编译 → 桌面 ZIP；其余参数传给 colcon build。')
    parser.add_argument('command', choices=('build', 'sync', 'config'))
    parser.add_argument('--config', default=str(root / 'config/build-k1.ini'))
    parser.add_argument('--source', help='本次源码目录，支持 Windows 路径或 WSL 路径')
    parser.add_argument('--extra-source', help='附带第三方 ROS 包源码目录（同步到独立 src_extra，不混入主 src）')
    parser.add_argument('--workspace', help='本次 WSL 工作区目录')
    parser.add_argument('--zip', dest='zip_output', help='本次 ZIP 输出文件')
    parser.add_argument('--jobs', help='所有包合计的编译并行预算；auto 使用全部可用逻辑 CPU')
    parser.add_argument('--parallel-workers', type=int, help='同时构建的包数；默认 4')
    parser.add_argument('--executor', choices=('parallel', 'sequential'), help='默认 parallel，按依赖并行构建')
    parser.add_argument('--clean', action='store_true', help='同步后清理本工具的构建与安装目录，再完整重建')
    args, extra = parser.parse_known_args()
    config = configparser.ConfigParser(interpolation=None)
    if not config.read(args.config):
        raise ValueError('配置文件不存在: ' + args.config)
    source = linux_path(args.source or config['paths']['source'])
    extra_value = (args.extra_source if args.extra_source is not None
                   else config.get('paths', 'extra_source', fallback='')).strip()
    extra_source = linux_path(extra_value) if extra_value else None
    workspace = linux_path(args.workspace or config['paths']['workspace'])
    destination = linux_path(args.zip_output or config['paths']['zip'])
    job_budget = args.jobs if args.jobs is not None else config.get('build', 'jobs', fallback='auto')
    worker_budget = args.parallel_workers if args.parallel_workers is not None else config.getint('build', 'parallel_workers', fallback=4)
    executor = args.executor or config.get('build', 'executor', fallback='parallel')
    if executor not in ('parallel', 'sequential'):
        raise ValueError('executor 必须为 parallel 或 sequential')
    jobs, workers, package_jobs = parallel_plan(job_budget, worker_budget, executor)
    cache = config.getboolean('build', 'ccache', fallback=True)
    compression = config.getint('build', 'zip_level', fallback=1)
    if not 0 <= compression <= 9:
        raise ValueError('zip_level 必须在 0–9 之间')
    if args.command == 'config':
        print(f'配置: {args.config}\n源码: {source}\n附带源码: {extra_source or "(未配置)"}\n工作区: {workspace}\nZIP: {destination}\n总线程预算: {jobs}\n执行器: {executor}\n并行包数上限: {workers}\n每包编译线程: {package_jobs}\nccache: {cache}\nZIP 压缩级别: {compression}')
        return
    if not source.is_dir():
        raise ValueError('源码目录不存在: ' + str(source))
    if extra_source is not None and not extra_source.is_dir():
        raise ValueError('附带源码目录不存在: ' + str(extra_source))
    src = workspace / 'src'
    extra_src = workspace / 'src_extra'
    if source == src or source.is_relative_to(src) or src.is_relative_to(source):
        raise ValueError('源码与同步目标不能相同或互相包含')
    if extra_source is not None:
        if extra_source in (src, extra_src) or extra_source.is_relative_to(src) or src.is_relative_to(extra_source):
            raise ValueError('附带源码不能位于主源码或同步目录内')
        if extra_source.is_relative_to(extra_src) or extra_src.is_relative_to(extra_source):
            raise ValueError('附带源码与同步目录不能互相包含')
    if workspace.is_relative_to(Path('/mnt')):
        raise ValueError('工作区应位于 WSL Linux 文件系统，例如 ~/ros2_ws')
    forwarded, selection, custom_cmake = colcon_arguments(extra)
    workspace.mkdir(parents=True, exist_ok=True)
    with (workspace / '.k1-build.lock').open('w') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError('此工作区已有 k1 命令运行')
        state_path = workspace / '.k1-cross-workspace.json'
        state = json.loads(state_path.read_text()) if state_path.exists() else {}
        if not state and any(p.exists() for p in (src, extra_src, workspace / 'build_k1', workspace / 'k1_install')):
            raise ValueError('工作区已有非本工具管理的文件，请选择一个空的 --workspace')
        if not state:
            state_path.write_text(json.dumps({'managed': True}, indent=2))
        sync_args = ['rsync', '-a', '--no-owner', '--no-group', '--delete-delay', '--stats',
                     '--exclude=.git', '--exclude=__pycache__', '--exclude=*.pyc',
                     '--exclude=.pytest_cache']
        src.mkdir(exist_ok=True)
        print('[1/3] rsync 源码到 ' + str(src), flush=True)
        run(sync_args + [str(source) + '/', str(src) + '/'])
        if extra_source is not None:
            extra_src.mkdir(exist_ok=True)
            print('[1/3] rsync 附带源码到 ' + str(extra_src), flush=True)
            run(sync_args + [str(extra_source) + '/', str(extra_src) + '/'])
        if args.command == 'sync':
            return
        build, install, log = (workspace / n for n in ('build_k1', 'k1_install', 'log_k1'))
        env = cross_environment(root, install, package_jobs)
        sysroot = Path(env['K1_SYSROOT'])
        base_paths = [src] + ([extra_src] if extra_source is not None else [])
        packages = list_packages(base_paths, build, env, selection)
        all_packages = list_packages(base_paths, build, env)
        if not packages:
            raise ValueError('没有选中可编译的包')
        jobs, workers, package_jobs = parallel_plan(job_budget, worker_budget, executor, len(packages))
        env['MAKEFLAGS'] = f'-j{package_jobs}'
        env['CMAKE_BUILD_PARALLEL_LEVEL'] = str(package_jobs)
        cache_args = []
        if cache:
            launcher = shutil.which('ccache', path=env['PATH'])
            if not launcher:
                raise ValueError('启用的 ccache 尚未安装：sudo apt-get install ccache')
            env['CCACHE_DIR'] = str(root / 'cache/ccache')
            env['CCACHE_MAXSIZE'] = '10G'
            cache_args = ['-DCMAKE_C_COMPILER_LAUNCHER=' + launcher,
                          '-DCMAKE_CXX_COMPILER_LAUNCHER=' + launcher]
        else:
            cache_args = ['-DCMAKE_C_COMPILER_LAUNCHER=', '-DCMAKE_CXX_COMPILER_LAUNCHER=']
        preflight(packages, sysroot, custom_cmake)
        profile = {'source': str(source), 'extra_source': str(extra_source) if extra_source is not None else '',
                   'sysroot': str(sysroot.resolve()), 'toolchain': env['SPACEMIT_TOOLCHAIN']}
        prepare_workspace(workspace, state, profile, all_packages, args.clean)
        cmake = ['-DCMAKE_BUILD_TYPE=' + config.get('build', 'type', fallback='Release'),
                 '-DBUILD_TESTING=OFF', *cache_args, *custom_cmake,
                 '-DCMAKE_TOOLCHAIN_FILE=' + env['K1_TOOLCHAIN_FILE']]
        print(f'[2/3] 交叉编译 {len(packages)} 个包；总预算 {jobs}，最多 {workers} 包 × 每包 {package_jobs} 线程', flush=True)
        parallel_args = ['--parallel-workers', str(workers)] if executor == 'parallel' else []
        command = ['/usr/bin/colcon', '--log-base', log, 'build', '--ignore-user-meta',
            '--base-paths', *[str(p) for p in base_paths], '--build-base', build,
            '--install-base', install, '--merge-install', '--executor', executor,
            *parallel_args, *forwarded, '--cmake-args', *cmake]
        run(command, cwd=workspace, env=env)
        prepare_install(install, sysroot)
        count = verify_outputs(install, packages)
        index = install / 'share/colcon-core/packages'
        installed = sorted(p.name for p in index.iterdir())
        manifest = {'built_at': time.strftime('%Y-%m-%dT%H:%M:%S%z'), 'source': str(source),
                    'extra_source': str(extra_source) if extra_source is not None else None,
                    'selected_packages': packages, 'installed_packages': installed,
                    'elf_architecture': 'riscv64', 'elf_files_checked': count,
                    'parallel_build': {'jobs': jobs, 'workers': workers, 'jobs_per_package': package_jobs},
                    'target_ros_prefix': '/opt/ros/humble'}
        (install / 'k1-build.json').write_text(json.dumps(manifest, indent=2, ensure_ascii=False))
        print('[3/3] 打包并校验 ZIP（保留 Linux 权限与软链接）', flush=True)
        publish_zip(install, destination, sysroot, compression)
        print(f'完成。安装目录: {install}\nZIP: {destination}\n日志: {log}', flush=True)


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        print('k1: ' + str(error), file=sys.stderr)
        sys.exit(error.returncode if isinstance(error, subprocess.CalledProcessError) else 1)
