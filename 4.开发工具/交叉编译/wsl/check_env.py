#!/usr/bin/env python3
"""Check the WSL cross-compilation environment for K1Muse without running target binaries."""
import argparse
import configparser
import importlib.machinery
import importlib.util
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys

REQUIRED_SYSROOT_FILES = [
    'usr/include/stdio.h', 'usr/include/c++/13/string',
    'usr/lib/riscv64-linux-gnu/libc.so.6',
    'usr/lib/gcc/riscv64-linux-gnu/13/libstdc++.so',
    'usr/lib/riscv64-linux-gnu/libyaml-cpp.so',
    'usr/lib/riscv64-linux-gnu/libQt5Core.so',
    'usr/include/python3.12/Python.h',
    'usr/lib/riscv64-linux-gnu/libpython3.12.so',
    'opt/ros/humble/share/rclcpp/cmake/rclcppConfig.cmake',
    'opt/ros/humble/lib/librclcpp.so',
    'opt/ros/humble/share/vision_msgs/cmake/vision_msgsConfig.cmake',
    'opt/ros/humble/share/robot_localization/package.xml',
    'opt/ros/humble/share/nav2_bringup/package.xml',
    'opt/ros/humble/share/slam_toolbox/package.xml',
    'usr/include/onnxruntime_cxx_api.h', 'usr/include/spacemit_ort_env.h',
    'usr/lib/libonnxruntime.so', 'usr/lib/libspacemit_ep.so',
    'opt/opencv-spacemit/include/opencv4/opencv2/core.hpp',
    'opt/opencv-spacemit/lib/libopencv_core.so',
    'opt/k1muse-deps/sherpa-onnx/1.13.1/lib/libsherpa-onnx-core.a',
    'opt/k1muse-deps/sherpa-onnx/1.13.1/lib/cmake/K1MuseSherpa/K1MuseSherpaConfig.cmake',
    'opt/k1muse-deps/sherpa-onnx/1.13.1/include/sherpa-onnx/csrc/keyword-spotter.h',
    'usr/local/lib/librealsense2.so',
    'usr/local/lib/cmake/realsense2/realsense2Config.cmake',
    'usr/include/llama.h', 'usr/include/llama-cpp.h',
    'usr/lib/libllama.so', 'usr/lib/libllama-common.so',
    'usr/lib/libggml.so', 'usr/lib/libggml-base.so', 'usr/lib/libggml-cpu.so',
    'usr/lib/libggml-spacemit.so',
]
AI_SDK_FILES = [
    'include/asr_service.h', 'include/vad_service.h',
    'lib/libasr.a', 'lib/libstt.a', 'lib/libsensevoice.a', 'lib/libzipformer.a',
    'lib/libvad.a', 'lib/libsilero_vad.a',
    'lib/libkaldi-native-fbank-core.a', 'lib/libkissfft-float.a',
]
HOST_COMMANDS = ['cmake', 'make', 'rsync', 'ccache', 'colcon', 'unzip', 'zip',
                 'zstd', 'pkg-config', 'gcc', 'g++', 'git', 'patch', 'node', 'npm']
HOST_IMPORTS = ['ament_package', 'catkin_pkg', 'em', 'lark', 'numpy', 'yaml',
                'rosidl_adapter', 'rosidl_generator_c', 'rosidl_generator_cpp',
                'rosidl_generator_py', 'colcon_core']


def load_k1_tool(root):
    for candidate in (root / 'libexec' / 'k1.py', root / 'bin' / 'k1'):
        if candidate.is_file():
            loader = importlib.machinery.SourceFileLoader('k1_tool', str(candidate))
            spec = importlib.util.spec_from_loader('k1_tool', loader)
            module = importlib.util.module_from_spec(spec)
            loader.exec_module(module)
            return module
    raise RuntimeError('未找到 k1 工具: ' + str(root / 'bin' / 'k1'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cross-home', type=Path,
                        default=Path(os.environ.get('K1_CROSS_HOME', '~/k1-cross')).expanduser())
    parser.add_argument('--config', type=Path, default=None,
                        help='build-k1.ini（默认 <cross-home>/config/build-k1.ini）')
    parser.add_argument('--skip-config', action='store_true', help='只检查工具链与 sysroot，不检查 INI/source')
    args = parser.parse_args()
    root = args.cross_home.expanduser().resolve()
    config_path = args.config or (root / 'config' / 'build-k1.ini')
    errors = []

    def check(condition, message):
        if not condition:
            errors.append(message)
        return condition

    try:
        check(platform.machine() == 'x86_64', '主机必须为 x86_64，当前为 ' + platform.machine())
        os_release = {}
        if Path('/etc/os-release').is_file():
            for line in Path('/etc/os-release').read_text(encoding='utf-8').splitlines():
                if '=' in line:
                    key, value = line.split('=', 1)
                    os_release[key] = value.strip('"')
        check(os_release.get('ID') == 'ubuntu' and os_release.get('VERSION_ID') == '22.04',
              '需要 WSL Ubuntu 22.04，当前为 %s %s' % (os_release.get('ID'), os_release.get('VERSION_ID')))
        for command in HOST_COMMANDS:
            check(shutil.which(command) is not None, '缺少主机命令: ' + command)
        for command in ('qmake', 'moc', 'rcc', 'uic'):
            check((Path('/usr/lib/qt5/bin') / command).is_file(), '缺少主机 Qt5 工具: ' + command)
        check(Path('/opt/ros/humble/setup.bash').is_file(), '缺少主机 ROS 2 Humble: /opt/ros/humble/setup.bash')

        if not args.skip_config:
            check(config_path.is_file(), '配置文件不存在: ' + str(config_path))
            if config_path.is_file():
                config = configparser.ConfigParser(interpolation=None)
                config.read(config_path, encoding='utf-8')
                source = Path(os.path.expanduser(config['paths']['source']))
                check(source.is_dir(), 'INI source 目录不存在: ' + str(source))
                extra_value = config.get('paths', 'extra_source', fallback='').strip()
                if extra_value:
                    extra_source = Path(os.path.expanduser(extra_value))
                    check(extra_source.is_dir(), 'INI extra_source 目录不存在: ' + str(extra_source))
                workspace = Path(os.path.expanduser(config['paths']['workspace']))
                check(not str(workspace.resolve()).startswith('/mnt/'), 'INI workspace 不能位于 /mnt/*: ' + str(workspace))
                if source.is_dir():
                    check((source / 'k1muse_web' / 'web' / 'index.html').is_file(),
                          '前端产物缺失（在 apps/k1muse_web 执行 npm ci && npm run build）: '
                          + str(source / 'k1muse_web' / 'web' / 'index.html'))

        sysroot_link = root / 'sysroot'
        check(sysroot_link.is_symlink() and sysroot_link.resolve().is_dir(), 'sysroot 稳定链接缺失: ' + str(sysroot_link))
        check(root.is_dir() and sysroot_link.resolve().is_relative_to((root / 'sysroots').resolve()),
              'sysroot 必须指向 <cross-home>/sysroots/ 下的快照')
        sysroot = sysroot_link.resolve()
        for rel in REQUIRED_SYSROOT_FILES:
            path = sysroot / rel
            check(path.is_file() and path.resolve().is_relative_to(sysroot), 'sysroot 缺少或链接越界: ' + rel)
        ai_roots = [p for p in sysroot.glob('home/*/AI_SDK/ai-sdk/output/staging') if p.is_dir()]
        check(bool(ai_roots), 'sysroot 缺少 AI SDK staging（home/*/AI_SDK/ai-sdk/output/staging）')
        if ai_roots:
            for rel in AI_SDK_FILES:
                path = ai_roots[0] / rel
                check(path.is_file() and path.resolve().is_relative_to(sysroot), 'sysroot 缺少 AI SDK 文件: ' + rel)
            asr_header = ai_roots[0] / 'include' / 'asr_service.h'
            if asr_header.is_file():
                check('ep_intra_thread_affinity' in asr_header.read_text(encoding='utf-8', errors='replace'),
                      'AI SDK 头文件未包含 ep_intra_thread_affinity 补丁')

        toolchain = root / 'toolchains' / 'spacemit-toolchain-linux-glibc-x86_64-v1.2.4'
        cxx = toolchain / 'bin' / 'riscv64-unknown-linux-gnu-g++'
        check(cxx.is_file() and os.access(cxx, os.X_OK), '工具链编译器缺失: ' + str(cxx))

        if errors:
            raise RuntimeError('\n  - '.join(['环境检查未通过:'] + errors))

        module = load_k1_tool(root)
        env = module.cross_environment(root, root / 'check-overlay', 1)
        imported = subprocess.run(
            ['/usr/bin/python3', '-c', 'import ' + ','.join(HOST_IMPORTS)],
            env=env, capture_output=True, text=True)
        check(imported.returncode == 0, '主机 Python/ROS 构建包导入失败: ' + (imported.stderr.strip() or imported.stdout.strip()))
        if imported.returncode != 0:
            raise RuntimeError('环境检查未通过:\n  - ' + '\n  - '.join(errors))
        module.preflight(['k1muse_voice', 'k1muse_perception', 'k1muse_bringup', 'realsense2_camera'],
                         sysroot, [])
        compiler_version = subprocess.check_output([env['CXX'], '-dumpfullversion'], env=env, text=True).strip()
        target = subprocess.check_output([env['CXX'], '-dumpmachine'], env=env, text=True).strip()
        check(target.startswith('riscv64'), '编译器目标不是 riscv64: ' + target)
        if target.startswith('riscv64'):
            summary = {
                'cross_home': str(root),
                'sysroot': str(sysroot),
                'compiler': compiler_version,
                'target': target,
                'host_generators_and_target_dependencies': 'PASS',
            }
            if not args.skip_config:
                summary['config'] = str(config_path)
            print(json.dumps(summary, ensure_ascii=False, indent=2))
            return 0
        raise RuntimeError('环境检查未通过:\n  - ' + '\n  - '.join(errors))
    except (RuntimeError, OSError, subprocess.CalledProcessError, ValueError, KeyError) as error:
        print('检查失败: ' + str(error) + '\n请先运行 install_host_deps.sh / setup_cross_env.sh，并查看 README。',
              file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
