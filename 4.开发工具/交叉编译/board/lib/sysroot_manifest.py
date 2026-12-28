#!/usr/bin/env python3
"""Write the sysroot export manifest (JSON) and dpkg package list (TSV)."""
import argparse
import json
import platform
from pathlib import Path
import subprocess
import sys
import time


def command_output(command):
    try:
        return subprocess.check_output(command, text=True, stderr=subprocess.DEVNULL).strip()
    except (OSError, subprocess.CalledProcessError):
        return ''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--name', required=True)
    parser.add_argument('--format', required=True, choices=('zst', 'gz', 'tar'))
    parser.add_argument('--archive-name', required=True)
    parser.add_argument('--archive-bytes', type=int, required=True)
    parser.add_argument('--archive-sha256', required=True)
    parser.add_argument('--roots-file', type=Path, required=True)
    parser.add_argument('--excludes-file', type=Path, required=True)
    parser.add_argument('--required-file', type=Path, required=True)
    parser.add_argument('--ai-sdk-rel', required=True)
    parser.add_argument('--manifest-output', type=Path, required=True)
    parser.add_argument('--packages-output', type=Path, required=True)
    args = parser.parse_args()

    roots = [line.strip() for line in args.roots_file.read_text(encoding='utf-8').splitlines() if line.strip()]
    excludes = [line.strip() for line in args.excludes_file.read_text(encoding='utf-8').splitlines() if line.strip()]
    required = {}
    for line in args.required_file.read_text(encoding='utf-8').splitlines():
        if not line.strip():
            continue
        rel, size, digest = line.split('\t')
        required[rel] = {'size': int(size), 'sha256': digest}

    packages = command_output(['dpkg-query', '-W', '-f=${binary:Package}\t${Version}\t${Architecture}\n'])
    args.packages_output.write_text(packages if packages else '# dpkg-query unavailable on this host\n', encoding='utf-8')

    metadata = {
        'snapshot': args.name,
        'created_at': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
        'hostname': platform.node(),
        'uname': list(platform.uname()),
        'os_release': Path('/etc/os-release').read_text(encoding='utf-8') if Path('/etc/os-release').is_file() else '',
        'python': command_output(['python3', '--version']),
        'gcc': command_output(['gcc', '-dumpfullversion']),
        'glibc': (command_output(['ldd', '--version']).splitlines() or [''])[0],
        'archive': {
            'file': args.archive_name,
            'format': args.format,
            'bytes': args.archive_bytes,
            'sha256': args.archive_sha256,
        },
        'archive_roots': roots,
        'archive_excludes': excludes,
        'required_files': required,
        'ai_sdk_staging': args.ai_sdk_rel,
        'notes': [
            'Read-only snapshot of development libraries installed on the board.',
            'No /boot, device tree, user models, VNC settings, SSH keys or network config included.',
            'WSL prepare_sysroot.py converts absolute links and rewrites CMake target prefixes.',
        ],
    }
    args.manifest_output.write_text(json.dumps(metadata, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    return 0


if __name__ == '__main__':
    sys.exit(main())
