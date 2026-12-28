#!/usr/bin/env python3
"""Install or verify the official model files declared in board/manifests/models.json."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

DEFAULT_CONFIG_ROOT = Path(__file__).resolve().parents[4] / '2.上位机' / '源码文件' / 'config'
DEFAULT_MANIFEST = Path(__file__).resolve().parent.parent / 'manifests' / 'models.json'


def log(message):
    print('[models] ' + message, flush=True)


def sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for block in iter(lambda: handle.read(4 * 1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def check_file(path, size=None, digest=None):
    if not path.is_file():
        return False
    if size is not None and path.stat().st_size != int(size):
        return False
    if digest and sha256(path) != digest:
        return False
    return True


def run(command):
    log('+ ' + ' '.join(str(x) for x in command))
    subprocess.run(command, check=True)


def download(url, destination):
    destination.parent.mkdir(parents=True, exist_ok=True)
    part = destination.with_name(destination.name + '.part.%d' % os.getpid())
    log('download ' + url)
    try:
        subprocess.run([
            'curl', '-fL', '--retry', '3', '--retry-delay', '2',
            '--connect-timeout', '20', '-o', str(part), url], check=True)
        part.replace(destination)
    finally:
        if part.exists():
            part.unlink()


def target_path(config_root, rel):
    return config_root / rel


def install_file(item, config_root, cache, force):
    destination = target_path(config_root, item['path'])
    if not force and check_file(destination, item.get('size'), item.get('sha256')):
        log('OK (已存在) ' + item['path'])
        return True
    cached = cache / 'files' / (item['id'] + '-' + Path(item['path']).name)
    if not check_file(cached, item.get('size'), item.get('sha256')):
        if cached.exists():
            cached.unlink()
        download(item['url'], cached)
    if not check_file(cached, item.get('size'), item.get('sha256')):
        raise RuntimeError('下载文件校验失败: ' + str(cached))
    destination.parent.mkdir(parents=True, exist_ok=True)
    if destination.exists():
        destination.chmod(0o644)
    shutil.copyfile(cached, destination)
    if not check_file(destination, item.get('size'), item.get('sha256')):
        raise RuntimeError('安装后校验失败: ' + str(destination))
    log('OK (已安装) ' + item['path'])
    return True


def install_tar(item, config_root, cache, force):
    dest_dir = target_path(config_root, item['dest_dir'])
    expected = item.get('files', [])
    if not force and all(check_file(dest_dir / f['name'], f.get('size'), f.get('sha256')) for f in expected):
        log('OK (已存在) ' + item['dest_dir'])
        return True
    archive = cache / 'archives' / item['archive_name']
    if not archive.is_file() or (item.get('archive_sha256') and sha256(archive) != item['archive_sha256']):
        if archive.exists():
            archive.unlink()
        download(item['url'], archive)
    if item.get('archive_sha256') and sha256(archive) != item['archive_sha256']:
        raise RuntimeError('归档校验失败: ' + str(archive))
    dest_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='k1-models-', dir=str(dest_dir.parent)) as temp:
        temp_path = Path(temp)
        log('extract ' + str(archive))
        subprocess.run(['tar', '-xzf', str(archive), '-C', temp], check=True)
        for expected_file in expected:
            name = expected_file['name']
            matches = list(temp_path.rglob(name))
            if not matches:
                raise RuntimeError('归档缺少文件: ' + name)
            source = matches[0]
            if len(matches) > 1:
                direct = temp_path / name
                source = direct if direct.is_file() else source
            destination = dest_dir / name
            part = destination.with_name(destination.name + '.part')
            shutil.copyfile(source, part)
            part.replace(destination)
            if not check_file(destination, expected_file.get('size'), expected_file.get('sha256')):
                raise RuntimeError('解压文件校验失败: ' + str(destination))
            log('OK ' + str(Path(item['dest_dir']) / name))
    return True


def install_git(item, config_root, cache, force):
    dest_dir = target_path(config_root, item['dest_dir'])
    expected = item.get('files', [])
    if not force and all(check_file(dest_dir / f['name'], f.get('size'), f.get('sha256')) for f in expected):
        log('OK (已存在) ' + item['dest_dir'])
        return True
    repo = cache / 'git' / item['id']
    if not (repo / '.git').is_dir():
        repo.parent.mkdir(parents=True, exist_ok=True)
        run(['git', 'clone', item['url'], str(repo)])
    commit = item.get('commit')
    if commit:
        try:
            run(['git', '-C', str(repo), 'checkout', '--force', commit])
        except subprocess.CalledProcessError:
            run(['git', '-C', str(repo), 'fetch', 'origin', commit])
            run(['git', '-C', str(repo), 'checkout', '--force', commit])
    run(['git', '-C', str(repo), 'lfs', 'install', '--local'])
    run(['git', '-C', str(repo), 'lfs', 'pull'])
    dest_dir.mkdir(parents=True, exist_ok=True)
    for expected_file in expected:
        name = expected_file['name']
        source = repo / name
        if not source.is_file():
            raise RuntimeError('git 仓库缺少文件: ' + name)
        destination = dest_dir / name
        part = destination.with_name(destination.name + '.part')
        shutil.copyfile(source, part)
        part.replace(destination)
        if not check_file(destination, expected_file.get('size'), expected_file.get('sha256')):
            raise RuntimeError('git 文件校验失败: ' + str(destination)
                               + '（请确认 git-lfs 已拉取且工作区未做 CRLF 转换）')
        log('OK ' + str(Path(item['dest_dir']) / name))
    return True


def check_item(item, config_root):
    missing = []
    if item['kind'] == 'file':
        destination = target_path(config_root, item['path'])
        if not check_file(destination, item.get('size'), item.get('sha256')):
            missing.append(item['path'])
    else:
        dest_dir = target_path(config_root, item['dest_dir'])
        for expected_file in item.get('files', []):
            destination = dest_dir / expected_file['name']
            if not check_file(destination, expected_file.get('size'), expected_file.get('sha256')):
                missing.append(str(Path(item['dest_dir']) / expected_file['name']))
    return missing


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument('--config-root', type=Path, default=DEFAULT_CONFIG_ROOT,
                        help='上位机源码根下的 config 目录')
    parser.add_argument('--cache', type=Path, default=None,
                        help='下载缓存目录（默认 <k1-deps>/cache/models）')
    parser.add_argument('--check', action='store_true', help='只读校验，不联网、不写文件')
    parser.add_argument('--force', action='store_true', help='忽略已存在文件并重新下载')
    parser.add_argument('--only', action='append', default=[], help='只处理指定 id，可重复')
    args = parser.parse_args()

    manifest = json.loads(args.manifest.read_text(encoding='utf-8'))
    items = manifest['items']
    if args.only:
        wanted = set(args.only)
        items = [item for item in items if item['id'] in wanted]
        unknown = wanted - {item['id'] for item in items}
        if unknown:
            parser.error('未知模型 id: ' + ', '.join(sorted(unknown)))
    config_root = args.config_root.resolve()

    if args.check:
        missing = []
        for item in items:
            item_missing = check_item(item, config_root)
            if item_missing:
                missing.extend(item_missing)
                for path in item_missing:
                    print('MISSING ' + path)
            else:
                print('OK ' + item['id'])
        if missing:
            log('缺少或校验不一致的模型文件: %d 个' % len(missing))
            return 1
        log('全部模型文件校验通过。')
        return 0

    cache = args.cache or (Path(os.environ.get('HOME', str(Path.home()))) / 'k1-deps' / 'cache' / 'models')
    cache.mkdir(parents=True, exist_ok=True)
    handlers = {'file': install_file, 'tar': install_tar, 'git': install_git}
    for item in items:
        handler = handlers.get(item['kind'])
        if not handler:
            raise RuntimeError('未知 kind: ' + item['kind'])
        handler(item, config_root, cache, args.force)
    log('模型安装/校验完成。')
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (RuntimeError, OSError, subprocess.CalledProcessError, KeyError, json.JSONDecodeError) as error:
        print('[models] ERROR: ' + str(error), file=sys.stderr)
        sys.exit(1)
