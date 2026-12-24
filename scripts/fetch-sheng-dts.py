#!/usr/bin/env python3
"""Fetch only the pinned sheng DTS include closure, then compile it."""
import concurrent.futures
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import posixpath
import re
import subprocess
import shutil
import time
import urllib.error
import urllib.request

COMMIT = '42f3b40c702abbc37c3a04c95af008cd283aeaf3'
REPOSITORY = 'https://github.com/ianchb/sm8550-mainline'
BASE = f'https://raw.githubusercontent.com/ianchb/sm8550-mainline/{COMMIT}/'
ROOT = Path('.cache/linux-dts')
BOARD = 'arch/arm64/boot/dts/qcom/sm8550-xiaomi-sheng.dts'
INCLUDE = re.compile(r'^\s*#\s*include\s*([<"])([^>"\n]+)[>"]', re.M)


def seed_via_sparse_git():
    """Pre-populate .cache/linux-dts in one git pack request to avoid raw.githubusercontent.com HTTP 429."""
    if (ROOT / BOARD).exists():
        return
    repo = ROOT / '.git-seed'
    try:
        if repo.exists():
            shutil.rmtree(repo)
        repo.mkdir(parents=True, exist_ok=True)
        subprocess.run(['git', 'init', '-q'], cwd=repo, check=True)
        subprocess.run(['git', 'remote', 'add', 'origin', f'{REPOSITORY}.git'], cwd=repo, check=True)
        subprocess.run(['git', 'sparse-checkout', 'init', '--cone'], cwd=repo, check=True)
        subprocess.run(['git', 'sparse-checkout', 'set', 'arch/arm64/boot/dts/qcom', 'include/dt-bindings'],
                       cwd=repo, check=True)
        subprocess.run(['git', 'fetch', '--depth', '1', '--filter=blob:none', 'origin', COMMIT],
                       cwd=repo, check=True)
        subprocess.run(['git', 'checkout', '-q', 'FETCH_HEAD'], cwd=repo, check=True)
        for rel in ('arch/arm64/boot/dts/qcom', 'include/dt-bindings'):
            src = repo / rel
            dst = ROOT / rel
            if src.is_dir():
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copytree(src, dst, symlinks=True, dirs_exist_ok=True)
    except Exception as exc:
        print(f'Warning: sparse git DTS seed failed ({exc}); falling back to raw HTTP with retry')
    finally:
        shutil.rmtree(repo, ignore_errors=True)


def http_get_with_retry(url, retries=6):
    token = os.environ.get('GITHUB_TOKEN') or os.environ.get('GH_TOKEN')
    headers = {'User-Agent': 'UniXNU-fuxi-CI'}
    if token:
        headers['Authorization'] = f'Bearer {token}'
    for attempt in range(retries):
        req = urllib.request.Request(url, headers=headers)
        try:
            with urllib.request.urlopen(req, timeout=30) as resp:
                return resp.read()
        except urllib.error.HTTPError as exc:
            if exc.code not in (429, 500, 502, 503, 504) or attempt + 1 >= retries:
                raise
            retry_after = exc.headers.get('Retry-After') if exc.headers else None
            delay = int(retry_after) if (retry_after and retry_after.isdigit()) else min(30, 2 << attempt)
            time.sleep(delay)
        except urllib.error.URLError:
            if attempt + 1 >= retries:
                raise
            time.sleep(min(30, 2 << attempt))


def fetch(name):
    destination = ROOT / name
    if not destination.exists() and not destination.is_symlink():
        data = http_get_with_retry(BASE + name)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes(data)
    data = (os.readlink(destination).encode() if destination.is_symlink()
            else destination.read_bytes())
    dependencies = set()
    text = data.decode()
    if re.fullmatch(r'(\.\./)+[\w/.,+-]+\s*', text):
        target = posixpath.normpath(str(PurePosixPath(name).parent / text.strip()))
        if target.startswith('../'):
            raise ValueError('Source symlink escapes the source tree')
        if not destination.is_symlink():
            destination.unlink()
            destination.symlink_to(text.strip())
        return name, hashlib.sha256(data).hexdigest(), {target}
    for opening, include in INCLUDE.findall(text):
        if opening == '<':
            dependencies.add('include/' + include)
        else:
            dependencies.add(str(PurePosixPath(name).parent / include))
    return name, hashlib.sha256(data).hexdigest(), dependencies


if __name__ == '__main__':
    seed_via_sparse_git()
    pending = {BOARD}
    hashes = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as executor:
        while pending:
            results = list(executor.map(fetch, sorted(pending)))
            pending = set()
            for name, digest, dependencies in results:
                hashes[name] = digest
                pending |= dependencies
            pending -= hashes.keys()
    (ROOT / 'sources.json').write_text(json.dumps({
        'repository': REPOSITORY, 'commit': COMMIT, 'sha256': hashes,
    }, indent=2) + '\n')
    output = Path('build/sheng')
    output.mkdir(parents=True, exist_ok=True)
    preprocessed = output / 'sheng.preprocessed.dts'
    with preprocessed.open('w') as stream:
        subprocess.run(['clang', '-E', '-P', '-nostdinc', '-undef', '-D__DTS__',
                        '-x', 'assembler-with-cpp', '-I', str(ROOT / 'include'),
                        str(ROOT / BOARD)], stdout=stream, check=True)
    with (output / 'dtc.log').open('w') as log:
        subprocess.run(['dtc', '-I', 'dts', '-O', 'dtb', '-o',
                        str(output / 'sheng.dtb'), str(preprocessed)],
                       stderr=log, check=True)
    adreno = Path('build/adreno-firmware')
    adreno.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(output / 'sheng.dtb', adreno / 'sheng.dtb')
    print(f'Compiled sheng.dtb from {len(hashes)} source files at {COMMIT}')
