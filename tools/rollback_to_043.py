#!/usr/bin/env python3
"""Restore the exact released T5 0.1.43, backing up current files first."""
import argparse
from datetime import datetime, timezone
import hashlib
from pathlib import Path
import shutil
import tempfile


TREES = ('src/go1_navigation', 'diagnostics', 'tests')
FILES = ('README.md', 'tools/install_recovery_update.py')


def regular_files(root):
    return sorted(p for p in root.rglob('*')
                  if p.is_file() and '__pycache__' not in p.parts and p.suffix != '.pyc')


def rollback(target, payload):
    target = Path(target).expanduser().resolve()
    payload = Path(payload).resolve()
    if target == payload or target in payload.parents or payload in target.parents:
        raise ValueError('Extract the rollback into /tmp, outside the target repository')
    if not (target/'src/go1_navigation/config/nav2.yaml').is_file():
        raise ValueError('Target is not an existing T5 solution repository')
    # Validate all restored bytes before changing the target.
    manifest = {}
    for line in (payload/'SHA256SUMS').read_text().splitlines():
        digest, name = line.split('  ', 1)
        manifest[name] = digest
    restored = [p for tree in TREES for p in regular_files(payload/tree)]
    restored += [payload/name for name in FILES]
    for p in restored:
        name = p.relative_to(payload).as_posix()
        if hashlib.sha256(p.read_bytes()).hexdigest() != manifest.get(name):
            raise ValueError('Payload checksum mismatch: '+name)
    # Refuse paths that could redirect restoration or its backup outside this repo.
    for name in (*TREES, *FILES, 'docs', 'tools', 'src'):
        path = target/name
        if path.is_symlink() or (path.exists() and not path.resolve().is_relative_to(target)):
            raise ValueError('Target path must remain inside repository: '+name)
    docs = target/'docs'
    docs.mkdir(exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    backup = Path(tempfile.mkdtemp(prefix='before_rollback_to_0.1.43-'+stamp+'-', dir=docs))
    names = (*TREES, *FILES, 'SHA256SUMS')
    for name in names:
        source = target/name
        if not source.exists():
            continue
        dest = backup/name
        dest.parent.mkdir(parents=True, exist_ok=True)
        if source.is_dir():
            shutil.copytree(source, dest, symlinks=True,
                            ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
        else:
            shutil.copy2(source, dest)
    # Replace entire T5 trees: copying over the top leaves newer modules active.
    for tree in TREES:
        dest = target/tree
        if dest.exists():
            shutil.rmtree(dest)
        shutil.copytree(payload/tree, dest,
                        ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
    for name in FILES:
        dest = target/name
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(payload/name, dest)
    for name in ('tools/rollback_to_043.py', 'docs/T5_ROLLBACK_TO_0.1.43.md'):
        shutil.copy2(payload/name, target/name)
    for p in restored:
        name = p.relative_to(payload).as_posix()
        if hashlib.sha256((target/name).read_bytes()).hexdigest() != manifest[name]:
            raise RuntimeError('Restored file mismatch: '+name+'; backup: '+str(backup))
    tracked = regular_files(target/'src')
    tracked += [p for directory in ('diagnostics', 'tests', 'tools')
                for p in regular_files(target/directory)]
    tracked += [target/'README.md']
    (target/'SHA256SUMS').write_text(''.join(
        hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.relative_to(target).as_posix()+'\n'
        for p in sorted(tracked)))
    print('Restored exact released T5 0.1.43: code, configuration, diagnostics and tests.')
    print('Newer T5 modules removed. T4, Dockerfile and entrypoint were not modified.')
    print('Previous files saved in', backup)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target', required=True)
    args = parser.parse_args()
    rollback(args.target, Path(__file__).resolve().parents[1])
