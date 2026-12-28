"""Retain three real launches' binary traces. Never remove the launch logs."""

import fcntl
import os
from pathlib import Path
import re
import stat
import struct

RUN = re.compile(r'\d{4}(?:-\d{2}){5}-\d{6}-.+-\d+')
SEGMENT = re.compile(r'(controller|hardware|wbc_replay)\.\d{5,}\.bin')
TYPES = {'controller': 1, 'hardware': 2, 'wbc_replay': 3}
KEEP = 3


def _owned(path, kind):
    info = path.lstat()
    return info.st_uid == os.getuid() and kind(info.st_mode)


def _inspect(directory):
    """Require a real launch snapshot, its exact trace path and native headers."""
    run = directory.parent
    config, log = run / 'real-controllers.yaml', run / 'launch.log'
    if not (RUN.fullmatch(run.name) and _owned(run, stat.S_ISDIR)
            and _owned(directory, stat.S_ISDIR) and _owned(config, stat.S_ISREG)
            and _owned(log, stat.S_ISREG)):
        return None
    with config.open('rb') as stream:
        snapshot = stream.read(65536)
    if (b'custom_dog_control/NmpcWbcController' not in snapshot or
            b'\n    hardware_mode: real\n' not in snapshot):
        return None
    with log.open('rb') as stream:
        if b'Cycle trace: ' + os.fsencode(directory) + b';' not in stream.read(16384):
            return None
    files = {}
    has_records = False
    for path in directory.iterdir():
        match = SEGMENT.fullmatch(path.name)
        if not match or not _owned(path, stat.S_ISREG):
            return None
        with path.open('rb') as stream:
            info = os.fstat(stream.fileno())
            header = stream.read(64)
        if len(header) != 64 or info.st_nlink != 1:
            return None
        magic, version, size, record, kind, endian = struct.unpack_from('<8sHHIII', header)
        if ((magic, version, size, kind, endian) !=
                (b'DGCYCL01', 1, 64, TYPES[match[1]], 0x01020304) or not record):
            return None
        has_records |= info.st_size >= 64 + record
        files[path.name] = (info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns)
    return (has_records, files) if files else None


def _open_traces():
    """Protect native writers and readers, including those outliving launch."""
    active = set()
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            if proc.stat().st_uid != os.getuid():
                continue
            for fd in (proc / 'fd').iterdir():
                try:
                    target = os.readlink(fd)
                except FileNotFoundError:
                    continue
                if '/cycle-trace/' in target:
                    active.add(Path(target).parent)
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
    return active


def prune(root, *, apply=False):
    """Return candidate directories and bytes. Only touch closed, recognized traces."""
    root = Path(root)
    if not root.is_absolute() or root.resolve() != root or not _owned(root, stat.S_ISDIR):
        raise ValueError('Unsafe ROS log root')
    fd = os.open(root, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        active = _open_traces()
        expired = {}
        kept = 0
        for run in sorted(root.iterdir(), reverse=True):
            if not RUN.fullmatch(run.name):
                continue
            directory = run / 'cycle-trace'
            if directory in active:
                continue
            try:
                info = _inspect(directory)
            except (FileNotFoundError, PermissionError):
                continue
            if info is None:
                continue
            has_records, files = info
            if has_records and kept < KEEP:
                kept += 1
                continue
            expired[directory] = sum(entry[2] for entry in files.values())
            if apply and _inspect(directory) == info:
                for name in files:
                    (directory / name).unlink()
                directory.rmdir()
        return expired
    finally:
        os.close(fd)


def prepare(directory):
    """Catch up after an unclean exit, before opening any new trace files."""
    try:
        # The new empty directory has no trace headers and cannot displace
        # the last good run if launch subsequently fails.
        if directory.name == 'cycle-trace' and RUN.fullmatch(directory.parent.name):
            prune(directory.parent.parent, apply=True)
    except (OSError, ValueError) as error:
        print(f'启动前跳过旧逐周期记录清理，保留已有文件。{error}', flush=True)


def finish(directory):
    # Run after the controller has stopped, outside the real-time path.
    try:
        if directory.exists() and _inspect(directory):
            prune(directory.parent.parent, apply=True)
    except (OSError, ValueError) as error:
        print(f'保留现有逐周期记录，清理未完成：{error}', flush=True)
