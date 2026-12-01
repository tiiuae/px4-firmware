"""Stable nonblocking OS locks and durable station counter allocation."""

from contextlib import contextmanager
import ctypes
import errno
import os
from pathlib import Path
import re
import tempfile


class BusyError(Exception):
    pass


@contextmanager
def station_lock(path):
    # Never remove/replace a lock file: every process must lock the same inode.
    with open(path, "a+b") as lock:
        if os.name == "nt":
            import msvcrt
            if os.fstat(lock.fileno()).st_size == 0:
                lock.write(b"\0")
                lock.flush()
            lock.seek(0)
            try:
                msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
            except OSError as exc:
                if exc.errno in (errno.EACCES, errno.EAGAIN, errno.EDEADLK):
                    raise BusyError("Another station process owns the lock") from exc
                raise
            try:
                yield
            finally:
                lock.seek(0)
                msvcrt.locking(lock.fileno(), msvcrt.LK_UNLCK, 1)
        else:
            import fcntl
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise BusyError("Another station process owns the lock") from exc
            try:
                yield
            finally:
                fcntl.flock(lock, fcntl.LOCK_UN)


def allocate_id(directory, diagnostic):
    """Save the next ID before returning the current ID, including on failures."""
    directory = Path(directory)
    with station_lock(directory / "counter.lock"):
        path = directory / "counter.txt"
        try:
            with path.open("rb") as state:
                raw = state.read(6)
        except FileNotFoundError:
            raw = b""
        if re.fullmatch(rb"[0-9a-f]{4}\n", raw):
            current = int(raw, 16)
        else:
            current = 0
            diagnostic("Counter missing/invalid; initializing at 0000")
        fd, temporary = tempfile.mkstemp(prefix=".counter-", dir=directory)
        try:
            with os.fdopen(fd, "wb") as state:
                state.write(f"{(current + 1) & 0xffff:04x}\n".encode("ascii"))
                state.flush()
                os.fsync(state.fileno())
            if os.name == "nt":
                # MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH.
                move = ctypes.WinDLL("kernel32", use_last_error=True).MoveFileExW
                move.argtypes = [ctypes.c_wchar_p, ctypes.c_wchar_p, ctypes.c_uint32]
                move.restype = ctypes.c_int
                if not move(temporary, str(path), 0x1 | 0x8):
                    raise ctypes.WinError(ctypes.get_last_error())
            else:
                os.replace(temporary, path)
                directory_fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
                try:
                    os.fsync(directory_fd)
                finally:
                    os.close(directory_fd)
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)
        return f"{current:04x}"
