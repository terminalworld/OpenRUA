"""Local simulator assets, as copied into a Docker build context."""

import hashlib
from pathlib import Path
import shutil
import stat

ignore = shutil.ignore_patterns("__pycache__", ".venv*", "*.pyc")


def assets_digest(root: Path) -> str:
    """Follow links like copytree. Count each alias and stop on parent loops."""
    def visit(directory, parents):
        info = directory.stat()
        identity = info.st_dev, info.st_ino
        if identity in parents:
            raise ValueError(f"Directory link loops back to a parent at {directory}. Remove the loop before building.")
        digest = hashlib.sha256(b"directory\0")
        for entry in sorted(directory.iterdir()):
            if ignore(str(directory), [entry.name]):
                continue
            mode = entry.stat().st_mode
            digest.update(entry.name.encode() + b"\0")
            digest.update(str(stat.S_IMODE(mode)).encode() + b"\0")
            if stat.S_ISDIR(mode):
                digest.update(visit(entry, parents | {identity}))
            elif stat.S_ISREG(mode):
                content = hashlib.sha256(b"file\0")
                with entry.open("rb") as stream:
                    for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                        content.update(chunk)
                digest.update(content.digest())
            else:
                raise ValueError(f"Cannot copy {entry}. Use a regular file or directory.")
        return digest.digest()

    return visit(root, set()).hex()
