"""Keep Docker names for discovery and immutable IDs for control."""

import re
import subprocess


def check_run_args(args) -> None:
    """A sandbox must leave an existing container with the same name alone."""
    if any(arg.split("=", 1)[0] == "--replace" for arg in args):
        raise ValueError("Remove --replace from sandbox.run_args. It could stop an existing "
                         "container with the same name. Choose a free name instead.")


def create(argv: list[str]) -> str:
    """Claim a new container before attaching. A name conflict owns nothing."""
    result = subprocess.run(argv, capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(result.stderr.strip()[-1000:] or f"docker create exited {result.returncode}")
    cid = result.stdout.strip()
    if not re.fullmatch("[0-9a-f]{64}", cid):
        raise RuntimeError("Docker did not return a full container ID. Check docker ps -a.")
    return cid


def remove(cid: str) -> bool:
    result = subprocess.run(["docker", "rm", "-f", cid], capture_output=True, text=True)
    if result.returncode and "No such container" not in result.stderr:
        raise RuntimeError(f"could not remove {cid}: {result.stderr.strip()}. Check docker info.")
    return result.returncode == 0


def attach(argv: list[str], **kwargs) -> tuple[str, subprocess.Popen]:
    """Keep the attached CLI's streams and signals connected to this exact container."""
    cid = create(argv)
    try:
        stdin = ["-i"] if kwargs.get("stdin") == subprocess.PIPE else []
        return cid, subprocess.Popen(["docker", "start", "-a", *stdin, cid], **kwargs)
    except BaseException:
        remove(cid)
        raise
