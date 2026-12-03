"""Recover a manual session's saved evidence and matched config on the Pi host."""

import datetime
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

FILES = {"arm_calibration.yaml", "arm_lifecycle.json"}
EVIDENCE = "manual-candidates.json"
PENDING = "manual-pending.json"


def atomic_copy(path, content):
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix=f".{path.name}.", delete=False) as stream:
        temporary = Path(stream.name)
        try:
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())
            stream.close()
            os.replace(temporary, path)
        finally:
            temporary.unlink(missing_ok=True)


def flush_directory(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def synchronize(container, remote, config):
    # Older deployments won't have a manual state directory yet.
    subprocess.run(["docker", "exec", container, "mkdir", "-p", remote], check=True)
    with tempfile.TemporaryDirectory() as snapshot:
        subprocess.run(["docker", "cp", f"{container}:{remote}/.", snapshot], check=True, stdout=subprocess.DEVNULL)
        staging = Path(snapshot)
        evidence = staging / EVIDENCE
        pending = staging / PENDING
        if evidence.exists():
            atomic_copy(config / EVIDENCE, evidence.read_bytes())
        if not pending.exists():
            return
        transaction = json.loads(pending.read_text())
        before, after = transaction["before"], transaction["after"]
        if set(before) != FILES or set(after) != FILES:
            raise ValueError("Invalid manual config transaction")
        for name in FILES:
            current = (config / name).read_bytes()
            if current not in (before[name].encode(), after[name].encode()):
                raise ValueError(f"{name} changed on the host. Resolve the manual config transaction before startup.")
        stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%S")
        backup_root = config / "backups"
        backup_root.mkdir(exist_ok=True)
        backup = Path(tempfile.mkdtemp(dir=backup_root, prefix=f"manual-{stamp}-"))
        for name in FILES:
            atomic_copy(backup / name, before[name].encode())
        for directory in (backup, backup_root, config):
            flush_directory(directory)
        for name in FILES:
            atomic_copy(config / name, after[name].encode())
        flush_directory(config)
        subprocess.run(["docker", "exec", container, "rm", "--", f"{remote}/{PENDING}"], check=True)
        print(f"Published calibration and lifecycle. Original configuration: {backup}")


if __name__ == "__main__":
    try:
        synchronize(sys.argv[1], sys.argv[2], Path(sys.argv[3]))
    except (ValueError, OSError, subprocess.CalledProcessError) as exc:
        sys.exit(f"Manual configuration sync: {exc}")
