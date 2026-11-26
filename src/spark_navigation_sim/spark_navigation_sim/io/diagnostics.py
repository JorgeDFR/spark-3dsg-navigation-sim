"""Export requested runtime diagnostics and show failures before scratch is removed."""

import os
import sys
from pathlib import Path
from shutil import copytree


def export_diagnostics(source: Path, output: Path, category: str, name: str) -> None:
    if os.environ.get("SPARK_DIAGNOSTICS") != "1":
        return
    destination = output / "diagnostics" / category / name

    def ignore(_directory, names):
        return set(names) & {"cache", "config", ".gz", ".ignition", "mesa_shader_cache"}

    try:
        copytree(source, destination, ignore=ignore)
    except OSError as error:
        print(f"Could not save diagnostics to {destination}: {error}", file=sys.stderr, flush=True)
    else:
        print(f"Diagnostics saved to {destination}", flush=True)


def show_log_tails(directory: Path) -> None:
    for path in sorted(directory.rglob("*.log")):
        try:
            with path.open("rb") as stream:
                stream.seek(max(0, path.stat().st_size - 4096))
                lines = stream.read().decode(errors="replace").strip().splitlines()
        except OSError:
            continue
        if lines:
            print(f"\n{path.relative_to(directory)}", *lines[-25:], sep="\n", file=sys.stderr, flush=True)
