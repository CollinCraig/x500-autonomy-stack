"""Console server options: where tiles and logs live on this machine.

Every path here is outside the source tree by default, so running the console
never changes the repository.
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

TILE_CACHE_ENV = "X500_TILE_CACHE"
TILE_UPSTREAM_ENV = "X500_TILE_UPSTREAM"
LOGS_DIR_ENV = "X500_LOGS_DIR"
BINLOG_ENV = "X500_BINLOG_RS"


def default_tile_cache_dir() -> Path:
    """Tile cache location: X500_TILE_CACHE, or a folder in the user cache directory."""
    override = os.environ.get(TILE_CACHE_ENV)
    if override:
        return Path(override)
    base = os.environ.get("XDG_CACHE_HOME")
    root = Path(base) if base else Path.home() / ".cache"
    return root / "x500-console" / "tiles"


@dataclass(frozen=True)
class ConsoleOptions:
    # On-disk tile cache. None uses default_tile_cache_dir().
    tile_cache_dir: Path | None = None
    # Operator-provided tile URL template with {z}, {x} and {y}. None (the
    # default) means the console never asks another server for a tile.
    tile_upstream: str | None = None
    # Folder that holds one sub-folder per recorded session. None uses the
    # parent of the running session directory, or ./sessions.
    sessions_root: Path | None = None
    # Extra folders that are searched for DataFlash .bin logs.
    logs_dirs: tuple[Path, ...] = ()
    # Path of the binlog-rs command line tool. None looks at X500_BINLOG_RS
    # and then at PATH.
    binlog_path: str | None = None
    # Shared console token (see console/security.py). None uses
    # X500_CONSOLE_TOKEN, else a random token generated when the app is made.
    token: str | None = None
    # Host names, besides this machine's own names and IP literals, that the
    # console answers to. "*" disables the Host check.
    allowed_hosts: tuple[str, ...] = ()

    def resolved_tile_cache_dir(self) -> Path:
        return self.tile_cache_dir or default_tile_cache_dir()

    def resolved_tile_upstream(self) -> str | None:
        return self.tile_upstream or os.environ.get(TILE_UPSTREAM_ENV) or None

    def resolved_sessions_root(self, session_dir: Path | None = None) -> Path:
        if self.sessions_root is not None:
            return self.sessions_root
        if session_dir is not None:
            return Path(session_dir).parent
        return Path("sessions")

    def resolved_logs_dirs(self, session_dir: Path | None = None) -> tuple[Path, ...]:
        folders = list(self.logs_dirs)
        override = os.environ.get(LOGS_DIR_ENV)
        if override:
            folders.append(Path(override))
        folders.append(self.resolved_sessions_root(session_dir) / "logs")
        seen: list[Path] = []
        for folder in folders:
            if folder not in seen:
                seen.append(folder)
        return tuple(seen)
