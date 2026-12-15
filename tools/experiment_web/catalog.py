"""Experiment catalog and path rules for the local web service.

The service never accepts a filesystem path from a browser. A run selector is
one validated directory name under the canonical records root, and layout
identities are chosen by this service. This module owns the checks that keep
that true, plus the catalog cache that avoids re-reading unchanged runs.
"""

from __future__ import annotations

import os
import threading
from pathlib import Path
from typing import Callable


class CatalogError(ValueError):
    """A selector or root that the service refuses."""


def canonical_records_root(path: Path | str) -> Path:
    root = Path(path).expanduser()
    try:
        resolved = root.resolve(strict=True)
    except (OSError, RuntimeError) as error:
        raise CatalogError(f"the records root is not readable: {error}") from error
    if not resolved.is_dir():
        raise CatalogError(f"the records root is not a directory: {resolved}")
    return resolved


def valid_run_id(value: str) -> bool:
    """A run selector is one exact directory name under the records root."""

    if not isinstance(value, str) or not value or value in {".", ".."}:
        return False
    if "/" in value or "\\" in value or "\x00" in value:
        return False
    if Path(value).is_absolute():
        return False
    return len(value.encode("utf-8")) <= 255


def resolve_run_directory(root: Path, selector: str) -> Path:
    """Resolve one run selector under a canonical root.

    Only a plain directory name is accepted; a path separator, an absolute
    path, ``..`` or a symlink that leaves the root is refused. The HTTP layer
    does not use this function in normal operation - run ids are opaque - but
    the tooling and the tests use it to prove the same rule the bridge applies.
    """

    if not selector or selector in {".", ".."}:
        raise CatalogError("the run selector is empty or relative")
    if "/" in selector or "\\" in selector or "\x00" in selector:
        raise CatalogError("the run selector is not a single directory name")
    if Path(selector).is_absolute():
        raise CatalogError("the run selector is not a single directory name")
    candidate = (root / selector).resolve(strict=False)
    try:
        candidate.relative_to(root)
    except ValueError as error:
        raise CatalogError("the run selector leaves the records root") from error
    if candidate.parent != root or candidate.name != selector:
        raise CatalogError("the run selector is not a direct child directory")
    return candidate


class CatalogCache:
    """Reuse the bridge catalog until the run directories actually change.

    The signature is one directory enumeration plus the metadata/index stats of
    every direct child. Unchanged entries are never parsed again; a new run,
    removed run, or replaced metadata/index invalidates the cached reply.
    """

    def __init__(
        self,
        root: Path | str,
        query: Callable[[dict], dict],
    ) -> None:
        self.root = canonical_records_root(root)
        self._query = query
        self._lock = threading.Lock()
        self._reply: dict | None = None
        self._cached_signature: object = None

    def _signature(self) -> object:
        entries = []
        try:
            with os.scandir(self.root) as iterator:
                for entry in iterator:
                    if not entry.is_dir(follow_symlinks=False):
                        continue
                    stats: list[object] = []
                    for name in ("meta.json", "index.json"):
                        try:
                            status = os.stat(self.root / entry.name / name)
                            stats.append(
                                (
                                    status.st_ino,
                                    status.st_size,
                                    status.st_mtime_ns,
                                    status.st_ctime_ns,
                                )
                            )
                        except OSError:
                            stats.append(None)
                    entries.append((entry.name, tuple(stats)))
        except OSError as error:
            return ("error", str(error))
        entries.sort()
        return tuple(entries)

    def snapshot(self) -> dict:
        with self._lock:
            signature = self._signature()
            if self._reply is not None and signature == self._cached_signature:
                return self._reply
            reply = self._query({"op": "describe"})
            if reply.get("ok"):
                self._reply = reply
                self._cached_signature = signature
            return reply


def paginate(
    items: list, continuation: str | None, limit: int = 100
) -> tuple[list, str | None]:
    """Return one bounded page and the continuation of the next one."""

    if limit < 1:
        raise CatalogError("the page size must be positive")
    limit = min(limit, 100)
    offset = 0
    if continuation:
        if not continuation.isdigit():
            raise CatalogError("the continuation is not a decimal offset")
        offset = int(continuation)
    page = items[offset : offset + limit]
    next_offset = offset + len(page)
    return page, (str(next_offset) if next_offset < len(items) else None)
