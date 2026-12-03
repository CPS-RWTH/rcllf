# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""libclang setup for the node analyser: the parse-result cache and the
in-memory source overlay, compile flags and include paths from
``compile_commands.json``, the package and workspace roots, and the
TranslationUnit parse options.

Split out of ``clang_parser``, which re-exports the names other
modules and tests import from it.
"""

from __future__ import annotations

import json
import os
import re
import shlex
from pathlib import Path
from typing import Any

from colcon_lf.node_analysis.models import (
    NodeInfo,
)


# ---------------------------------------------------------------------------
# Module-level parse result cache (Phase 7.1)
# ---------------------------------------------------------------------------

# Keyed by (source path, -D flags): one file compiled with different
# definitions per executable (``#ifdef`` mains) parses to different nodes.
_parse_node_cache: dict[tuple[Path, tuple[str, ...]], NodeInfo] = {}


def _preorder(tu: Any) -> list[Any]:
    """Every cursor of translation unit *tu* in preorder, walked once per unit.

    parse_node's passes each scanned the whole unit, about 200k cursors once the
    ROS headers are in, so the tree walk cost more than the libclang parse.
    The passes now share one list. It is kept on the
    TranslationUnit object and goes away with it.
    """
    nodes = getattr(tu, "_rcllf_preorder", None)
    if nodes is None:
        nodes = list(tu.cursor.walk_preorder())
        tu._rcllf_preorder = nodes
    return nodes


# Files parse_node handed libclang as in-memory edits (a template base's
# concrete copy, template_bases.py): reads by byte offset must see the same text.
_source_overlay: dict[str, bytes] = {}


def _read_source_bytes(path: str | Path) -> bytes:
    """The bytes libclang parsed for *path*: the in-memory edit if any, else the file."""
    key = str(path)
    if key in _source_overlay:
        return _source_overlay[key]
    return Path(path).read_bytes()


def clear_parse_node_cache() -> None:
    """Clear the module-level ``parse_node()`` result cache."""
    _parse_node_cache.clear()


# ---------------------------------------------------------------------------
# Include path resolution
# ---------------------------------------------------------------------------

def _gcc_builtin_flags() -> list[str]:
    """Return -isystem flags for GCC built-in headers (stddef.h, etc.).

    The pip ``libclang`` package bundles its own libclang.so but not the GCC
    compiler built-in headers.  Without these, template-heavy code (like ROS2
    nodes) silently drops AST nodes when ``stddef.h`` is unresolvable.
    """
    candidates = [
        # GCC 13 on Ubuntu 24.04
        "/usr/lib/gcc/x86_64-linux-gnu/13/include",
        "/usr/lib/gcc/x86_64-linux-gnu/12/include",
        # aarch64
        "/usr/lib/gcc/aarch64-linux-gnu/13/include",
        "/usr/lib/gcc/aarch64-linux-gnu/12/include",
    ]
    result: list[str] = []
    for p in candidates:
        if Path(p).is_dir():
            result.append(f"-isystem{p}")
    return result


def _match_compile_entry(entry_file: str, cpp_path: Path, workspace_root: Path) -> bool:
    """Check if a compile_commands.json entry matches *cpp_path*.

    Handles path prefix mismatches when the workspace was built inside a
    Docker container (e.g. ``/workspace/...``) but analysis runs on the
    host filesystem (e.g. ``~/ws/src/<pkg>/...``).
    """
    entry_path = Path(entry_file)
    # Direct match (same filesystem)
    try:
        if entry_path.resolve() == cpp_path.resolve():
            return True
    except OSError:
        pass
    # Relative path match: strip workspace prefix from both sides
    # Common container prefixes used by Docker volumes
    container_prefixes = [Path("/workspace"), Path("/ws"), Path("/colcon_ws")]
    for prefix in [workspace_root] + container_prefixes:
        try:
            entry_rel = entry_path.relative_to(prefix)
        except ValueError:
            continue
        try:
            cpp_rel = cpp_path.relative_to(workspace_root)
        except ValueError:
            continue
        if entry_rel == cpp_rel:
            return True
    return False


def _rewrite_container_path(flag: str, workspace_root: Path) -> str:
    """Rewrite ``-I`` / ``-isystem`` paths from container to host filesystem.

    Only rewrites if the original path doesn't exist on disk (i.e. running
    outside the build container).
    """
    for opt in ("-I", "-isystem"):
        if flag.startswith(opt):
            path_part = flag[len(opt):]
            if Path(path_part).is_dir():
                return flag  # Path exists as-is, no rewrite needed
            for prefix in ("/workspace/", "/ws/", "/colcon_ws/"):
                if path_part.startswith(prefix):
                    rewritten = str(workspace_root / path_part[len(prefix):])
                    if Path(rewritten).is_dir():
                        return f"{opt}{rewritten}"
    return flag


_TARGET_DIR_RE = re.compile(r"CMakeFiles/([^/\\]+)\.dir/")


def _entry_tokens(entry: dict) -> list[str]:
    """The compiler words of a compile_commands.json entry.

    CMake writes ``command``; other generators write ``arguments``.
    """
    args = entry.get("arguments")
    if isinstance(args, list) and args:
        return [str(a) for a in args]
    return shlex.split(entry.get("command", ""))


def _entry_target(entry: dict) -> str | None:
    """The CMake target an entry compiles for, from its output object path."""
    out = entry.get("output", "")
    if not out:
        toks = _entry_tokens(entry)
        for i, tok in enumerate(toks):
            if tok == "-o" and i + 1 < len(toks):
                out = toks[i + 1]
                break
    m = _TARGET_DIR_RE.search(out)
    return m.group(1) if m else None


def _matching_compile_entries(cpp_path: Path, workspace_root: Path) -> list[dict]:
    """Every compile_commands.json entry of one package build that compiles *cpp_path*."""
    build_root = workspace_root / "build"
    if not build_root.is_dir():
        return []
    for pkg_build in build_root.iterdir():
        ccj = pkg_build / "compile_commands.json"
        if not ccj.exists():
            continue
        try:
            db = json.loads(ccj.read_text())
        except (json.JSONDecodeError, OSError):
            continue
        hits = [
            e for e in db
            if _match_compile_entry(e.get("file", ""), cpp_path, workspace_root)
        ]
        if hits:
            return hits
    return []


def _entry_defines(entry: dict) -> tuple[str, ...]:
    return tuple(sorted(t for t in _entry_tokens(entry) if t.startswith("-D")))


def _compile_variants(cpp_path: Path, workspace_root: Path) -> dict[str | None, tuple[str, ...]]:
    """``{target: -D flags}`` for every build target compiling *cpp_path*."""
    return {
        _entry_target(e): _entry_defines(e)
        for e in _matching_compile_entries(cpp_path, workspace_root)
    }


def _load_include_flags(
    cpp_path: Path,
    workspace_root: Path,
    target: str | None = None,
    extra_defines: list[str] | None = None,
) -> list[str]:
    """Return compiler ``-I``/``-D`` flags for *cpp_path*.

    Tries compile_commands.json in each package build directory first;
    falls back to auto-discovery from the install tree. A file several
    executables compile (``add_executable(a x.cpp)``,
    ``add_executable(b x.cpp)`` with ``target_compile_definitions(b ...)``)
    has one entry per target: the one of *target* is used, the first otherwise.
    *extra_defines* (``-DNAME`` words from the CMakeLists of *target*) are
    added when no compile_commands.json entry carries the target's own flags.
    """
    entries = _matching_compile_entries(cpp_path, workspace_root)
    if entries:
        entry = next(
            (e for e in entries if target is not None and _entry_target(e) == target),
            entries[0],
        )
        flags = _entry_tokens(entry)
        result: list[str] = []
        i = 0
        while i < len(flags):
            f = flags[i]
            if f.startswith("-I") or f.startswith("-D") or f.startswith("-std="):
                result.append(_rewrite_container_path(f, workspace_root))
            elif f == "-isystem":
                # -isystem <path> is two tokens; convert to -isystem<path>
                # libclang accepts -isystem as a combined flag
                if i + 1 < len(flags):
                    combined = f"-isystem{flags[i + 1]}"
                    result.append(_rewrite_container_path(combined, workspace_root))
                    i += 1
            elif f.startswith("-isystem"):
                result.append(_rewrite_container_path(f, workspace_root))
            i += 1
        # libclang (pip package) doesn't auto-discover GCC built-in
        # headers (stddef.h, etc.).  Add them so template-heavy ROS2
        # code parses correctly.
        result.extend(_gcc_builtin_flags())
        if extra_defines and not (
            target is not None and any(_entry_target(e) == target for e in entries)
        ):
            result.extend(d for d in extra_defines if d not in result)
        return result

    # Fallback: the package's own include/ first (what its CMakeLists passes
    # via include_directories), then all include dirs from the install tree.
    flags: list[str] = ["-std=c++17"]
    pkg_root = _package_root(cpp_path, workspace_root)
    if pkg_root is not None and (pkg_root / "include").is_dir():
        flags.append(f"-I{pkg_root / 'include'}")
    install_root = workspace_root / "install"
    if install_root.is_dir():
        for inc in install_root.glob("*/include"):
            flags.append(f"-I{inc}")
            for sub in inc.iterdir():
                if sub.is_dir():
                    flags.append(f"-I{sub}")
    # Try all known ROS2 distro include paths
    for distro in ("jazzy", "humble", "iron", "rolling"):
        ros_inc = Path(f"/opt/ros/{distro}/include")
        if ros_inc.is_dir():
            flags.append(f"-I{ros_inc}")
            for sub in ros_inc.iterdir():
                if sub.is_dir():
                    flags.append(f"-I{sub}")
            break  # Use the first available distro
    # Last, include dirs a package build produced but did not install, such
    # as a vendored SDK unpacked into the build tree (the MuJoCo headers).
    # Only build/<pkg>/include and build/<pkg>/*/include: a
    # bounded glob, and searched after the install tree so it can only fill
    # a gap, never shadow an installed header.
    if pkg_root is not None:
        pkg_build = workspace_root / "build" / _package_name(pkg_root)
        if pkg_build.is_dir():
            for inc in [pkg_build / "include", *sorted(pkg_build.glob("*/include"))]:
                if inc.is_dir():
                    flags.append(f"-I{inc}")
    # Same GCC built-in header gap as the compile_commands.json branch above:
    # the pip `libclang` package doesn't auto-discover stddef.h etc., which
    # silently drops template-heavy ROS2 AST nodes (e.g. create_subscription<T>)
    # without these.
    flags.extend(_gcc_builtin_flags())
    if extra_defines:
        flags.extend(d for d in extra_defines if d not in flags)
    return flags


def _package_root(cpp_path: Path, workspace_root: Path | None = None) -> Path | None:
    """Return the nearest ancestor of *cpp_path* holding a ``package.xml``.

    The walk has no depth limit. It stops at *workspace_root*, so a source
    outside any package never picks up a package.xml above the workspace.
    """
    stop = Path(workspace_root).absolute() if workspace_root is not None else None
    for path in Path(cpp_path).absolute().parents:
        if (path / "package.xml").is_file():
            return path
        if path == stop:
            break
    return None


def _package_name(pkg_root: Path) -> str:
    """Return the ``<name>`` from *pkg_root*'s package.xml (colcon's build dir name)."""
    try:
        m = re.search(r"<name>\s*([^<\s]+)\s*</name>", (pkg_root / "package.xml").read_text())
    except OSError:
        m = None
    return m.group(1) if m else pkg_root.name


# ---------------------------------------------------------------------------
# Workspace root inference
# ---------------------------------------------------------------------------

def _infer_workspace_root(cpp_path: Path) -> Path:
    """Walk up from *cpp_path* to find the colcon workspace root (has src/)."""
    candidate = cpp_path.parent
    for _ in range(10):
        if (candidate / "src").is_dir() and (candidate / "build").is_dir():
            return candidate
        if (candidate / "src").is_dir():
            return candidate
        candidate = candidate.parent
    return cpp_path.parent


# libclang TranslationUnit flags not exposed as named constants by the Python
# bindings (clang-c/Index.h, CXTranslationUnit_Flags).
_CXTU_CREATE_PREAMBLE_ON_FIRST_PARSE = 0x100
_CXTU_LIMIT_SKIP_FUNCTION_BODIES_TO_PREAMBLE = 0x800


def _parse_options(cindex) -> int:
    """TranslationUnit options for ``parse_node``.

    Function bodies are skipped only inside the preamble (the included
    headers, above all rclcpp); the node's own file is parsed in full, and
    extraction only walks that file. Measured over the 56 example sources: the
    same 27 node results and the same 29 non-node errors as a full parse, in
    about 0.56x the time. ``RCLLF_CLANG_FULL_PARSE=1`` restores the full parse.
    """
    opts = cindex.TranslationUnit.PARSE_DETAILED_PROCESSING_RECORD
    if os.environ.get("RCLLF_CLANG_FULL_PARSE") != "1":
        opts |= (
            cindex.TranslationUnit.PARSE_PRECOMPILED_PREAMBLE
            | _CXTU_CREATE_PREAMBLE_ON_FIRST_PARSE
            | cindex.TranslationUnit.PARSE_SKIP_FUNCTION_BODIES
            | _CXTU_LIMIT_SKIP_FUNCTION_BODIES_TO_PREAMBLE
        )
    return opts
