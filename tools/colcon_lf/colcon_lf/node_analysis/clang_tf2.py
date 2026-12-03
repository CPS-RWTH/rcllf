# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""tf2 scan for the node analyser: tf2 anchor headers, the include roots
that tell user files from system files, and the tf2 include and reference
scan.

Split out of ``clang_parser``, which re-exports the names other
modules and tests import from it.
"""

from __future__ import annotations

import dataclasses
import functools
import os
import re
import shutil
import subprocess
from pathlib import Path
from typing import Any

from colcon_lf.node_analysis.clang_units import _find_header


# tf2 use the scan must see (F91b). A user file (the node's .cpp, its package's
# headers, any header outside the system include roots) that includes one of
# these headers, or a tf2_ros header that pulls one in, anchors the node: its
# scan must yield a record of the anchored type (F91c), else it is refused.
_TF2_ANCHOR_HEADERS = {"tf2_ros/buffer.h": "Buffer", "tf2_ros/buffer.hpp": "Buffer",
                       "tf2_ros/transform_listener.h": "TransformListener",
                       "tf2_ros/transform_listener.hpp": "TransformListener"}
# Headers of rcllf's own tf2 adapter (packages/lf-frame/rcllf_tf2), which take
# a tf2_ros::Buffer by reference; they are part of rcllf, not user code.
_TF2_TRUSTED_INCLUDE_DIR = ("include", "rcllf_tf2")
_TF2_TYPE_RE = re.compile(r"\btf2_ros::(Buffer|TransformListener)\b")


@dataclasses.dataclass(frozen=True)
class _Tf2Roots:
    """Where user code ends for the tf2 scan of one translation unit (F91c).

    ``user``: the workspace (source tree, build and install space).
    ``system``: the compiler's system include roots (the ``-isystem`` dirs and
    the toolchain's implicit dirs) and the ROS underlay prefixes. A header is
    system only under a system root and outside the workspace, never by a bare
    ``/usr`` or ``/opt`` prefix: a workspace under /opt is still user code.
    """

    user: tuple[str, ...]
    system: tuple[str, ...]
    # Why the split cannot be told for this translation unit (X91r2): a
    # workspace root of "/", or an ament prefix outside the workspace that
    # holds a workspace package next to packages of other origin. Non-empty
    # refuses the node's tf2 use (``tf2_listener_unadmitted``).
    refusal: str = ""


def _under(path: str, roots: tuple[str, ...]) -> bool:
    return any(path == r or path.startswith(r + os.sep) for r in roots)


@functools.lru_cache(maxsize=None)
def _toolchain_include_dirs() -> tuple[str, ...]:
    """The implicit ``#include <...>`` dirs the C++ toolchain reports (``-E -v``)."""
    for cxx in ("c++", "g++", "clang++"):
        exe = shutil.which(cxx)
        if exe is None:
            continue
        try:
            err = subprocess.run([exe, "-xc++", "-E", "-v", "-"], input="", text=True,
                                 capture_output=True, timeout=60).stderr
        except (OSError, subprocess.SubprocessError):
            continue
        dirs: list[str] = []
        inside = False
        for line in err.splitlines():
            if line.startswith("#include <...> search starts here:"):
                inside = True
            elif line.startswith("End of search list."):
                break
            elif inside and line.strip():
                dirs.append(line.strip().split(" (framework directory)")[0])
        if dirs:
            return tuple(dirs)
    return ()


def _ament_prefix_of(include_dir: str) -> str | None:
    """The ament install prefix holding *include_dir* (``/opt/ros/jazzy`` for
    ``-I/opt/ros/jazzy/include/rclcpp``), or None."""
    path = Path(include_dir)
    for parent in (path, *path.parents):
        if (parent / "share" / "ament_index" / "resource_index").is_dir():
            return str(parent)
    return None


_PACKAGE_NAME_RE = re.compile(r"<name>\s*([^<\s]+)\s*</name>")


@functools.lru_cache(maxsize=None)
def _workspace_packages(root: str) -> frozenset[str]:
    """Names of the packages whose sources live in the workspace *root* (X91r2).

    The colcon discovery shape: a directory with a package.xml is one package
    and is not searched further; ``COLCON_IGNORE``/``AMENT_IGNORE`` and hidden
    directories are skipped, and so are the workspace's own build, install and
    log spaces.
    """
    names: set[str] = set()
    for dirpath, dirnames, filenames in os.walk(root):
        if "COLCON_IGNORE" in filenames or "AMENT_IGNORE" in filenames:
            dirnames[:] = []
            continue
        if "package.xml" in filenames:
            dirnames[:] = []
            try:
                m = _PACKAGE_NAME_RE.search(Path(dirpath, "package.xml").read_text(errors="replace"))
            except OSError:
                m = None
            if m:
                names.add(m.group(1))
            continue
        dirnames[:] = [d for d in dirnames if not d.startswith(".")
                       and not (dirpath == root and d in ("build", "install", "log"))]
    return frozenset(names)


def _prefix_packages(prefix: str) -> frozenset[str]:
    """The packages an ament prefix registers in its resource index."""
    try:
        return frozenset(os.listdir(Path(prefix, "share", "ament_index", "resource_index",
                                         "packages")))
    except OSError:
        return frozenset()


def _tf2_roots(include_flags: list[str], workspace_root: Path | None) -> _Tf2Roots:
    """The user and system roots of one translation unit (F91c, X91r2).

    System: every ``-isystem`` dir of *include_flags*, the toolchain's implicit
    dirs, the sourced underlays (``AMENT_PREFIX_PATH``) and the ament prefix of
    any ``-I`` dir (the install-tree fallback passes ``/opt/ros/<distro>`` as
    ``-I``). User: *workspace_root*, which wins over every system root, and the
    workspace's own install space wherever it lives (X91r2): an ament prefix
    whose resource index registers only packages whose sources are in the
    workspace (``colcon build --install-base /elsewhere`` copies their headers
    there, and CMake passes them as ``-isystem``). A prefix that registers a
    workspace package next to packages from elsewhere cannot be told apart,
    and neither can a workspace at ``/``: both set ``refusal``.
    """
    system = list(_toolchain_include_dirs())
    system += os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep)
    owners: list[str] = []
    for i, flag in enumerate(include_flags):
        # Joined (-isystemDIR, -IDIR) or split (-isystem DIR, -I DIR).
        nxt = include_flags[i + 1] if i + 1 < len(include_flags) else ""
        if flag.startswith("-isystem"):
            path = flag[len("-isystem"):] or nxt
            system.append(path)
            owners.append(_ament_prefix_of(path) or "")
        elif flag.startswith("-I"):
            system.append(_ament_prefix_of(flag[2:] or nxt) or "")

    def norm(paths: list[str]) -> tuple[str, ...]:
        return tuple(sorted({os.path.realpath(p) for p in paths if p} - {os.sep}))

    refusal = ""
    user: list[str] = []
    if workspace_root is not None:
        ws = os.path.realpath(str(workspace_root))
        if ws == os.sep:
            refusal = (
                "the workspace root is '/', so every header on the machine would be user "
                "code and the tf2 scan cannot tell the node's files from ROS and the "
                "toolchain; build the workspace in its own directory")
        else:
            user.append(ws)
            mine = _workspace_packages(ws)
            for prefix in norm(system + owners):
                if _under(prefix, (ws,)) or not mine:
                    continue
                registered = _prefix_packages(prefix)
                ours = sorted(registered & mine)
                if not ours:
                    continue
                if registered <= mine:
                    user.append(prefix)  # the workspace's own install space
                elif not refusal:
                    refusal = (
                        f"the ament prefix {prefix} holds the workspace package(s) "
                        f"{', '.join(ours[:3])} next to {len(registered - mine)} package(s) "
                        "whose sources are not in the workspace, so the tf2 scan cannot tell "
                        "which of its headers are user code; install the workspace into its "
                        "own prefix (colcon build --install-base <dir> of this workspace only)")
    return _Tf2Roots(norm(user), norm(system), refusal)


def _tf2_file_kind(path: str, roots: _Tf2Roots | None = None) -> str:
    """``system``, ``trusted`` (rcllf_tf2's headers) or ``user``.

    Without *roots*, the system roots are the toolchain's and the sourced
    underlays' and there is no workspace.
    """
    if roots is None:
        roots = _tf2_roots([], None)
    resolved = os.path.realpath(path)
    parts = Path(resolved).parts
    for i in range(len(parts) - 1):
        if parts[i:i + 2] == _TF2_TRUSTED_INCLUDE_DIR:
            return "trusted"
    if _under(resolved, roots.user):
        return "user"
    if _under(resolved, roots.system):
        return "system"
    return "user"


def _tf2_includes(tu: Any, cpp_path: Path,
                  roots: _Tf2Roots | None = None) -> tuple[list[str], list[tuple[str, str]]]:
    """User files of *tu* and the includes that anchor it to tf2 (F91b, F91c).

    Both come from the compiler's own include graph (``get_includes``), so a
    header is found however it is named or nested. An anchor is an include,
    written in a user file, of a tf2_ros header that is or pulls in
    ``tf2_ros/buffer.h`` or ``tf2_ros/transform_listener.h``. Each is returned
    as ``("<file>:<line> includes <header>", type)``, type ``Buffer`` or
    ``TransformListener`` (the anchor header's class; a header that pulls one
    in carries the type of each anchor header it reaches), first anchor per
    type. An unresolved tf2_ros include other than the broadcasters' anchors as
    well (fail closed: what it pulls in is unknown), type ``any`` unless its
    spelling names an anchor header.
    """
    if roots is None:
        roots = _tf2_roots([], None)
    main = os.path.realpath(str(cpp_path))
    edges: list[tuple[str, int, str]] = []
    for inc in tu.get_includes():
        if inc.source is None or inc.include is None:
            continue
        edges.append((os.path.realpath(inc.source.name), inc.location.line,
                      os.path.realpath(inc.include.name)))
    users = [main] + sorted({dst for _s, _l, dst in edges
                             if _tf2_file_kind(dst, roots) == "user"} - {main})
    children: dict[str, set[str]] = {}
    for src, _line, dst in edges:
        children.setdefault(src, set()).add(dst)

    def anchor_type(path: str) -> str | None:
        norm = path.replace(os.sep, "/")
        return next((k for h, k in _TF2_ANCHOR_HEADERS.items() if norm.endswith("/" + h)), None)

    def anchor_types(path: str) -> set[str]:
        """The anchor types *path* is or pulls in; an anchor header's own
        includes do not widen its type."""
        seen: set[str] = set()
        todo, found = [path], set()
        while todo:
            cur = todo.pop()
            if cur in seen:
                continue
            seen.add(cur)
            kind = anchor_type(cur)
            if kind is not None:
                found.add(kind)
                continue
            todo.extend(children.get(cur, ()))
        return found

    user_set = set(users)
    anchors: dict[str, str] = {}
    for src, line, dst in sorted(edges):
        if src in user_set and "/tf2_ros/" in dst.replace(os.sep, "/"):
            # Jazzy installs include/tf2_ros/tf2_ros/<header>: the last component.
            tail = dst.replace(os.sep, "/").rsplit("/tf2_ros/", 1)[1]
            for kind in sorted(anchor_types(dst)):
                anchors.setdefault(kind, f"{os.path.basename(src)}:{line} includes tf2_ros/{tail}")
    try:
        from clang.cindex import CursorKind
        for cur in tu.cursor.get_children():
            if cur.kind != CursorKind.INCLUSION_DIRECTIVE or cur.location.file is None:
                continue
            spelling = cur.spelling or ""
            if (spelling.startswith("tf2_ros/") and cur.get_included_file() is None
                    and "broadcaster" not in spelling and spelling != "tf2_ros/qos.hpp"
                    and os.path.realpath(cur.location.file.name) in user_set):
                anchors.setdefault(_TF2_ANCHOR_HEADERS.get(spelling, "any"), (
                    f"{os.path.basename(cur.location.file.name)}:"
                    f"{cur.location.line} includes {spelling} (unresolved)"))
    except Exception:
        pass
    return users, [(desc, kind) for kind, desc in sorted(anchors.items())]


def _tf2_compiler_refs(tu: Any, user_files: set[str]) -> list[tuple[str, int, int, str]]:
    """``(file, line, byte column, type)`` of every reference the compiler resolves to
    tf2_ros::Buffer or tf2_ros::TransformListener in a user file (F91b).

    Counted: a written type name (TYPE_REF, also through a typedef or alias),
    a direct constructor call, and a variable or member whose type contains
    either class. A macro is expanded by then, so ``TF2_NS::TransformListener``
    counts like the spelled-out name, at the place it is used.
    """
    from clang.cindex import CursorKind

    def tf2_class(cur: Any) -> str | None:
        if cur is None:
            return None
        if cur.kind in (CursorKind.CLASS_DECL, CursorKind.STRUCT_DECL):
            parent = cur.semantic_parent
            if (cur.spelling in ("Buffer", "TransformListener") and parent is not None
                    and parent.spelling == "tf2_ros"):
                return cur.spelling
            return None
        if cur.kind in (CursorKind.TYPEDEF_DECL, CursorKind.TYPE_ALIAS_DECL):
            m = _TF2_TYPE_RE.search(cur.underlying_typedef_type.get_canonical().spelling)
            return m.group(1) if m else None
        return None

    refs: set[tuple[str, int, int, str]] = set()
    for top in tu.cursor.get_children():
        if top.location.file is None or os.path.realpath(top.location.file.name) not in user_files:
            continue
        for cur in top.walk_preorder():
            loc = cur.location
            if loc.file is None:
                continue
            path = os.path.realpath(loc.file.name)
            if path not in user_files:
                continue
            kind = None
            try:
                if cur.kind == CursorKind.TYPE_REF:
                    kind = tf2_class(cur.referenced)
                elif cur.kind == CursorKind.CALL_EXPR and cur.referenced is not None \
                        and cur.referenced.kind == CursorKind.CONSTRUCTOR:
                    kind = tf2_class(cur.referenced.semantic_parent)
                elif cur.kind in (CursorKind.VAR_DECL, CursorKind.FIELD_DECL):
                    m = _TF2_TYPE_RE.search(cur.type.get_canonical().spelling)
                    kind = m.group(1) if m else None
            except Exception:
                kind = None
            if kind is not None:
                refs.add((path, loc.line, loc.column, kind))
    return sorted(refs)


def _scan_tf2(index: Any, cindex: Any, cpp_path: Path, include_flags: list[str],
              class_name: str, workspace_root: Path | None = None) -> Any:
    """The tf2 scan of one node, closed against forms the regex cannot see (F91b).

    Sources are the node's .cpp and every user header of its translation unit
    (the compiler's include graph; before F91b only ``include/**/<stem>.hpp``).
    A full parse (function bodies of headers kept) then lists every reference
    the compiler resolves to tf2_ros::Buffer or tf2_ros::TransformListener in
    those files; one outside every span the scan read as that type is
    refused (a span, not a line: a macro listener next to an admitted Buffer
    on one line hides nothing), and so is a
    node anchored to tf2 by a direct include whose scan yields no Buffer and
    no TransformListener.
    """
    from colcon_lf.node_analysis import tf2_scan
    from colcon_lf.node_analysis.models import Tf2Info, Tf2Refusal

    tu = index.parse(str(cpp_path), args=include_flags,
                     options=cindex.TranslationUnit.PARSE_DETAILED_PROCESSING_RECORD)
    roots = _tf2_roots(include_flags, workspace_root)
    users, anchors = _tf2_includes(tu, cpp_path, roots)
    paths = list(users)
    header = _find_header(cpp_path)
    if header is not None and os.path.realpath(str(header)) not in paths:
        paths.append(os.path.realpath(str(header)))
    sources = []
    for path in paths:
        try:
            sources.append((path, Path(path).read_text(errors="replace")))
        except OSError:
            continue
    texts = dict(sources)
    accounted: set[tuple[str, int, int, str]] = set()
    info = tf2_scan.scan(sources, class_name, accounted)
    spans: dict[str, list[tuple[int, int, str]]] = {}
    for path, start, end, kind in accounted:
        spans.setdefault(path, []).append((start, end, kind))

    def char_offset(path: str, line: int, column: int) -> int | None:
        """The text offset of clang's 1-based line and byte column."""
        lines = texts.get(path, "").split("\n")
        if not 1 <= line <= len(lines):
            return None
        head = lines[line - 1].encode("utf-8", "replace")[:max(column - 1, 0)]
        return sum(len(x) + 1 for x in lines[:line - 1]) + len(head.decode("utf-8", "replace"))

    refusals: list[Tf2Refusal] = []
    for path, line, column, kind in _tf2_compiler_refs(tu, set(paths)):
        pos = char_offset(path, line, column)
        if pos is not None and any(a <= pos < b and k in (kind, "any")
                                   for a, b, k in spans.get(path, ())):
            continue
        refusals.append(Tf2Refusal(
            "tf2_listener_unadmitted",
            f"tf2_ros::{kind} at {os.path.basename(path)}:{line}: the compiler resolves this to "
            f"tf2_ros::{kind}, but the source scan reads no admitted or refused form of it "
            "there (a macro, an alias or a deduced type hides the spelling); write "
            f"std::make_shared<tf2_ros::{kind}>(...) in the constructor"))
    # Each anchor needs a record of its own type (F91c): a Buffer record does not
    # account for an include of transform_listener.h, whose listener may be
    # made by a helper in a compiled library.
    have = {"Buffer": bool(info and info.buffers),
            "TransformListener": bool(info and info.listeners)}
    for anchor, kind in anchors:
        if (have["Buffer"] or have["TransformListener"]) if kind == "any" else have[kind]:
            continue
        what = "tf2_ros::Buffer or TransformListener" if kind == "any" else f"tf2_ros::{kind}"
        refusals.append(Tf2Refusal(
            "tf2_listener_unadmitted",
            f"{anchor}, but the source scan finds no {what} "
            "made with std::make_shared/make_unique in the node's files; one made "
            "elsewhere (a helper in another library, a macro) would take /tf outside LF. "
            "Make it in the constructor, or drop the include"))
    if roots.refusal:
        refusals.append(Tf2Refusal(
            "tf2_listener_unadmitted",
            f"{os.path.basename(str(cpp_path))}: {roots.refusal}"))
    # Request stamps come from this translation unit's AST, never from the
    # source text.
    raw: dict[str, bytes] = {}
    for path in paths:
        try:
            raw[path] = Path(path).read_bytes()
        except OSError:
            continue
    stamps, stamp_refusals = tf2_scan.ast_stamps(
        tu, set(paths), raw,
        sorted({a.member for a in (info.adapters if info else []) if a.member}))
    if info is not None:
        info.stamps = stamps
    elif stamps or stamp_refusals:
        info = Tf2Info(stamps=stamps)
    refusals.extend(stamp_refusals)
    if refusals:
        info = info if info is not None else Tf2Info()
        info.refusals.extend(refusals)
    return info
