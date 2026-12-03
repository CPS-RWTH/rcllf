# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Source files and translation units for the node analyser: the package of
a source, :class:`NodeSourceError`, the translation units of a
``compile_commands.json`` target, where a class's definitions live and
the node's header file.

Split out of ``clang_parser``, which re-exports the names other
modules and tests import from it.
"""

from __future__ import annotations

import json
import shlex
from pathlib import Path
from typing import Any

from colcon_lf.workspace import manifest_package_name
from colcon_lf.node_analysis.clang_toolchain import (
    _load_include_flags,
    _match_compile_entry,
    _parse_options,
    _preorder,
)
from colcon_lf.node_analysis.clang_family import _class_family


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _guess_package(cpp_path: Path) -> str:
    """Walk up from the source file to find the package name (package.xml)."""
    path = cpp_path.parent
    for _ in range(5):
        if (path / "package.xml").exists():
            return manifest_package_name(path / "package.xml") or path.name
        path = path.parent
    return cpp_path.parent.parent.name


class NodeSourceError(Exception):
    """The source defining a node class could not be found.

    Deliberately not a ``RuntimeError``: graph construction skips a node on
    ``RuntimeError`` with a warning, which would yield a silent empty node.
    This error must reach the user and fail analysis.
    """


def _describe_tus(tus: list[Path] | None) -> str:
    if tus is None:
        return "target translation units unknown: no compile_commands.json entry"
    return "checked " + (", ".join(str(t) for t in tus) or "no other file")


def _entry_object_target(entry: dict) -> str | None:
    """CMake target an compile_commands.json entry belongs to.

    Read from the object path (``-o CMakeFiles/<target>.dir/...``) that the
    build system itself assigned.
    """
    try:
        toks = shlex.split(entry.get("command", ""))
    except ValueError:
        return None
    for i, t in enumerate(toks[:-1]):
        if t == "-o":
            for part in Path(toks[i + 1]).parts:
                if part.endswith(".dir"):
                    return part[: -len(".dir")]
    return None


def _entry_source(entry: dict, workspace_root: Path) -> Path:
    path = Path(entry.get("file", ""))
    if path.exists():
        return path.resolve()
    for prefix in ("/workspace/", "/ws/", "/colcon_ws/"):
        if str(path).startswith(prefix):
            alt = workspace_root / str(path)[len(prefix):]
            if alt.exists():
                return alt.resolve()
    return path


def _linked_target_names(pkg_build: Path, target: str) -> set[str]:
    """Targets of the same package that *target* links, read from the build files.

    Works for both generators: ``CMakeFiles/<target>.dir/link.txt`` (Makefiles)
    or the link edge of ``build.ninja``. A link line names other targets either
    as libraries (``lib<name>.so`` / ``.a``) or as object-library objects
    (``CMakeFiles/<name>.dir/...o``). Only names with a ``CMakeFiles/<name>.dir``
    directory are accepted, so system libraries are ignored.
    """
    tokens: list[str] = []
    link_txt = pkg_build / "CMakeFiles" / f"{target}.dir" / "link.txt"
    ninja = pkg_build / "build.ninja"
    try:
        if link_txt.exists():
            tokens = shlex.split(link_txt.read_text())
        elif ninja.exists():
            own = f"CMakeFiles/{target}.dir/"
            # Group build edges with their indented variables (LINK_LIBRARIES).
            edges: list[list[str]] = []
            for line in ninja.read_text().replace("$\n", " ").splitlines():
                if line.startswith("build "):
                    edges.append([line])
                elif line.startswith(" ") and edges:
                    edges[-1].append(line)
            for e in edges:
                head = e[0]
                if "LINKER__" in head and own in head:
                    tokens = shlex.split(" ".join(e).replace("$:", ":"))
                    break
    except (ValueError, OSError):
        return set()
    names: set[str] = set()
    for tok in tokens:
        path = Path(tok)
        for part in path.parts:
            if part.endswith(".dir") and tok.endswith(".o"):
                names.add(part[: -len(".dir")])
        base = path.name
        if base.startswith("lib") and base.endswith((".so", ".a")):
            names.add(base[3:].rsplit(".", 1)[0])
    return {n for n in names if (pkg_build / "CMakeFiles" / f"{n}.dir").is_dir()}


def _target_translation_units(
    cpp_path: Path, workspace_root: Path,
) -> list[list[Path]] | None:
    """Candidate translation units for the members of a class declared via *cpp_path*.

    Returns search tiers, narrowest first, each without *cpp_path* itself:
    1. sources of every CMake target that compiles *cpp_path* plus the
       same-package targets they link (libraries and object libraries);
    2. every translation unit of the same package's compile_commands.json.
    ``None`` when no compile_commands.json entry matches *cpp_path*.
    """
    build_root = workspace_root / "build"
    if not build_root.is_dir():
        return None
    me = cpp_path.resolve()
    for pkg_build in sorted(build_root.iterdir()):
        ccj = pkg_build / "compile_commands.json"
        if not ccj.exists():
            continue
        try:
            db = json.loads(ccj.read_text())
        except (json.JSONDecodeError, OSError):
            continue
        mine = [e for e in db
                if _match_compile_entry(e.get("file", ""), cpp_path, workspace_root)]
        if not mine:
            continue
        targets: set[str] = set()
        for e in mine:
            t = _entry_object_target(e)
            if t is not None:
                targets.add(t)
                targets |= _linked_target_names(pkg_build, t)
        narrow: list[Path] = []
        package: list[Path] = []
        for e in db:
            src = _entry_source(e, workspace_root)
            if src == me:
                continue
            if src not in package:
                package.append(src)
            if _entry_object_target(e) in targets and src not in narrow:
                narrow.append(src)
        return [narrow, package]
    return None


def _tus_defining_members(
    index: Any, cindex: Any, class_cursor: Any, tus: list[Path] | None,
    workspace_root: Path, cpp_path: Path,
) -> list[Path]:
    """TUs among *tus* that define a constructor or method of the class.

    The class is identified by clang USR, so a same-named class in another
    namespace is not matched.
    """
    if not tus:
        return []
    from clang.cindex import CursorKind
    usr = class_cursor.get_usr()
    found: list[Path] = []
    for tu_path in tus:
        if not tu_path.exists():
            continue
        tu = index.parse(
            str(tu_path),
            args=_load_include_flags(tu_path, workspace_root),
            options=_parse_options(cindex),
        )
        for c in _preorder(tu):
            if c.kind not in (CursorKind.CXX_METHOD, CursorKind.CONSTRUCTOR):
                continue
            if not c.is_definition():
                continue
            parent = c.semantic_parent
            if parent is None or parent.get_usr() != usr:
                continue
            f = c.location.file
            if f is not None and Path(f.name).resolve() == tu_path:
                found.append(tu_path)
                break
    return found


def _has_constructor_definition(class_cursor: Any, tu: Any) -> bool:
    from clang.cindex import CursorKind
    usr = class_cursor.get_usr()
    for c in _preorder(tu):
        if (c.kind == CursorKind.CONSTRUCTOR and c.is_definition()
                and c.semantic_parent is not None
                and c.semantic_parent.get_usr() == usr):
            return True
    return False


def _class_body_lives_elsewhere(class_cursor: Any, tu: Any, cpp_path: Path) -> bool:
    """True if the class is defined in another file and the primary file
    defines none of its members (the main-only source layout)."""
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return False
    loc = class_cursor.location.file
    cpp_resolved = cpp_path.resolve()
    if loc is None or Path(loc.name).resolve() == cpp_resolved:
        return False
    for cursor in _preorder(tu):
        if cursor.kind not in (CursorKind.CXX_METHOD, CursorKind.CONSTRUCTOR):
            continue
        if cursor.semantic_parent != class_cursor or not cursor.is_definition():
            continue
        f = cursor.location.file
        if f is not None and Path(f.name).resolve() == cpp_resolved:
            return False
    return True


def _family_lives_in_headers(class_cursor: Any, cpp_path: Path) -> bool:
    """True if a workspace base class (plain or template) is defined in another file."""
    cpp_resolved = cpp_path.resolve()
    bases, templates = _class_family(class_cursor)
    for base in bases + templates:
        f = base.location.file
        if f is not None and Path(f.name).resolve() != cpp_resolved:
            return True
    return False


def _own_definition_files(cpp_resolved: Path | None, class_cursor: Any) -> set[Path]:
    """Files whose method definitions belong to the node being analysed.

    The primary source file, plus the file holding the class definition when
    that is another file (a header-only node whose source only has ``main()``).
    Methods defined in the class body of a header are then
    visible; anything else pulled in by includes stays excluded.
    """
    files: set[Path] = set()
    if cpp_resolved:
        files.add(cpp_resolved)
    loc = class_cursor.location.file
    if loc is not None:
        files.add(Path(loc.name).resolve())
    for base in _class_family(class_cursor)[0]:
        base_loc = base.location.file
        if base_loc is not None:
            files.add(Path(base_loc.name).resolve())
    return files


def _find_header(cpp_path: Path) -> Path | None:
    """Attempt to find the corresponding header file."""
    stem = cpp_path.stem
    # Look in sibling include/ directories
    pkg_root = cpp_path.parent.parent
    for inc_dir in pkg_root.rglob("include"):
        for header in inc_dir.rglob(f"{stem}.hpp"):
            return header
    return None
