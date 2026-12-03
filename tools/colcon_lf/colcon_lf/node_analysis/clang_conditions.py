# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Publisher reachability for the node analyser: conditional and exit
control flow, kept publisher handles and member stores, which decide a
publisher's ``unconditional`` flag.

Split out of ``clang_parser``, which re-exports the names other
modules and tests import from it.
"""

from __future__ import annotations

import re
from collections import Counter
from pathlib import Path
from typing import Any

from colcon_lf.node_analysis.clang_toolchain import _read_source_bytes
from colcon_lf.node_analysis.clang_cursors import _cursor_flag, _enclosing_scopes


# Statements whose body runs on some paths only.
# A lambda counts too: its body runs only when it is called.
_CONDITIONAL_KIND_NAMES = (
    "IF_STMT", "SWITCH_STMT", "FOR_STMT", "WHILE_STMT", "DO_STMT",
    "CXX_FOR_RANGE_STMT", "CONDITIONAL_OPERATOR", "LAMBDA_EXPR",
    "CXX_TRY_STMT", "CXX_CATCH_STMT",
)
# Statements after which the rest of the walked body may not run.
_EXIT_KIND_NAMES = ("RETURN_STMT", "CXX_THROW_EXPR", "GOTO_STMT", "INDIRECT_GOTO_STMT")


def _kinds(names: tuple[str, ...]) -> frozenset:
    try:
        from clang.cindex import CursorKind
    except ImportError:
        return frozenset()
    return frozenset(getattr(CursorKind, n) for n in names if hasattr(CursorKind, n))


_CONDITIONAL_KINDS = _kinds(_CONDITIONAL_KIND_NAMES)
_EXIT_KINDS = _kinds(_EXIT_KIND_NAMES)


_SHORT_CIRCUIT = ("&&", "||", "and", "or")
# Spellings of the binary operators that always evaluate both operands.
_PLAIN_BINARY_OPS = frozenset((
    "*", "/", "%", "+", "-", "<<", ">>", "<=>", "<", ">", "<=", ">=", "==", "!=",
    "&", "^", "|", "=", ",", ".*", "->*", "bitand", "bitor", "xor", "not_eq",
))


_BINOP_FNS: list = []  # [kind_fn, spelling_fn] once loaded, [None] when unavailable


def _binop_functions() -> tuple[Any, Any] | None:
    """libclang's binary-operator-kind functions on a private ctypes handle.

    A separate ``CDLL`` keeps the argtypes set here off the function objects
    the clang binding itself registers on ``conf.lib``.
    """
    if not _BINOP_FNS:
        try:
            import ctypes
            from clang.cindex import conf, Cursor, _CXString
            lib = ctypes.CDLL(conf.lib._name)
            kind_fn = lib.clang_getCursorBinaryOperatorKind
            kind_fn.argtypes = [Cursor]
            kind_fn.restype = ctypes.c_int
            spell_fn = lib.clang_getBinaryOperatorKindSpelling
            spell_fn.argtypes = [ctypes.c_int]
            spell_fn.restype = _CXString
            _BINOP_FNS.extend([kind_fn, spell_fn])
        except Exception:
            _BINOP_FNS.append(None)
    return None if _BINOP_FNS[0] is None else (_BINOP_FNS[0], _BINOP_FNS[1])


def _ast_binary_operator(cursor: Any) -> str | None:
    """Spelling of a BINARY_OPERATOR's opcode from the AST, or None when libclang cannot say.

    ``clang_getCursorBinaryOperatorKind`` (libclang 17+) reads the opcode the
    compiler resolved, so a macro such as ``#define AND &&`` does not hide it.
    The Python binding of libclang 18 does not wrap it yet.
    """
    fns = _binop_functions()
    if fns is None:
        return None
    try:
        from clang.cindex import _CXString
        kind = fns[0](cursor)
        if kind <= 0:  # CXBinaryOperator_Invalid
            return None
        op = _CXString.from_result(fns[1](kind))
        if isinstance(op, bytes):
            op = op.decode()
        return op or None
    except Exception:
        return None


def _token_binary_operator(cursor: Any) -> str | None:
    """Spelling of the one token between a BINARY_OPERATOR's operands, or None.

    None when the gap holds no token or more than one, which a macro that
    spells the operator (or the whole expression) produces.
    """
    children = list(cursor.get_children())
    if len(children) != 2:
        return None
    lhs_end = children[0].extent.end.offset
    rhs_start = children[1].extent.start.offset
    if lhs_end is None or rhs_start is None or lhs_end > rhs_start:
        return None
    gap = [t.spelling for t in cursor.get_tokens()
           if lhs_end <= t.extent.start.offset and t.extent.end.offset <= rhs_start]
    return gap[0] if len(gap) == 1 else None


def _binary_operator_condition(cursor: Any) -> bool | None:
    """Whether a BINARY_OPERATOR short-circuits: True, False, or None when its kind is unread.

    The AST opcode is authoritative. Without it, the single token between the
    operands decides, and only when it spells a known operator; anything
    else (a macro such as ``AND``, an operator inside a macro expansion) is
    None, which the caller counts as not exact.
    """
    op = _ast_binary_operator(cursor)
    if op is None:
        op = _token_binary_operator(cursor)
    if op in _SHORT_CIRCUIT:
        return True
    if op in _PLAIN_BINARY_OPS:
        return False
    return None


def _opens_condition(cursor: Any) -> bool | None:
    """Whether the children of *cursor* run on some paths only.

    A short-circuit ``&&`` / ``||`` counts: its right operand may not run.
    None when *cursor* is a binary operator whose kind cannot be read:
    its operands may or may not all run.
    """
    if cursor.kind in _CONDITIONAL_KINDS:
        return True
    if cursor.kind.name == "BINARY_OPERATOR":
        return _binary_operator_condition(cursor)
    return False
_GOTO_KINDS = _kinds(("GOTO_STMT", "INDIRECT_GOTO_STMT"))


def _undecide_after_goto(body: Any, publishers: list) -> None:
    """Any goto in a walked body leaves its publishers undecided.

    A backward goto can run a create call that comes before it again, which
    the walk's straight-line reading (``exited`` covers only the calls after a
    goto) cannot see: an undercount. A goto inside a lambda counts too; that
    errs on the safe side.
    """
    if any(c.kind in _GOTO_KINDS for c in body.walk_preorder()):
        for p in publishers:
            if p.unconditional is True:
                p.unconditional = None


def _extent_key(cursor: Any) -> tuple:
    ext = cursor.extent
    f = ext.start.file
    return (f.name if f is not None else None, ext.start.offset, ext.end.offset)


def _strip_wrappers(cursor: Any) -> Any:
    """*cursor* seen through implicit conversions, temporaries, parentheses and brace lists."""
    while True:
        children = list(cursor.get_children())
        if len(children) != 1:
            return cursor
        name = cursor.kind.name
        if name in ("UNEXPOSED_EXPR", "PAREN_EXPR", "INIT_LIST_EXPR"):
            cursor = children[0]
        elif name == "CALL_EXPR" and _extent_key(children[0]) == _extent_key(cursor):
            cursor = children[0]  # a converting or copying construction
        else:
            return cursor


def _own_field(cursor: Any) -> Any | None:
    """The FIELD_DECL that *cursor* names on this object (``f_`` / ``this->f_``), else None."""
    c = _strip_wrappers(cursor)
    if c.kind.name != "MEMBER_REF_EXPR":
        return None
    ref = c.referenced
    if ref is None or ref.kind.name != "FIELD_DECL":
        return None
    base = list(c.get_children())
    if not base or (len(base) == 1 and _strip_wrappers(base[0]).kind.name == "CXX_THIS_EXPR"):
        return ref
    return None


def _owns_shared(field: Any) -> bool:
    """True when the FIELD_DECL *field* is a ``std::shared_ptr`` (it keeps what it holds).

    A ``std::weak_ptr`` or raw pointer member lets the publisher die with the
    temporary that create_publisher returned.
    """
    try:
        return field.type.get_canonical().spelling.startswith("std::shared_ptr<")
    except Exception:
        return False


def _note_member_store(cursor: Any, stores: dict) -> None:
    """Record ``f_ = create_publisher(...)`` and the ``f_(create_publisher(...))`` initializer.

    *stores* maps the create call's extent to ``(field USR, extent of the
    member reference on the left)`` (lifetime).
    """
    pairs: list[tuple[Any, Any]] = []
    name = cursor.kind.name
    children = list(cursor.get_children())
    if name == "BINARY_OPERATOR" and len(children) == 2:
        op = _ast_binary_operator(cursor) or _token_binary_operator(cursor)
        if op == "=":
            pairs.append((children[0], children[1]))
    elif name == "CALL_EXPR" and cursor.spelling == "operator=" and len(children) in (2, 3):
        pairs.append((children[0], children[-1]))
    elif name == "CONSTRUCTOR":
        # Member initializers: a MEMBER_REF to the field, then its initializer.
        for lhs, rhs in zip(children, children[1:]):
            if lhs.kind.name == "MEMBER_REF" and lhs.referenced is not None \
                    and lhs.referenced.kind.name == "FIELD_DECL":
                pairs.append((lhs, rhs))
    for lhs, rhs in pairs:
        if lhs.kind.name == "MEMBER_REF":
            field = lhs.referenced
        else:
            field = _own_field(lhs)
        if field is None or not _owns_shared(field):
            continue
        call = _strip_wrappers(rhs)
        if call.kind.name == "CALL_EXPR" and call.spelling == "create_publisher":
            stores[_extent_key(call)] = (field.get_usr(), _extent_key(lhs))


# After a reference to a kept publisher member, the text that only reads it:
# a call through it, or .get().
_MEMBER_READ = re.compile(rb"\s*(?:->|\.\s*get\s*\(\s*\))")
# Overloaded operators whose object is only read: ``*f_`` and ``f_->`` (the
# standard library's only; see _read_by_use).
_READING_OPERATORS = {"operator*", "operator->"}
# Overloaded comparisons that only read both operands: ``f_ == nullptr``, ``f_ != other``.
_READING_COMPARISONS = {"operator==", "operator!="}


def _read_by_use(ref: Any, parents: list) -> bool:
    """True when the use of member reference *ref* (under *parents*) only reads it.

    The nearest ancestor past implicit conversions and parentheses decides: a
    dereference (``*f_``, ``f_->``), a copy construction (``auto p = f_;``, a
    by-value argument), a const member call on it (the boolean conversion of
    ``if (f_)``, ``!f_`` and ``static_cast<bool>(f_)``, ``use_count()``) or a
    comparison (``f_ == nullptr``, ``f_ != nullptr``) leaves the member as it
    was. ``std::move(f_)`` reaches the move constructor through the ``move``
    call, so it is not a read.
    """
    for p in reversed(parents):
        kind = p.kind.name
        if kind in ("UNEXPOSED_EXPR", "PAREN_EXPR"):
            continue
        if kind == "MEMBER_REF_EXPR":
            # f_.method(): the member is the object; a const method leaves it.
            method = p.referenced
            try:
                return (method is not None
                        and method.kind.name in ("CXX_METHOD", "CONVERSION_FUNCTION")
                        and method.is_const_method())
            except Exception:
                return False
        if kind != "CALL_EXPR":
            return False
        n_children = len(list(p.get_children()))
        if (p.spelling in _READING_OPERATORS and n_children == 2) \
                or (p.spelling in _READING_COMPARISONS and n_children == 3):
            # Only the standard library's operator; a project overload may
            # take the member by non-const reference and reset it
            # (``Pub & operator*(Pub::SharedPtr & p)``).
            op = p.referenced
            return op is not None and _enclosing_scopes(op)[:1] == ["std"]
        target = p.referenced
        try:
            return (n_children == 1 and target is not None
                    and target.kind.name == "CONSTRUCTOR" and target.is_copy_constructor())
        except Exception:
            return False
    return False


_CLASS_KINDS = ("CLASS_DECL", "STRUCT_DECL", "UNION_DECL", "CLASS_TEMPLATE")
_FUNCTION_KINDS = ("CXX_METHOD", "CONSTRUCTOR", "DESTRUCTOR", "CONVERSION_FUNCTION",
                   "FUNCTION_TEMPLATE", "FUNCTION_DECL")


def _access(cursor: Any) -> str | None:
    """``PUBLIC`` / ``PROTECTED`` / ``PRIVATE`` of a member, or None when unknown."""
    try:
        return cursor.access_specifier.name
    except Exception:
        return None


def _unseen_member_code(cls: Any, own: set[Path], never_runs: Any) -> str | None:
    """A member function or friend of *cls* whose body is not in the files *own*.

    Returns its name, or None when all of the class's code (and that of the
    classes nested in it) is defined in *own* (lifetime). A deleted
    method has no body anywhere, and a private non-virtual method for which
    *never_runs* is true is called by no code (code that could call it is
    itself checked); both are skipped. A friend class counts as unseen.

    Removed three exemptions, each of which let unseen code reset a
    member: a pure virtual method can still have a body in another .cpp and be
    called qualified (``DataNode::clear()``); a const method can reset any
    member through ``const_cast<DataNode *>(this)``; and the node's destructor,
    though it runs after its own node is gone, can reset another, live
    instance's member (``peer_->pub_.reset()``). A destructor whose body is
    seen is checked by _fields_touched_elsewhere, which skips only its uses
    through ``this``.
    """
    definition = cls.get_definition() or cls

    def _defined_here(decl: Any) -> bool:
        target = decl.get_definition()
        loc = target.location.file if target is not None else None
        return loc is not None and Path(loc.name).resolve() in own

    for c in definition.get_children():
        kind = c.kind.name
        if kind in _CLASS_KINDS and c.is_definition():
            nested = _unseen_member_code(c, own, never_runs)
            if nested is not None:
                return nested
        elif kind == "FRIEND_DECL":
            for f in c.get_children():
                if f.kind.name not in _FUNCTION_KINDS:
                    return f"friend {f.spelling or f.kind.name}"
                if not _defined_here(f):
                    return f"friend {f.spelling}"
        elif kind in _FUNCTION_KINDS:
            if _cursor_flag(c, "is_deleted_method"):
                continue
            if not _cursor_flag(c, "is_virtual_method") and never_runs(c):
                continue
            if not _defined_here(c):
                return c.spelling
    return None


def _through_this(ref: Any) -> bool:
    """True when member reference *ref* names a member of ``this`` (``f_``, ``this->f_``)."""
    children = list(ref.get_children())
    if not children:
        return True  # implicit this
    if len(children) != 1:
        return False
    base = children[0]
    while base.kind.name in ("UNEXPOSED_EXPR", "PAREN_EXPR"):
        inner = list(base.get_children())
        if len(inner) != 1:
            return False
        base = inner[0]
    return base.kind.name == "CXX_THIS_EXPR"


def _fields_touched_elsewhere(body: Any, fields: set[str], store_lhs: set[tuple]) -> set[str]:
    """Fields in *fields* that the node's own code may reset, reassign, move or hand out.

    Every reference to the field in the source file and the class's own file,
    outside the recorded create stores and the node's own destructor's uses
    through ``this``, must only read it:
    ``->``, ``.get()``, ``*f_`` or a copy (``_read_by_use``). Any other use
    (``reset()``, ``=``, ``std::move``, a reference binding, a truth test)
    counts as a possible write, which errs on the safe side. A private,
    non-virtual method that no code here refers to never runs and is skipped.
    Code in other translation units is not seen, so when the class (or a class
    nested in it) declares a method, constructor, destructor or friend whose
    definition is not in these files, every field counts as touched: that code
    may reset the member (``void stop() { pub_.reset(); }`` in another .cpp;
    this includes const methods, pure virtual methods and the destructor, see
    _unseen_member_code).
    A public member, or one of a base class, counts as touched as well: code
    outside the class may reset it. A protected member is reset only by a
    subclass, which is another node class whose analysis sees it as a base
    member.
    """
    tu = body.translation_unit
    own: set[Path] = set()
    for name in (tu.spelling, getattr(body.semantic_parent.location.file, "name", None)
                 if body.semantic_parent is not None else None):
        if name:
            own.add(Path(name).resolve())
    sources: dict[str, bytes] = {}
    tops = [top for top in tu.cursor.get_children()
            if top.location.file is not None and Path(top.location.file.name).resolve() in own]
    referenced: set[str] = set()
    for top in tops:
        for c in top.walk_preorder():
            if c.kind.is_reference() or c.kind.is_expression():
                ref = c.referenced
                if ref is not None and ref != c:
                    referenced.add(ref.get_usr())

    def _dead(c: Any) -> bool:
        if c.kind.name != "CXX_METHOD" or not c.is_definition() or c.is_virtual_method():
            return False
        return _unreferenced_private(c)

    def _unreferenced_private(c: Any) -> bool:
        try:
            private = c.access_specifier.name == "PRIVATE"
        except Exception:
            return False
        return private and c.get_usr() not in referenced

    node_class = body.semantic_parent.get_usr() if body.semantic_parent is not None else None
    node = body.semantic_parent
    if node is None:
        return set(fields)
    node_fields = {c.get_usr(): c for c in (node.get_definition() or node).get_children()
                   if c.kind.name == "FIELD_DECL"}
    if _unseen_member_code(node, own, _unreferenced_private):
        return set(fields)
    # A member of a base class is reset by the base's code, which is not scanned;
    # a public member may be reset by any code that holds the node.
    touched: set[str] = {f for f in fields if f not in node_fields
                         or _access(node_fields[f]) not in ("PRIVATE", "PROTECTED")}

    def _node_destructor(c: Any) -> bool:
        # Only the node's own destructor runs after the node is gone; another
        # class's (a scope guard in the constructor) may reset the member early.
        parent = c.semantic_parent
        return (c.kind.name == "DESTRUCTOR" and node_class is not None
                and parent is not None and parent.get_usr() == node_class)

    def _visit(c: Any, parents: list, in_destructor: bool = False) -> None:
        if _dead(c):
            return
        in_destructor = in_destructor or _node_destructor(c)
        if c.kind.name == "MEMBER_REF_EXPR" and c.referenced is not None:
            usr = c.referenced.get_usr()
            # In the node's destructor its own members go with it; a member of
            # another instance (peer_->pub_) may still be live.
            if usr in fields and usr not in touched and _extent_key(c) not in store_lhs \
                    and not (in_destructor and _through_this(c)):
                fname, _start, end = _extent_key(c)
                try:
                    raw = sources.setdefault(fname, _read_source_bytes(fname))
                except (OSError, TypeError):
                    raw = b""
                if (end is None or not _MEMBER_READ.match(raw, end)) \
                        and not _read_by_use(c, parents):
                    touched.add(usr)
        parents.append(c)
        for ch in c.get_children():
            _visit(ch, parents, in_destructor)
        parents.pop()

    for top in tops:
        _visit(top, [])
    return touched


def _undecide_unkept_publishers(body: Any, publishers: list) -> None:
    """Publishers the node may not keep alive are undecided (lifetime).

    A publisher counts as made on every path only when its create call is
    assigned straight to a member of this node (``f_ = create_publisher(...)``
    or a member initializer), no other create call is stored in that member,
    and the node's own code only reads the member. A publisher in a local
    variable, a container or a discarded result, or in a member set twice or
    reset, may be gone while the reader still expects it: an overcount.
    """
    kept = [getattr(p, "_kept_in", None) for p in publishers]
    stores_per_field = Counter(k[0] for k in kept if k is not None)
    candidates = []
    for p, k in zip(publishers, kept):
        if p.unconditional is not True:
            continue
        if k is None or stores_per_field[k[0]] > 1:
            p.unconditional = None
        else:
            candidates.append((p, k[0]))
    if not candidates:
        return
    touched = _fields_touched_elsewhere(
        body, {f for _p, f in candidates}, {k[1] for k in kept if k is not None})
    for p, field in candidates:
        if field in touched:
            p.unconditional = None
