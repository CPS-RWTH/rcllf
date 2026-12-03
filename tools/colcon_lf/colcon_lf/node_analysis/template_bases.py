# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""Template base classes: analyse a concrete copy of the base.

A node ``class Echo : public EchoBase<std_msgs::msg::Int32>`` creates its
endpoints in the template's constructor. libclang exposes neither the implicit
instantiation ``EchoBase<Int32>`` (no children) nor a usable template pattern:
in the dependent AST the ``create_subscription<MsgT>`` call has no name and no
template argument. The analyzer therefore parses the translation unit once
more with in-memory edits:

* a copy of the template base, renamed ``rcllf_mono_<Base>_<n>``, in which each
  use of a template parameter is replaced by the argument the node passes
  (``MsgT`` becomes ``std_msgs::msg::Int32``), is placed in the template's
  namespace just before the class that names the base;
* that class (and its out-of-line members) names the copy instead of
  ``EchoBase<Int32>``.

The copy is written on one line, so every line number stays where it was. The
files on disk are not changed: the generated code compiles the original source.

Forms the copy cannot express are refused (RCLLF-H015 with the reason):
a value or template template parameter, a parameter pack, a template base
whose own base is a template or depends on a parameter, a template with
partial or explicit specialisations, members defined outside the class body,
a template nested in a class, and preprocessor lines inside the class body.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path
import re
from typing import Any

MONO_PREFIX = "rcllf_mono_"

_SYSTEM_FILE_PREFIXES = ("/opt/", "/usr/")


@dataclass
class SubstitutionPlan:
    """Edits for a re-parse, and the template bases that cannot be substituted."""

    # (path, new file text) for libclang's ``unsaved_files``.
    unsaved: list[tuple[str, str]] = field(default_factory=list)
    # Copy class name -> the base as the node names it, e.g. ``EchoBase<Int32>``.
    display: dict[str, str] = field(default_factory=dict)
    # Qualified template name -> why it stays refused.
    refused: dict[str, str] = field(default_factory=dict)
    # Qualified template names a copy was planned for.
    planned: list[str] = field(default_factory=list)


def _kinds():
    from clang.cindex import CursorKind
    return CursorKind


def _same(a: Any, b: Any) -> bool:
    """Cursor equality that tolerates a missing parent."""
    return a is not None and b is not None and a == b


def _is_workspace(cursor: Any) -> bool:
    loc = cursor.location.file
    return loc is not None and not loc.name.startswith(_SYSTEM_FILE_PREFIXES)


def qualified_name(cursor: Any) -> str:
    """``ns::Cls`` from the semantic parents (``(anonymous)`` for unnamed namespaces)."""
    CursorKind = _kinds()
    parts = [cursor.spelling]
    parent = cursor.semantic_parent
    while parent is not None and parent.kind != CursorKind.TRANSLATION_UNIT:
        parts.append(parent.spelling or "(anonymous)")
        parent = parent.semantic_parent
    return "::".join(reversed(parts))


def _namespace_chain(cursor: Any) -> list[Any] | None:
    """Namespaces enclosing *cursor*, outermost first; None if a class encloses it."""
    CursorKind = _kinds()
    chain: list[Any] = []
    parent = cursor.semantic_parent
    while parent is not None and parent.kind != CursorKind.TRANSLATION_UNIT:
        if parent.kind != CursorKind.NAMESPACE:
            return None
        chain.append(parent)
        parent = parent.semantic_parent
    return list(reversed(chain))


def _scope_chain(cursor: Any) -> list[Any] | None:
    """The namespace chain of a scope cursor itself (namespace or translation unit)."""
    CursorKind = _kinds()
    if cursor.kind == CursorKind.TRANSLATION_UNIT:
        return []
    if cursor.kind != CursorKind.NAMESPACE:
        return None
    outer = _namespace_chain(cursor)
    return None if outer is None else [*outer, cursor]


def _is_prefix(short: list[Any], long: list[Any]) -> bool:
    return len(short) <= len(long) and all(a == b for a, b in zip(short, long))


def _balanced_end(spellings: list[str], i: int) -> int | None:
    """Index just past the ``>`` closing the ``<`` at *i* (``>>`` closes two)."""
    depth = 0
    j = i
    while j < len(spellings):
        s = spellings[j]
        if s == "<":
            depth += 1
        elif s == ">":
            depth -= 1
        elif s == ">>":
            depth -= 2
        elif s in ("(", "[", "{"):
            # A bracketed expression inside the argument list: skip it whole.
            close = {"(": ")", "[": "]", "{": "}"}[s]
            nest = 0
            while j < len(spellings):
                if spellings[j] == s:
                    nest += 1
                elif spellings[j] == close:
                    nest -= 1
                    if nest == 0:
                        break
                j += 1
        if depth <= 0 and s in (">", ">>"):
            return j + 1 if depth == 0 else None
        j += 1
    return None


def _template_params(template: Any) -> tuple[list[str], str | None]:
    """Type parameter names in order, or a reason the form is not supported."""
    CursorKind = _kinds()
    names: list[str] = []
    for ch in template.get_children():
        if ch.kind == CursorKind.TEMPLATE_NON_TYPE_PARAMETER:
            return [], f"template parameter '{ch.spelling}' is a value, not a type"
        if ch.kind == CursorKind.TEMPLATE_TEMPLATE_PARAMETER:
            return [], f"template parameter '{ch.spelling}' is itself a template"
        if ch.kind == CursorKind.TEMPLATE_TYPE_PARAMETER:
            if not ch.spelling:
                return [], "a template parameter has no name"
            names.append(ch.spelling)
    return names, None


def _header_end(spellings: list[str]) -> int | None:
    """Index of the class key after ``template < ... >``."""
    if not spellings or spellings[0] != "template" or len(spellings) < 2:
        return None
    end = _balanced_end(spellings, 1)
    if end is None or end >= len(spellings):
        return None
    if spellings[end] not in ("class", "struct"):
        return None
    return end


def _unsupported(template: Any, params: list[str], preorder: list[Any]) -> str | None:
    """Why *template* cannot be copied, or None."""
    CursorKind = _kinds()
    if _namespace_chain(template) is None:
        return f"it is declared inside class {template.semantic_parent.spelling}"
    tokens = [t.spelling for t in template.get_tokens()]
    head = _header_end(tokens)
    if head is None:
        return "its template header could not be read"
    if "..." in tokens[:head]:
        return "it has a parameter pack"
    if any(t == "#" for t in tokens) or any("\n" in t for t in tokens):
        return "its class body holds a preprocessor line or a multi-line token"
    for ch in template.get_children():
        if ch.kind != CursorKind.CXX_BASE_SPECIFIER:
            continue
        spec_tokens = [t.spelling for t in ch.get_tokens()]
        if any(c.kind == CursorKind.TEMPLATE_REF for c in ch.get_children()) or any(
                p in spec_tokens for p in params):
            return (f"its own base '{ch.type.spelling}' is a template or depends "
                    "on a template parameter")
    # The class name inside the body may name the class itself only.
    name = template.spelling
    for i, s in enumerate(tokens[head:], start=head):
        if s == name and i + 1 < len(tokens) and tokens[i + 1] == "<":
            end = _balanced_end(tokens, i + 1)
            if end is None or tokens[i + 2:end - 1] != _join_params(params):
                return "it names another specialisation of itself"
    scope = template.semantic_parent
    for c in preorder:
        if c.kind in (CursorKind.CLASS_TEMPLATE_PARTIAL_SPECIALIZATION,
                      CursorKind.CLASS_DECL, CursorKind.STRUCT_DECL) \
                and c.spelling == name and not _same(c, template) \
                and _same(c.semantic_parent, scope) and "<" in (c.displayname or "") \
                and c.is_definition():
            return "it has partial or explicit specialisations"
        if c.kind in (CursorKind.CXX_METHOD, CursorKind.CONSTRUCTOR, CursorKind.DESTRUCTOR,
                      CursorKind.FUNCTION_TEMPLATE, CursorKind.CONVERSION_FUNCTION,
                      CursorKind.VAR_DECL) \
                and _same(c.semantic_parent, template) \
                and not _same(c.lexical_parent, template):
            return f"member '{c.spelling}' is defined outside the class body"
    return None


def _join_params(params: list[str]) -> list[str]:
    out: list[str] = []
    for i, p in enumerate(params):
        if i:
            out.append(",")
        out.append(p)
    return out


def written_type(arg_type: Any) -> str:
    """A spelling of a template argument type that is valid in any scope.

    The spelling as written when it is qualified (``std_msgs::msg::Int32``),
    else the canonical one with a ROS message's allocator argument dropped
    (``Int32_<std::allocator<void>>`` is what the ``Int32`` typedef names).
    """
    spelling = arg_type.spelling
    if "::" in spelling:
        return spelling
    canonical = arg_type.get_canonical().spelling
    return re.sub(r"_<std::allocator<void>\s*>", "", canonical) or spelling


def _copy_text(template: Any, params: list[str], args: list[str], new_name: str) -> str:
    """The template's class definition on one line, renamed, parameters substituted.

    Each use of a parameter becomes the argument's spelling, so the analysis
    reads ``create_subscription<std_msgs::msg::Int32>`` as it would in a
    plain base class. A name after ``.``, ``->`` or ``::`` is another
    scope's and stays.
    """
    tokens = [t.spelling for t in template.get_tokens()]
    head = _header_end(tokens)
    body = tokens[head:]
    subst = dict(zip(params, args))
    out: list[str] = []
    i = 0
    while i < len(body):
        s = body[i]
        after_scope = i > 0 and body[i - 1] in (".", "->", "::")
        if s == template.spelling and not (i > 0 and body[i - 1] in (".", "->")):
            out.append(new_name)
            if i + 1 < len(body) and body[i + 1] == "<":
                end = _balanced_end(body, i + 1)
                i = end if end is not None else i + 1
                continue
            i += 1
            continue
        if s in subst and not after_scope:
            out.append(subst[s])
        else:
            out.append(s)
        i += 1
    return " ".join(out) + " ;"


def _owner_occurrences(
    owner: Any, template: Any, arg_tokens: list[str], preorder: list[Any],
) -> list[tuple[Any, Any, int]]:
    """``(first token, last token, after ::)`` of each ``Base<args>`` / ``Base`` in *owner*.

    *owner*'s own extent and its members defined out of line. An occurrence
    with other template arguments names another specialisation and is kept.
    """
    CursorKind = _kinds()
    scopes = [owner]
    for c in preorder:
        if c.kind in (
                CursorKind.CXX_METHOD, CursorKind.CONSTRUCTOR, CursorKind.DESTRUCTOR,
                CursorKind.FUNCTION_TEMPLATE, CursorKind.CONVERSION_FUNCTION) \
                and _same(c.semantic_parent, owner) and not _same(c.lexical_parent, owner):
            scopes.append(c)
    found = []
    for scope in scopes:
        toks = list(scope.get_tokens())
        spell = [t.spelling for t in toks]
        for i, s in enumerate(spell):
            if s != template.spelling:
                continue
            last = i
            if i + 1 < len(spell) and spell[i + 1] == "<":
                end = _balanced_end(spell, i + 1)
                if end is None or "".join(spell[i + 2:end - 1]) != "".join(arg_tokens):
                    continue
                last = end - 1
            found.append((toks[i], toks[last], i > 0 and spell[i - 1] == "::"))
    return found


def _insertion_point(owner: Any, template: Any) -> tuple[Any, list[Any]] | None:
    """The declaration to insert the copy before, and the namespaces to reopen."""
    CursorKind = _kinds()
    t_chain = _namespace_chain(template)
    if t_chain is None:
        return None
    cur = owner
    while True:
        parent = cur.lexical_parent
        if parent is None:
            return None
        chain = _scope_chain(parent)
        if chain is not None and _is_prefix(chain, t_chain):
            return cur, t_chain[len(chain):]
        if parent.kind == CursorKind.TRANSLATION_UNIT:
            return None
        cur = parent


def plan_substitution(
    class_cursor: Any, bases: list[Any], preorder: list[Any],
) -> SubstitutionPlan:
    """Plan the copies for every workspace template base the node family names.

    *bases* are the non-template workspace bases of *class_cursor* (each may
    itself name a template base). Nothing is parsed here.
    """
    CursorKind = _kinds()
    plan = SubstitutionPlan()
    edits: dict[str, list[tuple[int, int, str]]] = {}
    counter = 0
    for owner in [class_cursor, *bases]:
        for spec in owner.get_children():
            if spec.kind != CursorKind.CXX_BASE_SPECIFIER:
                continue
            tref = next((c for c in spec.get_children()
                         if c.kind == CursorKind.TEMPLATE_REF), None)
            if tref is None or tref.referenced is None:
                continue
            tmpl = tref.referenced
            if tmpl.kind != CursorKind.CLASS_TEMPLATE or not _is_workspace(tmpl):
                continue
            definition = tmpl if tmpl.is_definition() else tmpl.get_definition()
            if definition is None:
                continue
            qname = qualified_name(definition)
            params, reason = _template_params(definition)
            if reason is None:
                reason = _unsupported(definition, params, preorder)
            spec_type = spec.type
            n_args = spec_type.get_num_template_arguments() if spec_type else -1
            if reason is None and n_args != len(params):
                reason = (f"{n_args} template arguments for {len(params)} "
                          "parameters could not be matched")
            args: list[str] = []
            if reason is None:
                from clang.cindex import TypeKind
                for k in range(n_args):
                    a = spec_type.get_template_argument_type(k)
                    if a.kind == TypeKind.INVALID:
                        reason = f"template argument {k + 1} is not a type"
                        break
                    args.append(written_type(a))
                if any("(anonymous" in a or "(lambda" in a for a in args):
                    reason = "a template argument has no name that can be written"
            spell = [t.spelling for t in spec.get_tokens()]
            try:
                at = spell.index(definition.spelling)
            except ValueError:
                at = -1
            end = _balanced_end(spell, at + 1) if 0 <= at < len(spell) - 1 \
                and spell[at + 1] == "<" else None
            arg_tokens = spell[at + 2:end - 1] if end else []
            where = _insertion_point(owner, definition) if reason is None else None
            if reason is None and where is None:
                reason = f"no place to put a concrete copy before {owner.spelling}"
            if reason is None:
                anchor, reopen = where
                t_end = definition.extent.end
                a_start = anchor.extent.start
                if (t_end.file is not None and a_start.file is not None
                        and t_end.file.name == a_start.file.name
                        and t_end.offset > a_start.offset):
                    reason = f"{owner.spelling} is declared before the template ends"
            if reason is not None:
                plan.refused.setdefault(qname, reason)
                continue
            new_name = f"{MONO_PREFIX}{definition.spelling}_{counter}"
            counter += 1
            copy = _copy_text(definition, params, args, new_name)
            for ns in reversed(reopen):
                copy = f"namespace {ns.spelling} {{ {copy} }}"
            fname = a_start.file.name
            edits.setdefault(fname, []).append((a_start.offset, a_start.offset, copy + " "))
            chain = _namespace_chain(definition) or []
            qualified = "::" + "::".join([*(ns.spelling for ns in chain), new_name])
            if any(not ns.spelling for ns in chain):
                qualified = new_name
            for first, last, after_scope in _owner_occurrences(
                    owner, definition, arg_tokens, preorder):
                f = first.extent.start.file
                if f is None:
                    continue
                text = new_name if after_scope else qualified
                edits.setdefault(f.name, []).append(
                    (first.extent.start.offset, last.extent.end.offset, text))
            plan.display[new_name] = spec_type.spelling if spec_type else qname
            plan.planned.append(qname)
    for fname, file_edits in edits.items():
        try:
            raw = Path(fname).read_bytes()
        except OSError:
            continue
        for start, end, text in sorted(set(file_edits), key=lambda e: (e[0], e[1]),
                                       reverse=True):
            old = raw[start:end]
            raw = raw[:start] + text.encode("utf-8") + b"\n" * old.count(b"\n") + raw[end:]
        plan.unsaved.append((fname, raw.decode("utf-8", errors="replace")))
    return plan


def new_errors(before: Any, after: Any) -> list[str]:
    """Error diagnostics of the re-parse beyond those of the first parse.

    Counted per spelling: a copy that repeats an error the first parse already
    had (the same text, another place) still counts as new.
    """
    old = Counter(d.spelling for d in before.diagnostics if d.severity >= 3)
    new: list[str] = []
    for d in after.diagnostics:
        if d.severity < 3:
            continue
        if old[d.spelling] > 0:
            old[d.spelling] -= 1
        else:
            new.append(d.spelling)
    return new
