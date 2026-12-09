#!/usr/bin/env python3
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""Check that every old docs page path is still served by a built site.

The page list names one Markdown path per line, relative to ``docs/`` (for example
``features/federation.md``). Empty lines and lines that start with ``#`` are skipped.
A path is served when the built site holds its HTML file, as a page or as a
redirect of the ``mkdocs-redirects`` plugin. Both URL styles of MkDocs are read:
``features/federation/index.html`` and ``features/federation.html``.

Exit 1 and one line per old path that the site does not serve.

Usage::

    mkdocs build --strict
    python3 scripts/check_doc_redirects.py \\
        scripts/tests/fixtures/doc_redirects/v0.2.2-pages.txt site
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

_REDIRECT_MARK = 'http-equiv="refresh"'


def read_pages(page_list: Path) -> list[str]:
    """The old page paths of ``page_list``, in file order."""
    pages = []
    for line in page_list.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line and not line.startswith("#"):
            pages.append(line)
    return pages


def html_candidates(page: str) -> list[str]:
    """The site files that can serve the Markdown path ``page``."""
    stem = page[: -len(".md")] if page.endswith(".md") else page
    if stem == "index" or stem.endswith("/index"):
        return [stem + ".html"]
    return [stem + "/index.html", stem + ".html"]


def served_as(page: str, site: Path) -> str | None:
    """``"page"``, ``"redirect"`` or None when ``site`` does not serve ``page``."""
    for candidate in html_candidates(page):
        html = site / candidate
        if html.is_file():
            text = html.read_text(encoding="utf-8", errors="replace")
            return "redirect" if _REDIRECT_MARK in text else "page"
    return None


def check(pages: list[str], site: Path) -> tuple[dict[str, int], list[str]]:
    """Count the served paths by kind and list the paths that are not served."""
    counts = {"page": 0, "redirect": 0}
    missing = []
    for page in pages:
        kind = served_as(page, site)
        if kind is None:
            missing.append(page)
        else:
            counts[kind] += 1
    return counts, missing


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("page_list", type=Path, help="file with one old docs path per line")
    parser.add_argument("site", type=Path, help="built site directory")
    args = parser.parse_args(argv)
    if not args.page_list.is_file():
        print(f"error: page list {args.page_list} does not exist", file=sys.stderr)
        return 2
    if not args.site.is_dir():
        print(f"error: site directory {args.site} does not exist", file=sys.stderr)
        return 2
    pages = read_pages(args.page_list)
    counts, missing = check(pages, args.site)
    for page in missing:
        print(f"{page}: neither a page nor a redirect in {args.site}")
    print(f"checked {len(pages)} old paths: {counts['page']} pages, "
          f"{counts['redirect']} redirects, {len(missing)} missing")
    return 1 if missing else 0


if __name__ == "__main__":
    sys.exit(main())
