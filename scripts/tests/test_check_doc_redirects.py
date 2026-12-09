# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""scripts/check_doc_redirects.py: pages, redirects and old paths the site lost."""
import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location('check_doc_redirects',
                                               ROOT / 'scripts' / 'check_doc_redirects.py')
C = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(C)

PAGE_LIST = ROOT / 'scripts' / 'tests' / 'fixtures' / 'doc_redirects' / 'v0.2.2-pages.txt'
REDIRECT = ('<!doctype html><html><head><meta http-equiv="refresh" '
            'content="0; url=../../guides/federation/"></head></html>')


def _site(tmp_path, files):
    site = tmp_path / 'site'
    for rel, text in files.items():
        path = site / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    site.mkdir(exist_ok=True)
    return site


def _list(tmp_path, lines):
    page_list = tmp_path / 'pages.txt'
    page_list.write_text('\n'.join(lines) + '\n')
    return page_list


def test_a_page_and_a_redirect_are_both_served(tmp_path, capsys):
    site = _site(tmp_path, {
        'index.html': '<html>home</html>',
        'reference/cli/index.html': '<html>cli</html>',
        'features/federation/index.html': REDIRECT,
        'getting-started/index.html': REDIRECT,
    })
    page_list = _list(tmp_path, ['# v0 pages', '', 'index.md', 'reference/cli.md',
                                 'features/federation.md', 'getting-started/index.md'])
    assert C.main([str(page_list), str(site)]) == 0
    assert capsys.readouterr().out == 'checked 4 old paths: 2 pages, 2 redirects, 0 missing\n'


def test_every_lost_path_is_named_and_the_exit_code_is_1(tmp_path, capsys):
    site = _site(tmp_path, {'reference/cli/index.html': '<html>cli</html>'})
    page_list = _list(tmp_path, ['reference/cli.md', 'features/plants.md', 'design/glossary.md'])
    assert C.main([str(page_list), str(site)]) == 1
    assert capsys.readouterr().out.splitlines() == [
        f'features/plants.md: neither a page nor a redirect in {site}',
        f'design/glossary.md: neither a page nor a redirect in {site}',
        'checked 3 old paths: 1 pages, 0 redirects, 2 missing',
    ]


def test_a_section_index_is_not_served_by_a_page_of_the_same_name(tmp_path):
    # features/index.md is features/index.html, never features/index/index.html.
    site = _site(tmp_path, {'features/index/index.html': '<html></html>'})
    assert C.served_as('features/index.md', site) is None
    assert C.html_candidates('features/index.md') == ['features/index.html']
    assert C.html_candidates('index.md') == ['index.html']


def test_a_site_without_directory_urls_is_read_too(tmp_path):
    site = _site(tmp_path, {'features/federation.html': REDIRECT,
                            'reference/cli.html': '<html>cli</html>'})
    assert C.served_as('features/federation.md', site) == 'redirect'
    assert C.served_as('reference/cli.md', site) == 'page'


def test_a_missing_page_list_or_site_is_a_usage_error(tmp_path, capsys):
    site = _site(tmp_path, {})
    assert C.main([str(tmp_path / 'none.txt'), str(site)]) == 2
    page_list = _list(tmp_path, ['index.md'])
    assert C.main([str(page_list), str(tmp_path / 'no-site')]) == 2
    err = capsys.readouterr().err
    assert 'page list' in err and 'site directory' in err


def test_the_committed_page_list_is_the_nav_of_the_last_release():
    pages = C.read_pages(PAGE_LIST)
    assert len(pages) == len(set(pages)) == 58
    assert all(p.endswith('.md') and not p.startswith(('/', 'docs/')) for p in pages)
    for old in ('index.md', 'getting-started/index.md', 'features/index.md',
                'reference/ros2-lf-binding.md', 'design/adr/0001-lf-owns-time.md'):
        assert old in pages
