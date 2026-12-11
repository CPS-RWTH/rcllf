# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""CLAUDE.md names only what this tree has.

Every path in an inline code span or a fenced block of CLAUDE.md exists in the tree
(a bare file name somewhere in it, a gitlink path through .gitmodules), and every
`docker compose` command names services and profiles of docker-compose.yml. A `cd` in
a code line holds for the rest of that line. Paths into the colcon outputs (install/,
build/, log/ of a workspace) are not checked.
"""
import os
import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
DOC = ROOT / 'CLAUDE.md'

FENCE = re.compile(r'^\s*```')
SPAN = re.compile(r'`([^`\n]+)`')
SHELL_COMMENT = re.compile(r'(?:^|\s)#.*$')
SEPARATOR = re.compile(r'&&|\|\||;|\|')
FILE_NAME = re.compile(
    r'[\w.-]+\.(?:md|py|sh|yml|yaml|toml|txt|json|cff|c|cpp|h|hpp|xml|cfg|lf)')
NOT_A_PATH = set('<>{}*$=:~@')
COLCON_OUTPUTS = {'build', 'install', 'log'}
SKIP_DIRS = {'.git', 'build', 'install', 'log', 'site', '__pycache__', 'node_modules'}
COMPOSE_SUBCOMMANDS = {'run', 'up', 'build', 'exec', 'stop', 'down', 'pull', 'start',
                       'restart', 'logs', 'rm', 'kill', 'create'}
COMPOSE_GLOBAL_VALUE = {'--profile', '-f', '--file', '-p', '--project-name', '--env-file'}
COMPOSE_VALUE = {'-e', '--env', '-v', '--volume', '-w', '--workdir', '--entrypoint', '-u',
                 '--user', '--name', '--publish', '-l', '--label'}


def code_units(text):
    """(line, code) of every fenced block line and every inline code span."""
    in_fence = False
    for n, line in enumerate(text.splitlines(), 1):
        if FENCE.match(line):
            in_fence = not in_fence
            continue
        if in_fence:
            yield n, SHELL_COMMENT.sub('', line)
        else:
            for m in SPAN.finditer(line):
                yield n, m.group(1)


def _clean(token):
    return token.strip('"\'').rstrip(',;)').lstrip('(')


def _path_kind(token):
    if not token or token.startswith(('-', '/')) or NOT_A_PATH & set(token):
        return None
    if '/' in token and token.strip('/'):
        return 'path'
    if FILE_NAME.fullmatch(token):
        return 'name'
    return None


def _placeholder(token):
    return '<' in token or not token


class Tree:
    def __init__(self, root):
        self.root = Path(root)
        self.names = set()
        for _, dirs, files in os.walk(self.root):
            dirs[:] = [d for d in dirs if d not in SKIP_DIRS]
            self.names.update(files)
        mods = self.root / '.gitmodules'
        self.gitlinks = re.findall(r'^\s*path\s*=\s*(\S+)', mods.read_text(), re.M) \
            if mods.is_file() else []
        compose = yaml.safe_load((self.root / 'docker-compose.yml').read_text())
        self.services = set(compose.get('services') or {})
        self.profiles = {p for s in (compose.get('services') or {}).values()
                         for p in (s or {}).get('profiles', [])}

    def has_path(self, rel):
        rel = os.path.normpath(rel)
        parts = rel.split('/')
        if parts[0] in COLCON_OUTPUTS or parts[:2] in (['packages', p] for p in COLCON_OUTPUTS):
            return True
        if (self.root / rel).exists():
            return True
        # A submodule may not be checked out: only the gitlink path itself counts.
        return rel in self.gitlinks


def _compose_problems(tokens, tree):
    problems = []
    i = 2
    while i < len(tokens) and tokens[i].startswith('-'):
        option, glued, value = tokens[i].partition('=')
        if option in COMPOSE_GLOBAL_VALUE and not glued:
            value = tokens[i + 1] if i + 1 < len(tokens) else ''
            i += 1
        i += 1
        if option == '--profile' and not _placeholder(value) and value not in tree.profiles:
            problems.append(f'docker compose profile `{value}` is not in docker-compose.yml')
    if i >= len(tokens) or tokens[i] not in COMPOSE_SUBCOMMANDS:
        return problems
    sub = tokens[i]
    i += 1
    while i < len(tokens):
        token = tokens[i]
        i += 1
        if token.startswith('-'):
            i += token in COMPOSE_VALUE
            continue
        if not _placeholder(token) and token not in tree.services:
            problems.append(f'docker compose service `{token}` is not in docker-compose.yml')
        if sub in ('run', 'exec'):
            break
    return problems


def check(text, root, name='CLAUDE.md'):
    """Return (problems, checked): what does not exist, and every reference looked at."""
    tree = Tree(root)
    problems, checked = [], []
    for n, code in code_units(text):
        cwd = ''
        for segment in SEPARATOR.split(code):
            tokens = [_clean(t) for t in segment.split()]
            if tokens[:2] == ['docker', 'compose']:
                checked.append(' '.join(tokens))
                problems += [f'{name}:{n}: {p}' for p in _compose_problems(tokens, tree)]
                continue
            for k, token in enumerate(tokens):
                if k == 1 and tokens[0] == 'cd' and not _placeholder(token):
                    rel = os.path.normpath(os.path.join(cwd, token))
                    checked.append(rel)
                    if not tree.has_path(rel):
                        problems.append(f'{name}:{n}: `cd {token}`: no such directory')
                    cwd = rel
                    continue
                kind = _path_kind(token)
                if kind == 'path':
                    rel = os.path.join(cwd, token)
                    checked.append(rel)
                    if not tree.has_path(rel):
                        problems.append(f'{name}:{n}: `{token}` does not exist'
                                        + (f' (in {cwd}/)' if cwd else ''))
                elif kind == 'name':
                    checked.append(token)
                    if token not in tree.names and not tree.has_path(os.path.join(cwd, token)):
                        problems.append(f'{name}:{n}: no file `{token}` in the tree')
    return problems, checked


def test_claude_md_names_only_what_the_tree_has():
    problems, checked = check(DOC.read_text(), ROOT, DOC.name)
    assert not problems, '\n'.join(problems)
    assert sum(c.startswith('docker compose') for c in checked) >= 15, checked
    assert sum(not c.startswith('docker compose') for c in checked) >= 40, checked


def _tree(tmp_path):
    (tmp_path / 'packages').mkdir()
    (tmp_path / 'scripts').mkdir()
    (tmp_path / 'scripts' / 'lint.sh').write_text('')
    (tmp_path / 'tools' / 'x' / 'tests').mkdir(parents=True)
    (tmp_path / 'tools' / 'x' / 'package.xml').write_text('')
    (tmp_path / '.gitmodules').write_text('[submodule "r"]\n\tpath = third_party/r\n')
    (tmp_path / 'docker-compose.yml').write_text(
        'services:\n  dev:\n    image: x\n  lf-build:\n    profiles: [lf]\n')
    return tmp_path


def test_existing_references_pass(tmp_path):
    doc = ('Run `scripts/lint.sh`, `docker compose --profile=lf up dev` and\n'
           '`docker compose --profile lf run --rm lf-build a b`,\n'
           'see `package.xml`, `third_party/r` and `ghcr.io/o/r:dev`.\n'
           '```bash\n'
           'cd tools/x && python3 -m pytest tests/ -v   # tests/ is under tools/x\n'
           'cd packages && source install/setup.bash\n'
           'docker compose run --rm -e A=1 dev ros2 launch <pkg> <file>\n'
           '```\n')
    problems, checked = check(doc, _tree(tmp_path))
    assert problems == []
    assert 'tools/x/tests/' in checked and 'package.xml' in checked


def test_a_missing_path_service_or_profile_is_named(tmp_path):
    doc = ('Run `scripts/missing.sh` and see `nothing.md`.\n'
           '```bash\n'
           'cd tools/x && python3 -m pytest test/ -v\n'
           'cd tools/y && ls\n'
           'docker compose run --rm nope\n'
           'docker compose --profile ghost up dev lf-gone\n'
           'docker compose --profile=ghost up dev\n'
           'git submodule update --init third_party/r/src\n'
           '```\n')
    problems, _ = check(doc, _tree(tmp_path))
    assert problems == [
        'CLAUDE.md:1: `scripts/missing.sh` does not exist',
        'CLAUDE.md:1: no file `nothing.md` in the tree',
        'CLAUDE.md:3: `test/` does not exist (in tools/x/)',
        'CLAUDE.md:4: `cd tools/y`: no such directory',
        'CLAUDE.md:5: docker compose service `nope` is not in docker-compose.yml',
        'CLAUDE.md:6: docker compose profile `ghost` is not in docker-compose.yml',
        'CLAUDE.md:6: docker compose service `lf-gone` is not in docker-compose.yml',
        'CLAUDE.md:7: docker compose profile `ghost` is not in docker-compose.yml',
        'CLAUDE.md:8: `third_party/r/src` does not exist',
    ]
