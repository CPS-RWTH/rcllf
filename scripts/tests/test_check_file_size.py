# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""scripts/check_file_size.py: the limit, the listed ceilings and --write."""
import importlib.util
import json
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location('check_file_size',
                                               ROOT / 'scripts' / 'check_file_size.py')
C = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(C)


def test_an_unlisted_file_over_the_limit_is_named():
    problems = C.check({'tools/a.py': 11, 'tools/b.py': 10}, {}, limit=10)
    assert problems == ['tools/a.py: 11 lines, the limit is 10. Split the file.']


def test_a_listed_file_may_not_pass_its_ceiling():
    known = {'tools/a.py': 20}
    assert C.check({'tools/a.py': 20}, known, limit=10) == []
    problems = C.check({'tools/a.py': 21}, known, limit=10)
    assert problems == ['tools/a.py: 21 lines, its entry in scripts/known-large-files.json '
                        'allows 20. Move the new code to another file.']


def test_write_lowers_ceilings_and_drops_files_under_the_limit():
    known = {'tools/a.py': 20, 'tools/b.py': 30, 'tools/gone.py': 40}
    sizes = {'tools/a.py': 15, 'tools/b.py': 9}
    # a shrank, b is under the limit now, gone.py is not in this tree and stays.
    assert C.shrunk(sizes, known, limit=10) == {'tools/a.py': 15, 'tools/gone.py': 40}


def test_write_never_raises_a_ceiling():
    assert C.shrunk({'tools/a.py': 25}, {'tools/a.py': 20}, limit=10) == {'tools/a.py': 20}


def _repo(tmp_path, files, known):
    subprocess.run(['git', 'init', '-q'], cwd=tmp_path, check=True)
    for name, lines in files.items():
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('x\n' * lines)
    (tmp_path / 'scripts').mkdir(exist_ok=True)
    (tmp_path / C.KNOWN).write_text(json.dumps(known))
    subprocess.run(['git', 'add', '-A'], cwd=tmp_path, check=True)


def test_main_fails_on_a_grown_file_and_passes_after_a_split(tmp_path, capsys):
    _repo(tmp_path, {'tools/big.py': C.LIMIT + 5, 'docs/long.md': C.LIMIT + 50},
          {'tools/big.py': C.LIMIT + 4})
    assert C.main(['--root', str(tmp_path)]) == 1
    assert f'tools/big.py: {C.LIMIT + 5} lines' in capsys.readouterr().out
    (tmp_path / 'tools/big.py').write_text('x\n' * 10)
    assert C.main(['--root', str(tmp_path), '--write']) == 0
    assert json.loads((tmp_path / C.KNOWN).read_text()) == {}


def test_the_repository_is_inside_its_limits():
    assert C.main(['--root', str(ROOT)]) == 0
