import json
import subprocess
import sys
from pathlib import Path

from post808.model import load_project, save_project
from post808.post_siemens import render_program
from tests.conftest import sample_project

ROOT = Path(__file__).resolve().parent.parent


def run(*args):
    return subprocess.run([sys.executable, "-m", "post808", *map(str, args)], cwd=str(ROOT),
                          capture_output=True, text=True, encoding="utf-8")


def test_cli_writes_file(tmp_path):
    src = tmp_path / "p.json"
    save_project(sample_project(), src)
    r = run("build", src)
    assert r.returncode == 0, r.stdout + r.stderr
    text = (tmp_path / "TEST.MPF").read_text()
    assert "M30" in text and text.index("M30") < text.index("\nCON1:\n")
    out = tmp_path / "X.MPF"
    assert run("build", src, "-o", out).returncode == 0 and out.exists()


def test_cli_errors_no_file(tmp_path):
    p = sample_project()
    p.name = "ВАЛ"
    src = tmp_path / "p.json"
    save_project(p, src)
    r = run("build", src)
    assert r.returncode == 1 and "NAME" in r.stdout and "ERROR" in r.stdout
    assert not list(tmp_path.glob("*.MPF"))


def test_cli_load_errors(tmp_path):
    assert run("build", tmp_path / "none.json").returncode == 2
    bad = tmp_path / "bad.json"
    bad.write_text("{", encoding="utf-8")
    r = run("build", bad)
    assert r.returncode == 2 and "Traceback" not in r.stderr
    bad.write_text(json.dumps({"name": "A"}), encoding="utf-8")
    assert run("build", bad).returncode == 2


def test_examples_build_clean():
    from datetime import date
    files = sorted((ROOT / "examples").glob("*.json"))
    assert len(files) == 5
    for p in files:
        proj = load_project(p)
        res = render_program(proj, today=date(2026, 12, 2))
        assert res.ok, (p, res.issues)
        with open(ROOT / "examples" / "out" / (proj.name + ".MPF"), newline="") as f:
            assert res.text == f.read(), p
