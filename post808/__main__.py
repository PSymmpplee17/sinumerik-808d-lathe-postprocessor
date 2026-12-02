"""CLI: python -m post808 build <project.json> [-o OUT.MPF]"""
import argparse
import json
import sys
from pathlib import Path

from post808.checks import validate_program_name
from post808.model import load_project
from post808.post_siemens import render_program


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="post808")
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("build", help="собрать .MPF из проекта .json")
    b.add_argument("project")
    b.add_argument("-o", "--output")
    a = ap.parse_args(argv)
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except (AttributeError, ValueError):
        pass
    try:
        project = load_project(a.project)
    except OSError as e:
        print("Не удалось открыть проект: %s" % (e.strerror or e))
        return 2
    except json.JSONDecodeError as e:
        print("Файл проекта не является корректным JSON: %s" % e)
        return 2
    except ValueError as e:
        print("Неверный проект: %s" % e)
        return 2
    except (KeyError, TypeError) as e:
        print("Неверная структура проекта: %s: %s" % (type(e).__name__, e))
        return 2
    out = Path(a.output) if a.output else Path(a.project).resolve().parent / (project.name + ".MPF")
    bad_name = validate_program_name(out.stem)  # the file name is the program name on the controller
    if bad_name:
        print("ERROR NAME: имя файла «%s»: %s" % (out.name, bad_name))
        return 1

    def failed(code: int) -> int:
        if out.exists():
            print("WARNING: файл %s уже существует и НЕ обновлён: это старая версия программы, не используйте её" % out)
        return code

    try:
        res = render_program(project)
    except Exception as e:  # last resort: never a traceback at the machine-shop
        print("внутренняя ошибка: %s: %s" % (type(e).__name__, e))
        return failed(3)
    for i in res.issues:
        print("%s %s: %s" % (i.level.upper(), i.code, i.message))
    if not res.ok:
        return failed(1)
    try:
        res.text.encode("ascii")  # check before open() so no partial file is left
        with open(out, "w", encoding="ascii", newline="") as f:
            f.write(res.text)
    except UnicodeEncodeError:
        print("ERROR ASCII: в программе есть не-ASCII символы, файл не записан")
        return failed(1)
    except OSError as e:
        print("Не удалось записать файл: %s" % (e.strerror or e))
        return failed(1)
    print("Записано: %s" % out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
