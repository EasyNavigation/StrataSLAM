"""The check of the site's Spanish pages (scripts/check_translations.py): what each one has to share with the English page."""
import importlib.util
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[2] / "scripts" / "check_translations.py"
spec = importlib.util.spec_from_file_location("check_translations", SCRIPT)
assert spec and spec.loader
tr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tr)

ENGLISH = """# Title

A [link](a.md).

```bash
# not a heading
strataslam doctor my.yaml  # check it
```

## Part

| a | b |
| --- | --- |
"""
SPANISH = """# Título

Un [enlace](a.md).

```bash
# no es un título
strataslam doctor my.yaml  # compruébalo
```

## Parte

| a | b |
| --- | --- |
"""


@pytest.fixture
def pages(tmp_path):
    (tmp_path / "x.md").write_text(ENGLISH)
    (tmp_path / "x.es.md").write_text(SPANISH)
    tr.mark(tmp_path / "x.es.md")
    return tmp_path


def test_a_translation_of_the_same_page_has_nothing_to_say(pages):
    assert tr.check(pages / "x.md") == []


def test_a_change_in_english_is_said_until_it_is_marked_again(pages):
    (pages / "x.md").write_text(ENGLISH.replace("A [link]", "Another [link]"))
    assert tr.check(pages / "x.md") == ["the English page has changed since"]
    tr.mark(pages / "x.es.md")
    assert tr.check(pages / "x.md") == []
    assert (pages / "x.es.md").read_text().count("english: ") == 1


def test_the_mark_goes_into_the_page_s_own_header(pages):
    (pages / "x.es.md").write_text("---\nhide:\n  - toc\n---\n\n" + SPANISH)
    tr.mark(pages / "x.es.md")
    text = (pages / "x.es.md").read_text()
    assert text.startswith("---\nenglish: ") and "\nhide:\n  - toc\n---\n" in text


@pytest.mark.parametrize("change, said", [
    (("my.yaml", "mi.yaml"), "a command or a profile"),
    (("## Parte", "Parte"), "headings"),
    (("## Parte", "### Parte"), "headings"),
    (("| --- | --- |\n", ""), "table rows"),
    (("[enlace](a.md)", "enlace"), "links"),
])
def test_what_a_translation_lost_is_said(pages, change, said):
    path = pages / "x.es.md"
    path.write_text(path.read_text().replace(*change))
    found = tr.check(pages / "x.md")
    assert len(found) == 1 and said in found[0]


def test_a_page_without_translation_is_said(pages):
    (pages / "y.md").write_text("# Y\n")
    assert tr.check(pages / "y.md") == ["not translated"]


def test_a_formula_that_differs_is_said_and_a_dollar_in_code_is_none(pages):
    en, es = "\n`$HOME/$x$` and $a^2$\n\n$$\nb = 1\n$$\n", "\n`$HOME/$y$` y $a^2$\n\n$$\nb = 1\n$$\n"
    (pages / "x.md").write_text(ENGLISH + en)
    path = pages / "x.es.md"
    text = path.read_text() + es
    path.write_text(text)
    tr.mark(path)
    assert tr.check(pages / "x.md") == []
    path.write_text(path.read_text().replace("b = 1", "b = 2"))
    assert tr.check(pages / "x.md") == ["a formula is not the one in English"]
