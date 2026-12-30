"""MkDocs hook: the site in Spanish. The translation of docs/x.md is docs/x.es.md (mkdocs-static-i18n).

- A translated page keeps the anchors of the English one, so that the same links work in both languages.
- It says so when the English page has changed since it was translated (scripts/check_translations.py).
- The 3D views it opens speak Spanish (javascripts/spanish.mjs).
- The pages that a script writes (results.md, scenarios.md) are translated here, phrase by phrase.
"""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "site_hooks"))
import check_translations as tr
from generated_es import translate

STALE = """!!! warning "Traducción por actualizar"
    La versión inglesa de esta página ha cambiado desde que se tradujo. Si algo no coincide, vale
    [la inglesa]({url}).

"""

# The pages of the 3D views, which take the language in their address.
VIEW = re.compile(r"(media/\w+_3d/index\.html)(\?[^)#\s\"]*)?")


def with_anchors(markdown, english):
    """The headings of the Spanish text with the anchors that the site gives to the English ones."""
    ids, n, out = tr.anchors(english), 0, []
    for line, heading in tr.lines(markdown):
        if heading and n < len(ids) and not re.search(r"\{[^}]*#[^}]*\}\s*$", line):
            line = f"{line.rstrip()} {{ #{ids[n]} }}"
        n += heading
        out.append(line)
    return "\n".join(out)


def on_page_markdown(markdown, page, config, **_):
    if not page.url.startswith("es/"):
        return None
    src, view = page.file.src_uri, lambda m: m.group(1) + (m.group(2) + "&" if m.group(2) else "?") + "lang=es"
    if not src.endswith(".es.md"):  # written by a script, or only in English
        return VIEW.sub(view, with_anchors(translate(src, markdown) or markdown, markdown))
    english = (ROOT / "docs" / tr.english(src)).read_text(encoding="utf-8")
    text = with_anchors(VIEW.sub(view, markdown), english)
    if page.meta.get("english") != tr.digest(english):
        url = config["site_url"] + re.sub(r"(^|/)(index|README)\.md$", r"\1", tr.english(src)).replace(".md", "/")
        first = re.search(r"^# .*$", text, re.MULTILINE)
        at = first.end() + 1 if first else 0
        text = text[:at] + "\n" + STALE.format(url=url) + text[at:]
    return text
