"""MkDocs hook: the search of each language finds the pages of that language, and its formulas can be read.

mkdocs-static-i18n writes one search index with the pages of both. This splits it: search/ keeps the English pages and
es/search/ gets the Spanish ones, whose pages look for it there. Decisions are only in English, and so is their search.

The index has the formulas as TeX, which the results showed raw: they are put in plain characters (J_r⁻¹(log X)).

A word is found with or without its accents, and in the singular if it is searched in the plural (search_words.js).

The page of a wrong address, one for the whole site, is in English and leads to es/404.html from an address under es/.

The build fails if an index is empty or has some TeX left, or if the theme is no longer as this expects.
"""
import html
import json
import re
from pathlib import Path
from urllib.parse import urlsplit

from mkdocs.exceptions import PluginError
from mkdocs.plugins import event_priority

BASE = re.compile(r'(<script id="__config" type="application/json">\{.*?"base": ")([./]+)(")')
FORMULA = re.compile(r'<(span|div) class="arithmatex">(.*?)</\1>', re.DOTALL)
SYMBOLS = {
    "varphi": "φ", "xi": "ξ", "theta": "θ", "rho": "ρ", "pi": "π", "delta": "δ", "approx": "≈", "in": "∈", "times": "×",
    "oplus": "⊕", "int": "∫", "ge": "≥", "le": "≤", "cdot": "·", "qquad": ", ", "bigl": "", "bigr": "", ",": " ", ";": " ",
}
FUNCTIONS = r"\\(exp|log|sin|cos|cot|det)(?![a-zA-Z])"
UP = str.maketrans("0123456789-", "⁰¹²³⁴⁵⁶⁷⁸⁹⁻")
formulas: dict[str, str] = {}  # each one's TeX, with single spaces, and in plain characters


def plain(tex):
    """A formula in plain characters, or an ellipsis if it has something that this does not know."""
    t = html.unescape(tex).strip()[2:-2]  # without its \( \) or \[ \]
    t = re.sub(r"\\(begin|end)\{bmatrix\}", lambda m: "[" if m[1] == "begin" else "]", t)
    t = re.sub(r"\s*&\s*", ", ", t.replace("\\\\", ";"))
    t = re.sub(r"\\(mathrm|mathbb|operatorname)\{(\w+)\}", lambda m: "ℝ" if m[2] == "R" else m[2], t)
    t = re.sub(FUNCTIONS, r" \1 ", t)
    t = re.sub(r"\\([a-zA-Z]+|[,;])", lambda m: SYMBOLS.get(m[1], m[0]), t)
    while (s := re.sub(r"([_^])\{([^{}]*)\}", lambda m: m[1] + m[2] if m[1] == "_" else up(m[2]), t)) != t:
        t = s
    t = re.sub(r"\^([0-9])", lambda m: up(m[1]), t)
    t = re.sub(r"\s+", " ", t)
    t = re.sub(r"\\frac\{([^{}]*)\}\{([^{}]*)\}", lambda m: f"{group(m[1])}/{group(m[2])}", t)
    t = re.sub(r"[{}]", "", t)
    # The spaces left inside brackets, before a sign of punctuation or a power, and after a function's name.
    t = re.sub(r"(?<=[(\[/_×]) | (?=[)\],;/×⁻⁰¹²³⁴⁵])|(?<=exp|log|sin|cos|cot|det) (?=\()", "", t)
    t = re.sub(r"\s+", " ", t).strip()
    return "…" if "\\" in t or "^" in t else t


def up(t):
    return t.translate(UP) if re.fullmatch(r"-?[0-9]+", t) else "^(" + t + ")"


def group(t):
    t = t.strip()
    return f"({t})" if re.search(r"\S [-+] \S", t) else t


def on_page_content(content, **_):
    for m in FORMULA.finditer(content):
        formulas[" ".join(m[2].split())] = html.escape(plain(m[2]), quote=False)


def on_post_page(output, page, **_):
    if not page.url.startswith("es/"):
        return None
    # The base is where the index is looked for and where its results lead: the folder of the language.
    out, n = BASE.subn(lambda m: m[1] + re.sub(r"^\.\.(/|$)", "", m[2]).rstrip("/") + m[3], output, count=1)
    out = out.replace('"base": ""', '"base": "."', 1)
    if n != 1:
        raise PluginError(f"{page.url}: its base, which the search needs, is not where it was")
    return out


def on_post_template(output, template_name, config, **_):
    if template_name != "404.html":
        return None
    root = urlsplit(config.site_url).path
    if config.theme["language"] == "en":
        there = f"location.pathname.startsWith('{root}es/')&&location.replace('{root}es/404.html')"
        return replaced(output, "<head>", f"<head><script>{there}</script>")
    page = replaced(output, "404 - Not found", "404 - Página no encontrada")
    page = replaced(page, f'"base": "{root}"', f'"base": "{root}es/"')
    folder = Path(config.site_dir) / "es"
    folder.mkdir(exist_ok=True)
    (folder / "404.html").write_text(page, encoding="utf-8")
    return ""  # not written over the one in English


def replaced(text, old, new):
    if text.count(old) != 1:
        raise PluginError(f"{old!r} is {text.count(old)} times in a page of the theme, not once")
    return text.replace(old, new)


@event_priority(-200)  # after mkdocs-static-i18n has built every language and written the index
def on_post_build(config, **_):
    if config.plugins["i18n"].building:
        return
    site = Path(config.site_dir)
    index = json.loads((site / "search/search_index.json").read_text(encoding="utf-8"))
    parts: dict[str, list] = {"en": [], "es": []}
    drawn = {re.compile(r"\s+".join(map(re.escape, tex.split()))): text for tex, text in formulas.items()}
    for doc in index["docs"]:
        if "\\(" in doc["text"] or "\\[" in doc["text"]:
            for tex, text in drawn.items():
                doc["text"] = tex.sub(lambda _, t=text: t, doc["text"])
        lang = "es" if doc["location"].startswith("es/") else "en"
        doc["location"] = doc["location"].removeprefix("es/")
        parts[lang].append(doc)
    [worker] = (site / "assets/javascripts/workers").glob("search.*.min.js")  # the theme's, copied by every build
    added = (Path(__file__).parent / "search_words.js").read_text(encoding="utf-8")
    text = worker.read_text(encoding="utf-8")
    if added not in text:
        worker.write_text(f"{text}\n{added}", encoding="utf-8")
    for lang, docs in parts.items():
        prose = {d["location"]: re.sub(r"<code>.*?</code>", "", d["text"], flags=re.DOTALL) for d in docs}
        raw = [where for where, text in prose.items() if re.search(r"\\[(\[a-zA-Z]", text)]
        if raw or not docs:
            raise PluginError(f"search index, {lang}: {len(docs)} entries, with raw formulas: {raw}")
        out = site / ("" if lang == "en" else lang) / "search"
        out.mkdir(parents=True, exist_ok=True)
        part = {"config": index["config"] | {"lang": [lang]}, "docs": docs}
        text = json.dumps(part, ensure_ascii=False, separators=(",", ":"))
        (out / "search_index.json").write_text(text, encoding="utf-8")
