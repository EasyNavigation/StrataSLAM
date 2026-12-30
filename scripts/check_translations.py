#!/usr/bin/env python3
"""The pages of the site in Spanish (docs/x.es.md) against the English ones they translate (docs/x.md).

Usage: check_translations.py [--strict]     which are missing, out of date, or do not have the same headings and code
       check_translations.py --mark <x.es.md>...   say that these are up to date with the English pages of now

Each translation says at its top the English text it was made from (`english: <digest>`). An English page can change
without its translation: the site then says so on the Spanish page, and this lists it. With --strict that is an error.
"""
import hashlib
import re
import sys
from pathlib import Path

DOCS = Path(__file__).resolve().parent.parent / "docs"
# Written by a script and translated as the site is built (site_hooks/generated_es.py), kept in English, or not a page.
NOT_TRANSLATED = {"results.md", "scenarios.md", "decisions.md", "release_checklist.md"}


def english(name: str) -> str:
    return re.sub(r"\.es\.md$", ".md", name)


def digest(text: str) -> str:
    return hashlib.sha256(text.encode()).hexdigest()[:12]


def lines(text: str):
    """Each line and whether it is a heading (not a comment inside a block of code)."""
    fence = None
    for line in text.split("\n"):
        mark = re.match(r"\s*(```+|~~~+)", line)
        if mark and (fence is None or line.strip().startswith(fence)):
            fence = mark.group(1) if fence is None else None
        yield line, fence is None and not mark and bool(re.match(r"#{1,6} ", line))


def anchors(text: str) -> list[str]:
    """The anchors that the site gives to the headings of a page, in their order."""
    from markdown.extensions.toc import slugify, unique

    used: set[str] = set()
    ids = []
    for line, heading in lines(text):
        if heading:
            title = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", line.lstrip("#").strip())
            # Its tags out, but not what is written like one inside a code span: `floor_<k>`.
            title = "".join(t if i % 2 else re.sub(r"<[^>]*>|\*", "", t) for i, t in enumerate(title.split("`")))
            ids.append(unique(slugify(title, "-"), used))
    return ids


def code(text: str) -> list[str]:
    """The commands and profiles of a page: blocks of code, without their comments, which are translated."""
    blocks = re.findall(r"^[ ]*```(?:bash|yaml|python|cpp|xml|cmake)\n(.*?)^[ ]*```", text, re.MULTILINE | re.DOTALL)
    return [re.sub(r"[ \t]*(#(?!include)|// ).*", "", b).strip() for b in blocks]


def formulas(text: str) -> list[str]:
    """What a page writes between $ or $$, outside its code."""
    text = re.sub(r"^[ ]*```.*?^[ ]*```|`[^`\n]*`", "", text, flags=re.MULTILINE | re.DOTALL)
    return [a or b for a, b in re.findall(r"\$\$(.+?)\$\$|\$([^$\n]+)\$", text, re.DOTALL)]


def check(page: Path) -> list[str]:
    path = page.with_name(page.name[: -len(".md")] + ".es.md")
    if not path.exists():
        return ["not translated"]
    en, es = page.read_text(encoding="utf-8"), path.read_text(encoding="utf-8")
    found = []
    mark = re.search(r"^english: (\w+)$", es, re.MULTILINE)
    if not mark or mark.group(1) != digest(en):
        found.append("the English page has changed since")
    level = [[re.match("#+", line).group() for line, h in lines(t) if h] for t in (en, es)]
    if level[0] != level[1]:
        found.append(f"{len(level[1])} headings, {len(level[0])} in English, or of other levels")
    if code(en) != code(es):
        found.append("a command or a profile is not the one in English")
    if formulas(en) != formulas(es):
        found.append("a formula is not the one in English")
    for what, pattern in (("table rows", r"^\s*\|"), ("links", r"\]\("), ("pictures", r"!\[")):
        n = [len(re.findall(pattern, t, re.MULTILINE)) for t in (en, es)]
        if n[0] != n[1]:
            found.append(f"{n[1]} {what}, {n[0]} in English")
    return found


def mark(path: Path) -> None:
    text, value = path.read_text(encoding="utf-8"), f"english: {digest((path.parent / english(path.name)).read_text(encoding='utf-8'))}"
    if re.search(r"^english: \w+$", text, re.MULTILINE):
        text = re.sub(r"^english: \w+$", value, text, count=1, flags=re.MULTILINE)
    elif text.startswith("---\n"):
        text = f"---\n{value}\n{text[4:]}"
    else:
        text = f"---\n{value}\n---\n\n{text}"
    path.write_text(text, encoding="utf-8")


def main(args: list[str]) -> int:
    if args[:1] == ["--mark"]:
        for a in args[1:]:
            mark(Path(a))
        return 0
    bad = 0
    for page in sorted(DOCS.rglob("*.md")):
        name = page.relative_to(DOCS).as_posix()
        if name in NOT_TRANSLATED or name.endswith(".es.md"):
            continue
        for problem in check(page):
            print(f"docs/{name}: {problem}")
            bad += 1
    return 1 if bad and "--strict" in args else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
