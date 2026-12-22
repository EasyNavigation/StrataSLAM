"""MkDocs hook: a link from a page to a file of the repository outside docs/ (a script, a profile) points to that
file on GitHub, as it does when the page is read on GitHub."""
import posixpath
import re

REPO = "https://github.com/EasyNavigation/StrataSLAM/blob/main/"
LINK = re.compile(r"\]\(((?:\.\./)+[^)#\s]+)(#[^)\s]*)?\)")


def on_page_markdown(markdown, page, **_):
    here = posixpath.dirname("docs/" + page.file.src_uri)

    def repl(m):
        target = posixpath.normpath(posixpath.join(here, m.group(1)))
        if target.startswith("docs/"):
            return m.group(0)
        return f"]({REPO}{target}{m.group(2) or ''})"

    return LINK.sub(repl, markdown)
