// The formulas ($...$ in a page) are drawn by KaTeX, which only a page that has some loads.
const formulas = document.querySelectorAll(".arithmatex");
if (formulas.length) {
  const katex = new URL("katex/", import.meta.url);
  document.head.append(Object.assign(document.createElement("link"), { rel: "stylesheet", href: new URL("katex.min.css", katex) }));
  const script = Object.assign(document.createElement("script"), { src: new URL("katex.min.js", katex) });
  script.onload = () => {
    for (const f of formulas) {
      const [, open, tex] = f.textContent.trim().match(/^(\\\(|\\\[)([\s\S]*)\\[)\]]$/) ?? [];
      if (tex) window.katex.render(tex, f, { displayMode: open === "\\[", throwOnError: false });
    }
  };
  document.head.append(script);
}
