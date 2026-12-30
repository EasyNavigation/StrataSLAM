// Added by search_by_language.py to the theme's search worker. A word is found however the reader or the page writes it:
// - with or without its accents (the ñ is another letter);
// - in the singular if it is searched in the plural. The other way round the theme does it: it looks for beginnings.
(() => {
  const { lunr } = self;
  const accents = { á: "a", é: "e", í: "i", ó: "o", ú: "u", ü: "u" };
  const bare = (word) => word.replace(/[áéíóúü]/g, (c) => accents[c]); // as long as the word: the marks stay in place

  // The words that a plural may come from, in English or in Spanish. Most are no word, and find nothing.
  const singulars = (word) =>
    word.length < 4 || !word.endsWith("s")
      ? []
      : [word.slice(0, -1), word.replace(/es$/, ""), word.replace(/ces$/, "z"), word.replace(/ies$/, "y")].filter(
          (w, i, all) => w !== word && all.indexOf(w) === i,
        );

  // The words of the pages, as they are indexed. The stop words are taken out before.
  const fold = (token) => token.update(bare);
  lunr.Pipeline.registerFunction(fold, "fold");
  const { ref } = lunr.Builder.prototype; // called once, with the language set and no page added yet
  lunr.Builder.prototype.ref = function (name) {
    this.pipeline.add(fold);
    ref.call(this, name);
  };

  // The words that are searched.
  const { clause } = lunr.Query.prototype;
  lunr.Query.prototype.clause = function (c) {
    return clause.call(this, { ...c, term: bare(c.term) });
  };
  const { query } = lunr.Index.prototype;
  lunr.Index.prototype.query = function (fill) {
    return query.call(this, (q) => {
      fill.call(q, q);
      for (const c of [...q.clauses]) {
        if (c.presence !== lunr.Query.presence.OPTIONAL) continue;
        for (const term of singulars(c.term.replace(/\*$/, ""))) q.clause({ ...c, term, usePipeline: false });
      }
    });
  };

  // What was found of each search: a singular is its plural found, not a word missing from the page. The page that a
  // result opens marks the words of its address: they go there as that page writes them.
  const post = self.postMessage.bind(self);
  self.postMessage = (message) => {
    for (const { title, text, terms } of (message.data?.items ?? []).flat()) {
      const searched = Object.keys(terms);
      for (const [, word] of `${title} ${text}`.matchAll(/<mark>(.*?)<\/mark>/g)) {
        const found = word.toLowerCase();
        for (const term of searched) {
          if (singulars(term).includes(bare(found))) terms[term] = terms[found] = true;
          else if (bare(found).startsWith(term)) terms[found.slice(0, term.length)] = true;
        }
      }
    }
    post(message);
  };
})();
