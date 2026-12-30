#!/usr/bin/env node
// The texts in Spanish of the form and the 3D views (docs/javascripts/spanish.mjs): none missing among those that a map, a
// scenario, a warning or a comment of the form's profile can show, and none left of a text that no longer exists.
//
// Usage: node scripts/check_spanish.mjs
import {readFileSync, readdirSync} from "node:fs";
import {fileURLToPath} from "node:url";
import {SPANISH} from "../docs/javascripts/spanish.mjs";

const DOCS = fileURLToPath(new URL("../docs/", import.meta.url));
const read = (name) => readFileSync(DOCS + name, "utf8");
const data = (name) => { const s = read(name); return JSON.parse(s.slice(s.search(/[[{]/), s.lastIndexOf(s.includes("default [") ? "]" : "}") + 1)); };
const shown = new Set();
for (const f of readdirSync(`${DOCS}media/maps_3d`).filter((n) => n.endsWith(".js"))) {
  const m = data(`media/maps_3d/${f}`);
  for (const t of [m.title, m.pathLabel, m.linksLabel, ...m.views.flatMap((v) => [v.label, ...(v.key || []).map((k) => k[1])])]) shown.add(t);
  if (!m.views[0].show) for (const l of m.layers) shown.add(l.label);
}
for (const s of data("media/scenarios_3d/scenarios.js")) shown.add(s.title).add(s.hard);
const form = read("javascripts/profile_builder.mjs");
for (const [, t] of form.matchAll(/(?:errors(?:\.\w+|\[[^\]]+\]) = |advice\.push\()"([^"]+)"/g)) shown.add(t);
for (const [, t] of form.matchAll(/"\s*(# [^"]+)"/g)) shown.add(t);
for (const [, t] of form.matchAll(/(?:group|button)\("([^"]+)"/g)) shown.add(t);
for (const [, t] of form.matchAll(/(?:write|pick|tick)\("\w+", "([^"]+)"/g)) shown.add(t);
for (const [, t] of form.matchAll(/\["\w*", "([^"]+)"\]/g)) shown.add(t);

const SAME = /^(LiDAR|IMU|GPS|camera_info|[\d.]+ m)$/;  // written alike in both languages
const missing = [...shown].filter((t) => t && !SAME.test(t) && !Object.hasOwn(SPANISH, t));
const pages = ["building_3d", "maps_3d", "scenarios_3d"].map((d) => read(`media/${d}/index.html`)).join("\n");
const left = Object.keys(SPANISH).filter((t) => !shown.has(t) && !form.includes(t) && !pages.includes(t.trim()));
for (const t of missing) console.error(`not in Spanish: ${t}`);
for (const t of left) console.error(`no longer shown: ${t}`);
process.exit(missing.length || left.length ? 1 : 0);
