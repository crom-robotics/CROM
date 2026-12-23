// Copyright 2026 Intelligent Robotics Lab
// Licensed under the Apache License, Version 2.0.
// dist/THIRD_PARTY_LICENSES.txt: the licence of every package the bundle carries (the
// dependencies, never the devDependencies), each once, sorted: the same text on every build.
import { existsSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const root = new URL('..', import.meta.url).pathname;
const read = (file) => JSON.parse(readFileSync(file, 'utf8'));
const found = new Map();
const visit = (name) => {
  if (found.has(name)) return;
  const dir = join(root, 'node_modules', name);
  const pkg = read(join(dir, 'package.json'));
  const file = readdirSync(dir).find((f) => /^(licen[cs]e|copying)(\.|$)/i.test(f));
  // A package without its licence file: what its package.json declares, and where its source
  // and licence are; never a text made up. Without even a declared licence, the build stops.
  if (!file && !pkg.license) throw new Error(`${name}: no licence file and no licence declared`);
  const repo = typeof pkg.repository === 'string' ? pkg.repository : pkg.repository?.url ?? 'not given';
  const text = file
    ? readFileSync(join(dir, file), 'utf8').trim()
    : `The package carries no licence file. Its package.json declares ${pkg.license}; its source: ${repo}`;
  found.set(name, { version: pkg.version, license: pkg.license, text });
  for (const dep of Object.keys(pkg.dependencies ?? {})) visit(dep);
};
for (const name of Object.keys(read(join(root, 'package.json')).dependencies ?? {})) visit(name);
const out = ['The pages of Crom Manager carry these packages, under their own licences.\n'];
for (const [name, p] of [...found].sort(([a], [b]) => a.localeCompare(b))) {
  out.push(`${'='.repeat(78)}\n${name} ${p.version} (${p.license})\n${'='.repeat(78)}\n${p.text}\n`);
}
if (!existsSync(join(root, 'dist'))) throw new Error('dist/ is not built');
writeFileSync(join(root, 'dist', 'THIRD_PARTY_LICENSES.txt'), out.join('\n'));
console.log(`THIRD_PARTY_LICENSES.txt: ${[...found.keys()].sort().join(', ')}`);
