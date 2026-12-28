#!/usr/bin/env node
'use strict';

const fs = require('fs');
const path = require('path');

const ROOT = path.resolve(__dirname, '..');
const CHAPTERS_DIR = path.join(ROOT, 'chapters');

const files = fs.readdirSync(CHAPTERS_DIR)
  .filter((f) => f.endsWith('.md'))
  .sort();

if (files.length === 0) {
  console.error('No chapters found in', CHAPTERS_DIR);
  process.exit(1);
}

const chapters = files.map((file, idx) => {
  const raw = fs.readFileSync(path.join(CHAPTERS_DIR, file), 'utf8').trim();
  const titleMatch = raw.match(/^#\s+(.+)$/m);
  const title = titleMatch ? titleMatch[1].trim() : file.replace(/\.md$/, '');
  const lines = raw.split(/\r?\n/).length;
  const words = raw.split(/\s+/).length;
  const codeBlocks = Math.floor((raw.match(/```/g) || []).length / 2);
  const mathBlocks = Math.floor((raw.match(/\$\$/g) || []).length / 2);
  return { idx: idx + 1, id: `ch-${String(idx + 1).padStart(2, '0')}`, file, title, raw, lines, words, codeBlocks, mathBlocks };
});

const combinedMd = [
  '# Control Engineering Handbook for Competitive Robotics',
  '',
  'WRO · FLL · VEX V5 · FTC · FRC',
  '',
  '## Оглавление',
  '',
  ...chapters.map((c) => `${c.idx}. [${c.title}](#${c.id})`),
  '',
  '---',
  '',
  ...chapters.map((c) => `<a id="${c.id}"></a>\n\n${c.raw}\n\n---`)
].join('\n') + '\n';

const outFile = path.join(ROOT, 'CONTROL_ENGINEERING_HANDBOOK.md');
fs.writeFileSync(outFile, combinedMd, 'utf8');

const totalLines = chapters.reduce((a, c) => a + c.lines, 0);
const totalWords = chapters.reduce((a, c) => a + c.words, 0);
const totalCode = chapters.reduce((a, c) => a + c.codeBlocks, 0);
const totalMath = chapters.reduce((a, c) => a + c.mathBlocks, 0);
const estPages = Math.round(totalWords / 240 + totalCode * 0.45 + totalMath * 0.15);

console.log(JSON.stringify({
  chapters: chapters.length,
  totalLines,
  totalWords,
  totalCodeBlocks: totalCode,
  totalMathBlocks: totalMath,
  estimatedPrintedPages: estPages,
  output: outFile
}, null, 2));
