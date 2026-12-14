// Builds kinetic-fixture.wpilog and kinetic-fixture.import.json with Kinetic's OWN WPILOG writer and importer
// (app/src/lib/wpilog.ts and wpilogMap.ts, KINETIC-PLAN.md 22), so WpilogRoundTripTest checks Queen Bee's writer against
// the app's bytes, not against a copy of the format written by Queen Bee.
//
// Run (Node 22.18+ strips the TypeScript types), from this folder:
//   node make-kinetic-fixture.mjs <path to the Kinetic-Dashboard app folder>
// Re-run at M8 and at every Kinetic re-pin (TEST-PLAN.md 4.18); a changed output is a format change to review.
import { writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { pathToFileURL } from 'node:url';

const app = process.argv[2];
if (!app) {
  console.error('usage: node make-kinetic-fixture.mjs <Kinetic-Dashboard app folder>');
  process.exit(2);
}
const lib = (f) => pathToFileURL(join(app, 'src', 'lib', f)).href;
const { WpilogWriter, readWpilog } = await import(lib('wpilog.ts'));
const { entryName, topicMetadata, markToText, wpilogToKinetic, WPILOG_MARKS_ENTRY, WPILOG_SOURCE } =
  await import(lib('wpilogMap.ts'));

// The Queen Bee entry kinds of KINETIC-PLAN.md 22, described as Kinetic topics so topicMetadata writes the metadata.
const TOPICS = [
  { name: 'Field/Robot', type: 'double[]', kind: 'pose', meta: { frame: 'pedro', role: 'pose' } },
  { name: 'Field/Truth', type: 'double[]', kind: 'pose', meta: { frame: 'pedro' } },
  { name: 'Loop/Index', type: 'double', meta: { group: 'Loop' } },
  { name: 'Loop/DtS', type: 'double', meta: { group: 'Loop', units: 's' } },
  { name: 'Loop/LongGap', type: 'boolean', meta: { group: 'Loop' } },
  { name: 'Loop/Alerts', type: 'string[]', meta: { group: 'Loop' } },
  { name: 'Loop/Mode', type: 'string', meta: { group: 'Loop' } },
];

const extra = '{"source":"queenbee","format":1,"fixture":"kinetic-import"}';
const w = new WpilogWriter(extra);
const ids = {};
for (const t of TOPICS) {
  ids[t.name] = w.start(entryName(t.name), t.type, topicMetadata({ name: t.name, type: t.type, writable: false, kind: t.kind, meta: t.meta }, 'm'));
}
const marks = w.start(WPILOG_MARKS_ENTRY, 'string', { source: WPILOG_SOURCE, format: 'mark' });

// Two loops, 20 ms apart, then marks of the three kinds Queen Bee writes.
for (let i = 0; i < 2; i++) {
  const us = 20000 * i;
  w.append(ids['Loop/Index'], i, us);
  w.append(ids['Loop/DtS'], i === 0 ? 0 : 0.02, us);
  w.append(ids['Loop/LongGap'], false, us);
  w.append(ids['Field/Robot'], [0.5 + 0.25 * i, -1.25, 1.5707963267948966], us);
  w.append(ids['Field/Truth'], [0.5 + 0.25 * i, -1.25, 1.5], us);
}
w.append(ids['Loop/Alerts'], ['LONG_GAP', 'DRIVE_NAN'], 20000);
w.append(ids['Loop/Mode'], 'AUTO', 20000);
w.append(marks, markToText({ kind: 'robot', label: 'task: leave' }), 20000);
w.append(marks, markToText({ kind: 'shot', label: 'release', data: { n: 1 } }), 20000);
w.append(marks, markToText({ kind: 'diag', label: 'LONG_GAP' }), 20000);

const bytes = w.toBytes();
writeFileSync('kinetic-fixture.wpilog', bytes);

// What the app imports from those bytes: the topics with kind and meta, sample counts, and the marks.
const imp = wpilogToKinetic(readWpilog(bytes));
const summary = {
  extraHeader: imp.extraHeader,
  topics: imp.topics.map((t) => ({ name: t.topic.name, type: t.topic.type, kind: t.topic.kind ?? null, meta: t.topic.meta ?? null, samples: t.samples.length })),
  marks: imp.marks.map((m) => ({ kind: m.kind, label: m.label, us: m.us })),
  skipped: imp.skipped,
  skippedRecords: imp.skippedRecords,
  truncated: imp.truncated,
};
writeFileSync('kinetic-fixture.import.json', JSON.stringify(summary, null, 2) + '\n');
console.log(`wrote kinetic-fixture.wpilog (${bytes.length} bytes) and kinetic-fixture.import.json`);
