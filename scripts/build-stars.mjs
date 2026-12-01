// Converts the Yale Bright Star Catalogue (5th revised edition) into the compact star file the sky
// renderer loads. Input: bsc5-short.json from https://github.com/brettonw/YaleBrightStarCatalog (MIT),
// which lists each star's right ascension, declination, visual magnitude (V) and colour temperature (K).
//
//   node scripts/build-stars.mjs path/to/bsc5-short.json public/stars.json
//
// Output: { "source": ..., "stars": [[raDeg, decDeg, vMag, kelvin], ...] } for stars brighter than 6.5,
// the naked-eye limit. Positions are J2000.

import { readFileSync, writeFileSync } from 'node:fs';

const [input, output] = process.argv.slice(2);
if (!input || !output) {
  console.error('usage: node scripts/build-stars.mjs <bsc5-short.json> <out.json>');
  process.exit(1);
}

const MAG_LIMIT = 6.5;

/** "00h 05m 09.9s" → degrees */
function parseRa(text) {
  const m = /(\d+)h\s*(\d+)m\s*([\d.]+)s/.exec(text);
  if (!m) return null;
  return (Number(m[1]) + Number(m[2]) / 60 + Number(m[3]) / 3600) * 15;
}

/** "+45° 13′ 45″" → degrees */
function parseDec(text) {
  const m = /([+-])(\d+)°\s*(\d+)′\s*([\d.]+)″/.exec(text);
  if (!m) return null;
  const v = Number(m[2]) + Number(m[3]) / 60 + Number(m[4]) / 3600;
  return m[1] === '-' ? -v : v;
}

const catalog = JSON.parse(readFileSync(input, 'utf8'));
const stars = [];
for (const s of catalog) {
  const ra = parseRa(s.RA ?? '');
  const dec = parseDec(s.Dec ?? '');
  const mag = Number(s.V);
  const kelvin = Number(s.K);
  if (ra === null || dec === null || !Number.isFinite(mag) || mag > MAG_LIMIT) continue;
  stars.push([+ra.toFixed(4), +dec.toFixed(4), +mag.toFixed(2), Number.isFinite(kelvin) ? Math.round(kelvin) : 5800]);
}
stars.sort((a, b) => a[2] - b[2]); // brightest first

writeFileSync(
  output,
  JSON.stringify({
    source: 'Yale Bright Star Catalogue, 5th revised ed. (Hoffleit & Warren 1991), via github.com/brettonw/YaleBrightStarCatalog (MIT)',
    columns: ['raDeg', 'decDeg', 'vMag', 'kelvin'],
    stars,
  }),
);
console.log(`${stars.length} stars brighter than ${MAG_LIMIT} → ${output}`);
