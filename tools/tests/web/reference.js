'use strict';
// A second opinion. The tests do not ask the page whether the page is right: this file works out, from the bytes
// the gauge really sent, what the page ought to have saved and shown - written separately from the page's own
// parser and kept as plain as possible (whole lines, exact matches, zlib's CRC-32).

const zlib = require('zlib');

const crc32 = (buf) => zlib.crc32(buf) >>> 0;

function crc16(buf) {                 // CRC-16/CCITT-FALSE
  let c = 0xFFFF;
  for (const b of buf) {
    c ^= b << 8;
    for (let k = 0; k < 8; k++) c = (c & 0x8000) ? ((c << 1) ^ 0x1021) & 0xFFFF : (c << 1) & 0xFFFF;
  }
  return c;
}

function linesOf(buf) {               // each line WITH its LF (the last one may lack it)
  const out = [];
  for (let at = 0; at < buf.length;) {
    const nl = buf.indexOf(10, at);
    const end = nl < 0 ? buf.length : nl + 1;
    out.push(buf.subarray(at, end));
    at = end;
  }
  return out;
}

const fields = (text) => Object.fromEntries(text.trim().split(/\s+/).filter((t) => t.includes('=')).map((t) => [t.slice(0, t.indexOf('=')), t.slice(t.indexOf('=') + 1)]));

// Every dump in a stream of gauge output, judged the way docs/FRAM_BLACKBOX.md says to.
function dumps(stream) {
  const csv = [], raw = [], infos = [];
  let cur = null;
  for (const line of linesOf(stream)) {
    const text = line.toString('latin1');
    const at = text.indexOf('#BBX ');
    if (at >= 0) {
      const m = text.slice(at);
      if (m.startsWith('#BBX INFO ')) infos.push(fields(m));
      else if (m.startsWith('#BBX CSV BEGIN ')) { cur = { kind: 'csv', begin: fields(m), payload: [], end: null }; csv.push(cur); }
      else if (m.startsWith('#BBX RAW BEGIN ')) { cur = { kind: 'raw', begin: fields(m), lines: new Map(), end: null }; raw.push(cur); }
      else if (m.startsWith('#BBX CSV END ') && cur && cur.kind === 'csv') { cur.end = fields(m); cur = null; }
      else if (m.startsWith('#BBX RAW END ') && cur && cur.kind === 'raw') { cur.end = fields(m); cur = null; }
      continue;
    }
    if (!cur) continue;
    if (cur.kind === 'csv') { cur.payload.push(line); continue; }
    const m = /^([0-9A-F]{5}):([0-9A-F]{64}):([0-9A-F]{4})\n$/.exec(text);
    if (!m) continue;
    const addr = parseInt(m[1], 16), bytes = Buffer.from(m[2], 'hex');
    const head = Buffer.from([(addr >> 16) & 255, (addr >> 8) & 255, addr & 255]);
    if (crc16(Buffer.concat([head, bytes])) === parseInt(m[3], 16)) cur.lines.set(addr, bytes);
  }
  for (const c of csv) {
    c.bytes = Buffer.concat(c.payload);
    c.rows = Math.max(0, c.payload.length - 1);
    c.good = !!c.end && c.end.status === 'ok' && +c.end.rows === +c.begin.rows && c.rows === +c.begin.rows
      && crc32(c.bytes) === parseInt(c.end.crc32, 16);
  }
  for (const r of raw) {
    const size = +r.begin.size, step = +r.begin.line;
    r.complete = r.lines.size === size / step;
    r.image = r.complete ? Buffer.concat(Array.from({ length: size / step }, (_, i) => r.lines.get(i * step))) : null;
    r.good = !!r.end && r.end.status === 'ok' && +r.end.lines === size / step && r.complete && crc32(r.image) === parseInt(r.end.crc32, 16);
  }
  return { csv, raw, infos };
}

// The CSV as a table of strings, and the figures the page shows for each session, worked out the slow obvious way.
function analyse(csvBytes) {
  const lines = csvBytes.toString('latin1').split('\n').filter((l) => l !== '');
  const header = lines[0].split(',');
  const col = (name) => header.indexOf(name);
  const rows = lines.slice(1).map((l) => l.split(','));
  const num = (row, name) => { const s = row[col(name)]; return s === '' || s === undefined ? NaN : Number(s); };
  const sessions = [];
  for (const row of rows) {
    const id = row[col('session')];
    let s = sessions[sessions.length - 1];
    if (!s || s.id !== id) { s = { id, rows: [] }; sessions.push(s); }
    s.rows.push(row);
  }
  for (const s of sessions) {
    const pick = (name, lowest, only) => {
      let best = NaN;
      for (const row of s.rows) {
        const v = num(row, name);
        if (isNaN(v) || (only && !only(row))) continue;
        if (isNaN(best) || (lowest ? v < best : v > best)) best = v;
      }
      return best;
    };
    s.n = s.rows.length;
    s.first = s.rows[0][col('time')];
    s.last = s.rows[s.n - 1][col('time')];
    s.maxRpm = pick('rpm', false);
    s.minOilRunning = pick('oil_psi', true, (row) => num(row, 'rpm') > 400);
    s.maxClt = pick('clt_C', false);
    s.maxOilT = pick('oil_C', false);
    s.minBatt = pick('batt_V', true);
    s.alarms = new Set();
    s.events = [];
    for (const row of s.rows) {
      for (const name of row[col('alarms')].split('+')) if (name) s.alarms.add(name);
      if (row[col('pdm_event')]) s.events.push(row[col('pdm_event')] + ',' + row[col('event_A')]);
    }
  }
  return { header, rows, sessions, col, num };
}

module.exports = { crc32, crc16, linesOf, dumps, analyse, fields };
