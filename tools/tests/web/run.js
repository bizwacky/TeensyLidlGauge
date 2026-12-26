#!/usr/bin/env node
'use strict';
// The web page's test suite:   node tools/tests/web/run.js   (from the repository root)
//
// Every test drives the real page (docs/blackbox/index.html, opened from disk in headless Chromium) against a
// real gauge console: the virtual gauge (tools/sim - this firmware's own logger and console) runs in "serve" mode
// as a child process, and the page's navigator.serial / navigator.usb are stand-ins whose bytes go to that
// process. Nothing is mocked above the cable.
//
//   fakes.js      the stand-in browser APIs (run inside the page)
//   bridge.js     the cable between the page and a gauge, and the record of everything that crossed it
//   gauge.js      the gauges: the virtual gauge, a gauge on the previous firmware, a scripted one
//   reference.js  an independent reading of the gauge's bytes, to check the page against
//
// Options:  --only TEXT   run only the tests whose name contains TEXT
//           --part K/N    run only every Nth test, beginning with the Kth: N runs with K = 1..N at the same time
//                         are the whole suite (build the virtual gauge first: sh tools/sim/build.sh)
//           --shots DIR   where the screenshots go (default: a folder in the system's temp directory)
//           --list        list the tests and stop
//
// Exit code 0 when every test passes. Without Playwright it prints one "SKIP:" line and exits 0.

const fs = require('fs');
const os = require('os');
const path = require('path');
const http = require('http');

let chromium;
try {
  ({ chromium } = require('playwright'));
} catch (e) {
  console.log('SKIP: Playwright is not installed, so the web page tests were not run (npm i -D playwright && npx playwright install chromium).');
  process.exit(0);
}

const { REPO, FIXTURES, ensureSim, simRun, makeImage, SimGauge, LegacyGauge, ScriptedGauge } = require('./gauge.js');
const { Bridge } = require('./bridge.js');
const ref = require('./reference.js');

const PAGE_DIR = path.join(REPO, 'docs', 'blackbox');
const PAGE_URL = 'file://' + path.join(PAGE_DIR, 'index.html');
const ARGS = process.argv.slice(2);
const argOf = (name) => { const i = ARGS.indexOf(name); return i >= 0 ? ARGS[i + 1] : null; };
const ONLY = argOf('--only');
const PART = /^([1-9]\d*)\/([1-9]\d*)$/.exec(argOf('--part') || '1/1');
if (!PART || +PART[1] > +PART[2]) { console.log('FAIL: --part wants K/N, for example 2/4'); process.exit(1); }
const TMP = fs.mkdtempSync(path.join(os.tmpdir(), 'bbx-web-'));
const SHOTS = argOf('--shots') || path.join(os.tmpdir(), 'bbx-web-shots');
const ANDROID_UA = 'Mozilla/5.0 (Linux; Android 14; Pixel 8) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/140.0.0.0 Mobile Safari/537.36';

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

// ---- a very small test runner ---------------------------------------------------------------------------
const tests = [];
const test = (name, fn) => tests.push({ name, fn });

class Failure extends Error {}
const ok = (cond, what) => { if (!cond) throw new Failure(what); };
const eq = (got, want, what) => {
  const a = JSON.stringify(got), b = JSON.stringify(want);
  if (a !== b) throw new Failure(what + ': got ' + (a && a.length > 300 ? a.slice(0, 300) + '…' : a) + ', expected ' + (b && b.length > 300 ? b.slice(0, 300) + '…' : b));
};
const sameBytes = (got, want, what) => {
  if (Buffer.compare(Buffer.from(got), Buffer.from(want)) === 0) return;
  let i = 0;
  while (i < got.length && i < want.length && got[i] === want[i]) i++;
  throw new Failure(what + ': ' + got.length + ' bytes against ' + want.length + ' expected, first difference at byte ' + i);
};
const has = (text, part, what) => { if (!String(text).includes(part)) throw new Failure(what + ': ' + JSON.stringify(part) + ' not found in ' + JSON.stringify(String(text).slice(0, 400))); };
const lacks = (text, part, what) => { if (String(text).includes(part)) throw new Failure(what + ': ' + JSON.stringify(part) + ' should not be in ' + JSON.stringify(String(text).slice(0, 400))); };

// ---- chip images, made by the virtual gauge on first use ---------------------------------------------------
const FORMAT = ['key:X', 'pump:300', 'key:Y', 'pump:500'];
const RECIPES = {
  // three outings: a clean one, one with a spell of low oil pressure, one that ends with a pump trip and the oil light on
  multi: [
    ['clock:08:12:00', 'drive:420'],
    ['clock:09:40:10', 'drive:300', 'alarm:25', 'drive:120'],
    ['clock:11:05:30', 'drive:500', 'event:0:4:1:38', 'drive:20', 'alarm:40']
  ],
  unset: [['clock:unset', 'drive:60', 'alarm:10']],
  wrapped: [['clock:10:00:00', 'alarm:3400']],      // more records than the ring holds: 2210 stay
  blank: [[]],                                      // one boot on an erased chip: formatted, nothing logged
  // a drive that ends with the oil light on; the engine stops with the key still on (the gauge records for its
  // 30 s of grace); later the gauge is powered on a bench to take the dump
  stopped: [['clock:13:00:00', 'drive:90', 'alarm:12', 'idle:60'], ['clock:16:45:00', 'bench:14']],
  // the engine computer drops off the bus in mid-drive (a cut harness): the gauge logs on with its last readings
  lost: [['clock:14:00:00', 'drive:20', 'lost:60']],
  // ... and is back ten seconds later, with the engine stopped
  back: [['clock:14:00:00', 'drive:20', 'lost:10', 'idle:40']],
  // ... or goes quiet 2 s before the power goes: NO CAN never comes up, the last records repeat one another
  endRepeats: [['clock:14:00:00', 'drive:60', 'lost:2']],
  endRepeatsThenDump: [['clock:14:00:00', 'drive:60', 'lost:2'], ['clock:16:00:00', 'bench:8']],
  // only ONE of the engine computer's messages is missing (the target-AFR broadcast): NO CAN is up, the rpm is live
  noDash: [['clock:14:00:00', 'drive:20', 'nodash:300']],
  noDashThenLost: [['clock:14:00:00', 'nodash:60', 'lost:20']],
  // a full ring, and the power goes as the next record is written: it lies in the slot of the oldest one
  fullTail: [['clock:10:00:00', 'alarm:3400', 'tear:44', 'alarm:3']],
  // after a format the writes of #2 and #3 fail: an old #2 stays in its slot, with a later time than the new #4
  holeAfterFormat: [['clock:15:55:29', 'alarm:2'], ['clock:15:55:22'].concat(FORMAT, ['alarm:1', 'fail:5', 'alarm:3'])],
  // Monday on the bench; and the same chip after Saturday's drive, which ends in a power cut as a record is written
  monday: [['clock:12:00:00', 'alarm:22']],
  saturday: [['clock:12:00:00', 'alarm:22'], ['clock:15:00:00', 'drive:60', 'alarm:10', 'tear:44', 'alarm:3']],
  // the same two outings, switched off normally (a record of the second gets damaged on the chip by the test)
  twoDrives: [['clock:12:00:00', 'alarm:22'], ['clock:15:00:00', 'drive:60', 'alarm:10']],
  other: [['clock:09:00:00', 'alarm:40']],            // another gauge altogether
  // one power-up that runs through the night: six records, thirteen hours of nothing, six more
  night: [['clock:23:00:00', 'alarm:6', 'idle:46800', 'alarm:6']],
  // every output of both power boxes reports an event, with each of the three verdicts in turn
  events: [['clock:09:00:00'].concat(...[0, 1].map((box) => Array.from({ length: 14 }, (_, out) => ['event:' + box + ':' + out + ':' + (1 + (out + box) % 3) + ':' + (out + 3), 'alarm:2'])).flat())],
  // after a format, the slot the next record goes to still holds the old log's record of that number - and here
  // nothing on the chip says which of the two it is (no clock on the old one; or no other old record around)
  doubt: [['clock:unset', 'alarm:30'], FORMAT.concat(['clock:11:00:00', 'alarm:8'])],
  doubtAlone: [['clock:13:00:00', 'alarm:9'], FORMAT.concat(['clock:11:00:00', 'alarm:8'])],
  // after a format, the write of record #6 fails on the bus: its slot keeps the old log's #6
  stray: [['clock:10:00:00', 'alarm:30'], FORMAT.concat(['clock:16:00:00', 'alarm:5', 'fail:2', 'alarm:5'])],
  // ... two writes fail in a row (#13, #14)
  strayTwo: [['clock:10:00:00', 'alarm:30'], FORMAT.concat(['clock:16:00:00', 'drive:24', 'fail:5', 'alarm:5'])],
  // ... and the old records left there carry times right beside the new ones: the two logs' clocks agree to the second
  strayPair: [['clock:10:00:08', 'alarm:30'], FORMAT.concat(['clock:10:00:00', 'drive:24', 'fail:5', 'alarm:5'])],
  // ... the write of the second record of a power-up fails (#10): the old record left there carries the session
  // number of the power-up before, and with that power-up's last record it points at the good first record, #9
  strayEdge: [['clock:14:00:00', 'alarm:60'], FORMAT.concat(['clock:13:00:00', 'alarm:8']), ['clock:13:30:00', 'alarm:2', 'fail:2', 'alarm:6']],
  // the write of a record fails as the engine computer drops off the bus: the first record under NO CAN stands
  // after a hole in the numbering, with nothing straight before it to be held against
  holeLost: [['clock:09:00:00', 'alarm:30'], FORMAT.concat(['clock:13:00:00', 'drive:10', 'fail:1', 'lost:8'])],
  // two formats: what the newest log has not overwritten is left over from two older ones
  twoFormats: [['clock:10:00:00', 'alarm:30'], FORMAT.concat(['clock:11:00:00', 'alarm:20']), FORMAT.concat(['clock:12:00:00', 'alarm:8'])],
  // the power goes as a record is written: the record is on the chip, the pointer that counts it is not
  torn: [['clock:12:00:00', 'drive:30', 'alarm:6', 'tear:44', 'alarm:3']],
  // the IMU alive for part of it, a hit hard enough for an impact capture, and the IMU gone quiet again
  imu: [['clock:10:00:00', 'drive:4', 'imu:0.5,-0.25', 'drive:8', 'hit:12.3', 'drive:8', 'imu:-1.4,2.2,0.3', 'alarm:6', 'imu:off', 'drive:6']],
  // three impact captures: a hit from below, one from above while braking and turning, and one the power cut short
  hits: [['clock:10:00:00', 'imu:0.3,-0.1', 'drive:4', 'hit:12.3', 'drive:8', 'imu:-0.6,0.9', 'hit:-30:4', 'alarm:8', 'hit:55:20', 'drive:2']],
  // the same after a format, on a chip that still holds a longer, older log behind the new one
  tornFormatted: [['clock:10:00:00', 'alarm:30'], FORMAT.concat(['clock:12:00:00', 'alarm:6', 'tear:44', 'alarm:3'])],
  // a format and a new log, switched off normally: the next slot holds the OLD log's record of that number
  formatted: [['clock:10:00:00', 'alarm:30'], FORMAT.concat(['clock:12:00:00', 'alarm:6'])],
  // one record, a format, nothing since: is it the last one written or a leftover? The chip cannot say.
  oneThenFormat: [['clock:10:00:00', 'alarm:1'], FORMAT]
};
const images = {};
function image(name) {
  if (!images[name]) images[name] = makeImage(path.join(TMP, name + '.bin'), RECIPES[name]);
  return images[name];
}

// ---- one page, one gauge, one cable ------------------------------------------------------------------------
let browser;
const open = [];        // sessions to tear down after the test

async function session(gauge, opt) {
  opt = opt || {};
  const context = await browser.newContext(Object.assign({ viewport: { width: 1100, height: 900 }, acceptDownloads: true }, opt.context));
  const page = await context.newPage();
  const s = { context, page, gauge, requests: [], outside: [], errors: [], console: [] };
  open.push(s);
  const local = opt.allowOrigin || null;
  await context.route((url) => /^(https?|wss?):$/.test(url.protocol) && url.origin !== local, (route) => { s.outside.push(route.request().url()); route.abort(); });
  page.on('request', (r) => { s.requests.push(r.url()); });
  page.on('pageerror', (e) => { s.errors.push(String(e && e.stack || e)); });
  page.on('console', (m) => { if (m.type() === 'error') s.console.push(m.text()); });
  if (gauge) {
    s.bridge = await new Bridge(page, gauge, { fake: opt.fake, tamper: opt.tamper, dropKey: opt.dropKey, failKey: opt.failKey }).attach();
    if (gauge.start && !gauge.started) { gauge.start(); gauge.started = true; }
  } else if (opt.fake) {
    await page.exposeFunction('__bbxHost', () => null);
    await page.addInitScript(require('./fakes.js'), opt.fake);
  }
  await page.goto(opt.url || PAGE_URL);
  await page.waitForFunction(() => !!window.blackbox);
  return s;
}

async function teardown() {
  for (const s of open.splice(0)) {
    try { if (s.gauge) s.gauge.kill(); } catch (e) { /* already gone */ }
    try { await s.context.close(); } catch (e) { /* already closed */ }
  }
}

const state = (page) => page.evaluate(() => ({
  state: document.getElementById('gaugeCard').dataset.state,
  proto: document.getElementById('gaugeCard').dataset.proto,
  status: document.getElementById('status').textContent,
  advice: document.getElementById('advice').hidden ? '' : document.getElementById('advice').innerText,
  facts: document.getElementById('gaugeFacts').hidden ? '' : document.getElementById('gaugeFacts').innerText
}));

async function waitState(page, want, timeout) {
  try {
    await page.waitForFunction((w) => document.getElementById('gaugeCard').dataset.state === w, want, { timeout: timeout || 20000 });
  } catch (e) {
    throw new Failure('the page never reached "' + want + '": ' + JSON.stringify(await state(page)));
  }
}

async function connect(s) {
  await s.page.click('#btnConnect');
  await waitState(s.page, 'connected');
}

// Press Grab and wait for the page to finish (verdict on screen, no longer grabbing). Returns how long it took.
async function grab(s, timeout) {
  const t0 = Date.now();
  await s.page.click('#btnGrab');
  try {
    await s.page.waitForFunction(() => document.getElementById('gaugeCard').dataset.state !== 'grabbing', null, { timeout: timeout || 60000 });
  } catch (e) {
    throw new Failure('the grab did not finish: ' + JSON.stringify(await state(s.page)) + ' progress: ' + await s.page.evaluate(() => document.getElementById('progText').textContent));
  }
  return Date.now() - t0;
}

const result = (page) => page.evaluate(() => {
  const r = document.getElementById('result');
  if (r.hidden) return { hidden: true };
  return Object.assign({}, r.dataset, {
    label: (document.getElementById('verdictLabel') || {}).textContent || '',
    verdict: document.getElementById('verdict').innerText,
    heading: document.getElementById('resultH').textContent,
    tiles: document.getElementById('tiles').hidden ? '' : document.getElementById('tiles').innerText,
    saves: Array.from(document.querySelectorAll('#saveRow [data-save]')).map((b) => b.dataset.save),
    saveText: document.getElementById('saveRow').innerText
  });
});

async function saved(s, suffix) {
  const [download] = await Promise.all([
    s.page.waitForEvent('download', { timeout: 15000 }),
    s.page.click('#saveRow [data-save="' + suffix + '"]')
  ]);
  return { name: download.suggestedFilename(), bytes: fs.readFileSync(await download.path()) };
}

async function openFile(s, name, bytes) {
  await s.page.setInputFiles('#fileInput', { name, mimeType: name.endsWith('.csv') ? 'text/csv' : 'text/plain', buffer: Buffer.from(bytes) });
  await s.page.waitForFunction((n) => {
    const note = document.getElementById('fileNote'), r = document.getElementById('result');
    return !note.hidden || (!r.hidden && document.getElementById('resultH').textContent.includes(n));
  }, name, { timeout: 15000 });
  return result(s.page);
}

// The "#HOST" lines the page put on top of a capture, and the gauge's bytes underneath.
function splitCapture(bytes) {
  const host = {};
  let at = 0;
  while (bytes.subarray(at, at + 6).toString('latin1') === '#HOST ') {
    const nl = bytes.indexOf(10, at);
    Object.assign(host, ref.fields(bytes.subarray(at + 6, nl).toString('latin1')));
    at = nl + 1;
  }
  return { host, transcript: bytes.subarray(at) };
}

// The rules that hold for every test with a gauge on the line.
async function rules(s, opt) {
  opt = opt || {};
  const b = s.bridge;
  eq(b.faults, [], 'rules of the wire broken');
  ok(/^[ilrq]*$/.test(b.keyString()), 'the page sent something other than i, l, r, q: ' + JSON.stringify(b.keyString()));
  lacks(b.keyString(), 'X', 'keys sent');
  lacks(b.keyString(), 'Y', 'keys sent');
  eq(s.outside, [], 'requests that tried to leave the device');
  const foreign = s.requests.filter((u) => !/^(file|blob|data|about):/.test(u));
  eq(foreign, [], 'requests to anywhere but the page\'s own files');
  const elsewhere = s.requests.filter((u) => u.startsWith('file:') && !u.startsWith('file://' + PAGE_DIR + '/'));
  eq(elsewhere, [], 'files read from outside docs/blackbox');
  eq(s.errors, [], 'script errors in the page');
  if (!opt.consoleErrorsExpected) eq(s.console, [], 'errors on the page\'s console');
  const rig = (await b.log()).filter((e) => e.api === 'rig');
  eq(rig, [], 'things a real browser would have refused');
}

// A full, clean grab and everything that must be true of it. Used for both transports.
async function fullGrab(kind, imageName, extra) {
  const img = image(imageName), savedTo = path.join(TMP, kind + '-' + imageName + '-after.bin');
  const gauge = new SimGauge({ image: img, save: savedTo, steps: ['clock:14:20:00'] });
  const s = await session(gauge, Object.assign({ fake: {} }, extra));
  if (kind === 'usb') { await s.page.click('#connOptions > summary'); await s.page.check('#optUsb'); }
  await connect(s);
  const st = await state(s.page);
  eq(st.proto, 'bbx', 'firmware dialect');
  has(st.facts, 'Gauge found', 'what the page says about the gauge');
  has(st.facts, '14:20:', 'gauge clock shown after connecting');
  await grab(s);
  const r = await result(s.page);
  eq([r.level, r.csv, r.image, r.label], ['good', 'verified', 'verified', 'VERIFIED'], 'verdict');
  eq([r.logTries, r.imageTries, r.result], ['1', '1', 'ok'], 'tries');
  eq(r.saves, ['all', '.txt', '.csv', '.bin'], 'save buttons');
  eq(s.bridge.keyString().replace(/^i+/, 'i'), 'ilr', 'keys sent (after the hello)');
  eq(s.bridge.opens, [kind], 'transport used');

  // what the gauge really sent, read independently
  const truth = ref.dumps(s.bridge.pageBytes());
  const csv = truth.csv[truth.csv.length - 1], raw = truth.raw[truth.raw.length - 1];
  ok(csv && csv.good && raw && raw.good, 'the reference reading of the gauge\'s output is not clean');
  eq(+r.rows, csv.rows, 'records shown');

  const txt = await saved(s, '.txt'), csvFile = await saved(s, '.csv'), bin = await saved(s, '.bin');
  ok(/^blackbox-\d{8}-\d{6}\.txt$/.test(txt.name), 'capture file name: ' + txt.name);
  eq([csvFile.name, bin.name], [txt.name.replace('.txt', '.csv'), txt.name.replace('.txt', '.bin')], 'the three files share one name');
  sameBytes(csvFile.bytes, csv.bytes, 'saved .csv against the gauge\'s CSV payload');
  eq(ref.crc32(csvFile.bytes), parseInt(csv.end.crc32, 16), 'CRC-32 of the saved .csv against the END line');
  eq(bin.bytes.length, 131072, 'chip image size');
  eq(ref.crc32(bin.bytes), parseInt(raw.end.crc32, 16), 'CRC-32 of the saved .bin against the END line');

  // the capture: #HOST lines, then the gauge's bytes exactly as they came
  const cap = splitCapture(txt.bytes);
  eq([cap.host.tool, cap.host.transport, cap.host.result], ['blackbox-web', kind === 'usb' ? 'webusb' : 'webserial', 'ok'], '#HOST lines');
  ok(/^\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d[+-]\d\d:\d\d$/.test(cap.host.grabbed), '#HOST grabbed= is not a date-time with its UTC offset: ' + cap.host.grabbed);
  ok(/^14:2\d:\d\d$/.test(cap.host.gauge_clock) && /^\d\d:\d\d:\d\d$/.test(cap.host.host_clock) && /^[+-]\d+$/.test(cap.host.gauge_minus_host_s), '#HOST clock line: ' + JSON.stringify(cap.host));
  const hostSecs = cap.host.host_clock.split(':').reduce((a, x) => a * 60 + +x, 0), gaugeSecs = cap.host.gauge_clock.split(':').reduce((a, x) => a * 60 + +x, 0);
  let gap = gaugeSecs - hostSecs;
  if (gap > 43200) gap -= 86400;
  if (gap <= -43200) gap += 86400;
  eq(+cap.host.gauge_minus_host_s, gap, 'clock offset in the capture');
  ok(s.bridge.pageBytes().indexOf(cap.transcript) >= 0, 'the capture is not the gauge\'s bytes verbatim');
  const again = ref.dumps(cap.transcript);
  eq([again.infos.length, again.csv.length, again.raw.length], [1, 1, 1], 'INFO, CSV and RAW blocks in the capture');
  ok(again.csv[0].good && again.raw[0].good, 'the capture does not verify when read back independently');

  // the cable was awkward, and the page did not notice
  const rig = await s.bridge.rig();
  ok(rig.sizes[1] > 20 && Object.keys(rig.sizes).length >= 10 && rig.splitCrlf >= 1, 'the rig did not deliver awkward chunks: ' + JSON.stringify(rig));

  // the chip image is the chip
  await s.page.click('#btnDisconnect');
  await waitState(s.page, 'idle');
  await gauge.close();
  sameBytes(bin.bytes, fs.readFileSync(savedTo), 'saved .bin against the chip image the virtual gauge saved');
  sameBytes(bin.bytes, fs.readFileSync(img), 'saved .bin against the chip image the virtual gauge started from');
  await rules(s);
  return { s, r, txt, csv: csvFile, bin, truth, cap };
}

let stock = null;       // the files of one clean grab, for the tests that open saved files
async function stockGrab() {
  if (!stock) {
    const g = await fullGrab('serial', 'multi');
    stock = { txt: g.txt, csv: g.csv, bin: g.bin };
  }
  return stock;
}

// ================================================ the tests ================================================

test('serial: full grab, verified, three files that match the gauge byte for byte', async () => {
  const g = await fullGrab('serial', 'multi');
  stock = { txt: g.txt, csv: g.csv, bin: g.bin };
  const log = await g.s.bridge.log();
  const asked = log.filter((e) => e.op === 'requestPort');
  eq(asked.map((e) => e.options), [{ filters: [{ usbVendorId: 0x16C0 }] }], 'device chooser filter');
  const opened = log.filter((e) => e.api === 'serial' && e.op === 'open');
  eq(opened.length, 1, 'port opened once');
  eq(opened[0].options.baudRate, 115200, 'baud rate');
  ok(log.every((e) => !(e.options && e.options.baudRate === 134)), '134 baud was used');
  const closed = log.filter((e) => e.api === 'serial' && e.op === 'close');
  eq(closed.map((e) => [e.readableLocked, e.writableLocked]), [[false, false]], 'port closed cleanly');
});

test('usb: full grab; control interface claimed first; line coding 115200, never 134', async () => {
  const g = await fullGrab('usb', 'multi');
  const log = (await g.s.bridge.log()).filter((e) => e.api === 'usb');
  eq(log.filter((e) => e.op === 'requestDevice').map((e) => e.options), [{ filters: [{ vendorId: 0x16C0 }] }], 'device chooser filter');
  const order = log.map((e) => e.op + (e.number !== undefined ? ':' + e.number : ''));
  const at = (op) => order.indexOf(op);
  ok(at('open') >= 0 && at('open') < at('claimInterface:0') && at('claimInterface:0') < at('claimInterface:1'), 'claim order was ' + order.filter((o) => /open|claim/.test(o)).join(' '));
  ok(at('claimInterface:1') < at('controlTransferOut') && at('controlTransferOut') < at('transferIn'), 'line settings must come after claiming and before reading: ' + order.slice(0, 12).join(' '));
  const ctl = log.filter((e) => e.op === 'controlTransferOut');
  const coding = ctl.filter((e) => e.setup.request === 0x20);
  eq(coding.length, 1, 'SET_LINE_CODING sent once');
  eq(coding[0].setup, { requestType: 'class', recipient: 'interface', request: 0x20, value: 0, index: 0 }, 'SET_LINE_CODING setup');
  eq(coding[0].bytes, [0x00, 0xC2, 0x01, 0x00, 0, 0, 8], 'SET_LINE_CODING payload (115200 8N1)');
  for (const e of coding) ok(Buffer.from(e.bytes).readUInt32LE(0) !== 134, '134 baud was sent');
  const lines = ctl.filter((e) => e.setup.request === 0x22);
  eq(lines.map((e) => [e.setup.value, e.setup.index, e.setup.recipient]), [[3, 0, 'interface'], [0, 0, 'interface']], 'SET_CONTROL_LINE_STATE: DTR+RTS up on connect, down on disconnect');
  const first = log.find((e) => e.op === 'transferIn');
  eq([first.endpointNumber, first.length % 512], [4, 0], 'reads come from the bulk IN endpoint in whole packets');
  ok(log.filter((e) => e.op === 'transferOut').every((e) => e.endpointNumber === 3 && e.bytes.length === 1), 'writes go to the bulk OUT endpoint one key at a time');
  eq(order.filter((o) => o.startsWith('releaseInterface')), ['releaseInterface:1', 'releaseInterface:0'], 'interfaces released on disconnect');
});

test('what the page shows agrees with the log: sessions, extremes, alarms, PDM event, last moments', async () => {
  const st = await stockGrab();
  const s = await session(null, {});
  const r = await openFile(s, st.txt.name, st.txt.bytes);
  eq([r.level, r.csv, r.image], ['good', 'verified', 'verified'], 'verdict of the reopened capture');
  const a = ref.analyse(st.csv.bytes);
  eq(+r.sessions, a.sessions.length, 'session count');
  eq(a.sessions.length, 3, 'the test log has three sessions');
  has(r.tiles, String(a.rows.length), 'record count tile');
  has(r.tiles, a.rows[0][2] + ' to ' + a.rows[a.rows.length - 1][2], 'clock span tile');
  ok(/behind|ahead|the same/.test(r.tiles), 'gauge-against-phone clock tile: ' + r.tiles);

  const cards = await s.page.evaluate(() => Array.from(document.querySelectorAll('#sessions article.session')).map((el) => ({
    k: +el.dataset.session, n: +el.dataset.records, first: el.dataset.first, last: el.dataset.last,
    stats: Object.fromEntries(Array.from(el.querySelectorAll('[data-stat]')).map((d) => [d.dataset.stat, d.dataset.value])),
    alarms: Array.from(el.querySelectorAll('[data-alarm]')).map((d) => d.dataset.alarm + '/' + d.dataset.sev),
    text: el.innerText
  })));
  eq(cards.map((c) => c.k), [2, 1, 0], 'sessions listed newest first');
  for (const c of cards) {
    const want = a.sessions[c.k];
    eq([c.n, c.first, c.last], [want.n, want.first, want.last], 'session ' + want.id + ' size and times');
    eq(c.stats, { maxRpm: String(want.maxRpm), minOilRunning: String(want.minOilRunning), maxClt: String(want.maxClt), maxOilT: String(want.maxOilT), minBatt: String(want.minBatt) }, 'session ' + want.id + ' extremes');
    eq(c.alarms.map((x) => x.split('/')[0]).sort(), Array.from(want.alarms).sort(), 'session ' + want.id + ' alarms');
    for (const ev of want.events) has(c.text, ev.split(',')[1] + ' A', 'session ' + want.id + ' PDM event');
  }
  ok(cards[0].alarms.includes('OIL LOW/red'), 'OIL LOW should be shown as a red alarm: ' + cards[0].alarms);
  has(cards[0].text, 'PDM-E PUMP: tripped (38 A)', 'the PDM event in words');

  // the last moments: the final records, newest last
  const last = await s.page.evaluate(() => Array.from(document.querySelectorAll('#lastWrap tr.rec')).map((tr) => Array.from(tr.cells).map((c) => c.innerText.replace(/\s+/g, ' ').trim())));
  eq(last.length, Math.min(25, a.rows.length), 'rows in the last-moments table');
  const tail = a.rows.slice(-last.length);
  last.forEach((cells, i) => {
    const row = tail[i];
    has(cells[0], row[a.col('time')], 'last-moments time, row ' + i);
    has(cells[0], '#' + row[0], 'last-moments record number, row ' + i);
    eq(cells[2].replace(/,/g, ''), row[a.col('rpm')], 'last-moments rpm, row ' + i);
    eq(cells[3], row[a.col('oil_psi')], 'last-moments oil pressure, row ' + i);
  });
  has(last[last.length - 1][0], 'last record', 'the newest record is marked');
  has(last[last.length - 1][1], 'OIL LOW', 'alarms in the last record');

  // the timeline: every alarm that appears has an "on at" entry, and the PDM event is there
  const line = await s.page.evaluate(() => Array.from(document.querySelectorAll('#timeline li')).map((li) => ({ kind: li.dataset.kind, name: li.dataset.name, text: li.innerText })));
  for (const sess of a.sessions) for (const name of sess.alarms) ok(line.some((e) => e.kind === 'alarm' && e.name === name), 'no timeline entry for ' + name);
  ok(line.some((e) => e.kind === 'event' && e.name === 'PDME:PUMP:TRP'), 'no timeline entry for the PDM event');
  ok(line.some((e) => /still on when this session's log stops/.test(e.text)), 'an alarm that is on in the last record must say so');
  ok(line.some((e) => /on at \d\d:\d\d:\d\d, last seen \d\d:\d\d:\d\d/.test(e.text)), 'an alarm that went off again must say when');
  eq(s.errors, [], 'script errors');
});

test('charts: six traces on one time axis, a value at any touched point, keyboard, and the same numbers as a table', async () => {
  const st = await stockGrab();
  const s = await session(null, {});
  await openFile(s, st.txt.name, st.txt.bytes);
  const a = ref.analyse(st.csv.bytes);
  const page = s.page;
  const info = await page.evaluate(() => ({
    picked: document.getElementById('sessPick').value,
    options: document.getElementById('sessPick').options.length,
    panels: Array.from(document.querySelectorAll('#charts figure.panel')).map((f) => ({
      title: f.querySelector('.ptitle').textContent, lines: f.querySelectorAll('path.ln').length, refs: f.querySelectorAll('path.ref').length,
      washes: f.querySelectorAll('rect.wred, rect.wyellow, rect.wgrey').length, cols: Array.from(f.querySelectorAll('[data-col]')).map((b) => b.dataset.col)
    })),
    note: document.getElementById('chartNote').textContent
  }));
  eq([info.picked, info.options], ['2', 3], 'the last session is shown first');
  eq(info.panels.map((p) => p.title), ['Alarms and PDM events', 'Engine speed · rpm', 'Oil pressure · psi', 'Oil and coolant temperature · °C', 'Lambda against target', 'Battery voltage · V', 'Fuel level · %'], 'chart panels');
  eq(info.panels.slice(1).map((p) => p.cols), [['rpm'], ['oil_psi'], ['oil_C', 'clt_C'], ['lambda', 'lambda_tgt'], ['batt_V'], ['fuel_sender', 'fuel_calc']], 'what each panel plots');
  eq(info.panels.slice(1).map((p) => [p.lines, p.refs]), [[1, 0], [1, 0], [2, 0], [1, 1], [1, 0], [2, 0]], 'lines per panel (lambda target is a reference line)');
  ok(info.panels.slice(1).every((p) => p.washes >= 1), 'alarm periods are marked in every panel');
  has(info.note, 'gauge clock', 'x axis is the gauge clock when it was set');

  // touch a point: the crosshair snaps to a record and every panel shows that record's values
  const sess = a.sessions[2];
  const plot = page.locator('#charts figure.panel svg').nth(2);
  await plot.scrollIntoViewIfNeeded();
  const box = await plot.boundingBox();
  // the plot area starts 46 px in from the left of the drawing and stops 14 or 96 px short of its right edge
  const right = box.width >= 560 ? 84 : 14;
  await page.mouse.move(box.x + 46 + (box.width - 46 - right) * 0.4, box.y + box.height / 2);
  const read = () => page.evaluate(() => ({
    seq: document.getElementById('readout').dataset.seq, text: document.getElementById('readout').innerText,
    values: Object.fromEntries(Array.from(document.querySelectorAll('#charts [data-col]')).map((b) => [b.dataset.col, b.textContent])),
    cross: Array.from(document.querySelectorAll('#charts line.cross')).map((l) => l.getAttribute('visibility'))
  }));
  let now = await read();
  const rowOf = (seq) => sess.rows.find((row) => row[0] === seq);
  const check = (got, what) => {
    const row = rowOf(got.seq);
    ok(row, what + ': the readout names record ' + got.seq + ', which is not in the session shown');
    has(got.text, row[a.col('time')], what + ': time in the readout');
    for (const col of ['rpm', 'oil_psi', 'oil_C', 'clt_C', 'lambda_tgt', 'batt_V', 'fuel_sender', 'fuel_calc']) eq(got.values[col].replace(/,/g, ''), row[a.col(col)], what + ': ' + col);
    eq(got.values.lambda, Number(row[a.col('lambda')]) === 0 ? '–' : row[a.col('lambda')], what + ': lambda (0.00 means no reading)');
    ok(got.cross.every((v) => v === 'visible'), what + ': the crosshair should run through every panel');
  };
  check(now, 'pointer');
  const middle = sess.rows.indexOf(rowOf(now.seq)) / sess.n;
  ok(middle > 0.25 && middle < 0.55, 'the crosshair is not under the pointer: record at ' + middle.toFixed(2) + ' of the session for a pointer at 0.40 of the plot');

  await page.focus('#charts');
  await page.keyboard.press('End');
  now = await read();
  eq(now.seq, sess.rows[sess.n - 1][0], 'End goes to the last record');
  check(now, 'End key');
  has(now.text, 'OIL LOW', 'alarms up at the crosshair are named');
  await page.keyboard.press('ArrowLeft');
  eq((await read()).seq, sess.rows[sess.n - 2][0], 'ArrowLeft steps one record back');
  await page.keyboard.press('Home');
  eq((await read()).seq, sess.rows[0][0], 'Home goes to the first record');

  // another session, by the picker
  await page.selectOption('#sessPick', '0');
  await page.focus('#charts');
  await page.keyboard.press('End');
  eq((await read()).seq, a.sessions[0].rows[a.sessions[0].n - 1][0], 'the picker changes the session the charts show');

  // the table twin: all the numbers, loaded a screenful at a time
  await page.click('#btnChartTable');
  const shown = await page.evaluate(() => ({ rows: document.querySelectorAll('#fullTable tbody tr').length, pick: document.getElementById('tablePick').value, head: Array.from(document.querySelectorAll('#fullTable thead th')).map((th) => th.textContent) }));
  eq(shown.pick, '0', 'the table opens on the session the charts show');
  eq(shown.head, a.header, 'table columns');
  eq(shown.rows, Math.min(150, a.sessions[0].n), 'rows drawn at first');
  const firstRow = await page.evaluate(() => Array.from(document.querySelector('#fullTable tbody tr').cells).map((c) => c.textContent));
  eq(firstRow, a.sessions[0].rows[0].map((c) => (c === '' ? '–' : c)), 'first table row (empty cells shown as a dash, not as zero)');
  eq(s.errors, [], 'script errors');
});

test('clock unset: no times, record numbers along the charts, and the capture says so', async () => {
  const gauge = new SimGauge({ image: image('unset'), steps: ['clock:unset'] });
  const s = await session(gauge, { fake: {} });
  await connect(s);
  has((await state(s.page)).facts, 'Its clock is not set', 'what the page says after connecting');
  await grab(s);
  const r = await result(s.page);
  eq([r.level, r.csv, r.image], ['good', 'verified', 'verified'], 'verdict');
  has(r.tiles, 'not set', 'clock tile');
  const txt = await saved(s, '.txt'), csv = await saved(s, '.csv');
  const cap = splitCapture(txt.bytes);
  eq([cap.host.gauge_clock, cap.host.gauge_minus_host_s], ['unset', undefined], '#HOST clock line');
  const a = ref.analyse(csv.bytes);
  ok(a.rows.length > 20 && a.rows.every((row) => row[a.col('time')] === ''), 'the test log should have empty time cells');
  has(await s.page.evaluate(() => document.getElementById('chartNote').textContent), 'record number', 'x axis falls back to the record number');
  const last = await s.page.evaluate(() => document.querySelector('#lastWrap tr.rec.last th').innerText);
  has(last, '#' + a.rows[a.rows.length - 1][0], 'records are named by number when there is no time');
  has(await s.page.evaluate(() => document.getElementById('sessions').innerText), 'gauge clock not set', 'session card');
  await rules(s);
});

test('empty log: rows=0 is a verified, empty log - not an error', async () => {
  const gauge = new SimGauge({ image: image('blank'), steps: ['clock:07:00:00'] });
  const s = await session(gauge, { fake: {} });
  await connect(s);
  has((await state(s.page)).facts, 'It holds 0 records', 'what the page says after connecting');
  await grab(s);
  const r = await result(s.page);
  eq([r.level, r.csv, r.image, r.rows], ['good', 'verified', 'verified', '0'], 'verdict');
  has(r.verdict, 'The log is empty', 'verdict in words');
  const csv = await saved(s, '.csv');
  const truth = ref.dumps(s.bridge.pageBytes());
  eq([truth.csv[0].begin.rows, truth.csv[0].end.rows, truth.csv[0].end.crc32], ['0', '0', 'AF2EE92F'], 'what the gauge sent for an empty log');
  sameBytes(csv.bytes, truth.csv[0].bytes, 'saved .csv is the header line alone');
  eq(await s.page.evaluate(() => ['tiles', 'lastSec', 'sessSec', 'timeSec', 'chartSec', 'tableSec'].map((id) => document.getElementById(id).hidden)), [true, true, true, true, true, true], 'nothing to chart, so no empty charts');
  await rules(s);
});

test('the recorder\'s engine-off limit: the page says when the gauge has stopped recording by itself, and when it is still recording', async () => {
  // a parked car with an alarm up, switched on for longer than the 5 minutes the recorder gives a stopped engine
  let s = await session(new SimGauge({ image: image('blank'), steps: ['clock:07:00:00', 'parked:330'] }), { fake: {} });
  await connect(s);
  let facts = (await state(s.page)).facts;
  has(facts, 'It holds 300 records', 'records after 330 s parked with an alarm');
  has(facts, 'It has stopped recording by itself.', 'held');
  has(facts, 'records 5 minutes at most, and that is used up', 'held, the limit in words');
  has(facts, 'Nothing is recorded now, whatever alarm is up, until the engine turns or the gauge is powered up again.', 'held, what ends it');
  lacks(facts, 'An alarm is up', 'the page does not claim an alarm it cannot see');
  eq(/recording right now/.test(facts), false, 'a held gauge is not called recording');
  await grab(s);
  const r = await result(s.page);
  eq([r.level, r.csv, r.image, r.rows], ['good', 'verified', 'verified', '300'], 'verdict');
  await rules(s);
  s.gauge.kill();
  await s.context.close();

  // the alarm went away a minute ago: the five minutes are still used up, and the gauge and the page still say so
  s = await session(new SimGauge({ image: image('blank'), steps: ['clock:07:00:00', 'parked:330', 'idle:60'] }), { fake: {} });
  await connect(s);
  facts = (await state(s.page)).facts;
  has(facts, 'It has stopped recording by itself.', 'still held with no alarm up');
  eq(/recording right now/.test(facts), false, 'and not called recording');
  s.gauge.kill();
  await s.context.close();

  // the same car 20 s after it was switched on: still recording, and the page says how long that can go on
  s = await session(new SimGauge({ image: image('blank'), steps: ['clock:07:00:00', 'parked:20'] }), { fake: {} });
  await connect(s);
  facts = (await state(s.page)).facts;
  has(facts, 'It is recording right now - the engine is turning, or an alarm is up or has just cleared.', 'recording');
  has(facts, 'With the engine not turning it stops by itself after 5 minutes of recording', 'recording, the limit in words');
  eq(/stopped recording by itself/.test(facts), false, 'a recording gauge is not called held');
  await rules(s);
  s.gauge.kill();
  await s.context.close();

  // firmware from before the limit: no held=, no offmax= on its status line. There an alarm records for as long as it is up.
  const info = '#BBX INFO proto=1 layout=5 recsize=44 capacity=2210 chip=131072 present=1 mounted=1 records=61 nextseq=62 nextidx=61 session=3 logging=1 rtc=12:00:00 uptime=7\n';
  s = await session(new ScriptedGauge({ answers: { i: info } }), { fake: {} });
  await connect(s);
  facts = (await state(s.page)).facts;
  has(facts, 'It is recording right now', 'older firmware, recording');
  has(facts, 'every second it stays on writes over the oldest record', 'older firmware: no limit to speak of');
  eq(/stops by itself|stopped recording by itself/.test(facts), false, 'older firmware is not said to stop by itself');
  await rules(s);
  s.gauge.kill && s.gauge.kill();
  await s.context.close();

  // a gauge whose firmware took 'held' back once the alarm had gone: its count says the same
  const spent = info.replace('logging=1', 'logging=0').replace(' rtc=', ' held=0 offrec=300 offmax=300 rtc=');
  s = await session(new ScriptedGauge({ answers: { i: spent } }), { fake: {} });
  await connect(s);
  facts = (await state(s.page)).facts;
  has(facts, 'It has stopped recording by itself. With the engine not turning the gauge records 5 minutes at most, and that is used up.', 'used up, by the count');
});

test('wrapped ring: 2210 records in a sane time, and the page stays light', async () => {
  const gauge = new SimGauge({ image: image('wrapped'), steps: ['clock:11:00:00'] });
  const s = await session(gauge, { fake: {} });
  await connect(s);
  const took = await grab(s, 90000);
  const r = await result(s.page);
  eq([r.level, r.csv, r.image, r.rows, r.logTries, r.imageTries], ['good', 'verified', 'verified', '2210', '1', '1'], 'verdict');
  ok(took < 30000, 'the grab took ' + took + ' ms');
  has(r.verdict, 'memory is full', 'the page says the ring has gone round');
  const csv = await saved(s, '.csv');
  sameBytes(csv.bytes, ref.dumps(s.bridge.pageBytes()).csv[0].bytes, 'saved .csv against the gauge\'s CSV payload');
  const page = s.page;
  const dom = await page.evaluate(() => ({ all: document.querySelectorAll('*').length, last: document.querySelectorAll('#lastWrap tr.rec').length, timeline: document.querySelectorAll('#timeline li').length }));
  ok(dom.all < 6000, 'the page built ' + dom.all + ' elements for the summary');
  eq(dom.last, 25, 'last-moments rows');
  // the full table: a screenful at first, more as it is scrolled, never all 2210 at once up front
  const t0 = Date.now();
  await page.click('#tableBox > summary');
  await page.waitForSelector('#fullTable tbody tr');
  const opened = Date.now() - t0;
  const first = await page.evaluate(() => document.querySelectorAll('#fullTable tbody tr').length);
  ok(first >= 100 && first <= 300, 'rows drawn on opening the table: ' + first);
  ok(opened < 3000, 'opening the table took ' + opened + ' ms');
  await page.evaluate(() => { const w = document.getElementById('tableWrap'); w.scrollTop = w.scrollHeight; });
  await page.waitForFunction((n) => document.querySelectorAll('#fullTable tbody tr').length > n, first, { timeout: 5000 });
  await page.check('#tableNewest');
  const top = await page.evaluate(() => document.querySelector('#fullTable tbody tr th').textContent);
  const a = ref.analyse(csv.bytes);
  eq(top, a.rows[a.rows.length - 1][0], '"Newest first" puts the last record on top');
  eq(await page.evaluate(() => document.querySelectorAll('#fullTable tbody tr').length), 150, 'changing the order starts a fresh screenful');
  await rules(s);
});

test('a byte damaged in transit: the page notices, asks again by itself, and ends up verified', async () => {
  const img = image('multi');
  const gauge = new SimGauge({ image: img, steps: ['clock:14:20:00'] });
  const hits = [];
  const flip = (line, from) => {             // change one digit after 'from' into another digit: nothing but a checksum can tell
    const out = Buffer.from(line);
    for (let i = from; i < out.length; i++) if (out[i] >= 0x30 && out[i] <= 0x39) { out[i] = out[i] === 0x37 ? 0x31 : 0x37; return out; }
    return out;
  };
  const tamper = (line, ctx) => {
    if (ctx.block === 'csv' && ctx.nth === 1 && ctx.index === 40) { hits.push('csv'); return flip(line, 12); }
    if (ctx.block === 'raw' && ctx.nth === 1 && ctx.index === 1000) { hits.push('raw1'); return flip(line, 8); }
    if (ctx.block === 'raw' && ctx.nth === 2 && ctx.index === 2000) { hits.push('raw2'); return flip(line, 8); }
    return line;
  };
  const s = await session(gauge, { fake: {}, tamper });
  await connect(s);
  await grab(s);
  const r = await result(s.page);
  eq(hits, ['csv', 'raw1', 'raw2'], 'damage done in transit');
  eq([r.level, r.csv, r.image, r.label], ['good', 'verified', 'verified', 'VERIFIED'], 'verdict');
  eq([r.logTries, r.imageTries], ['2', '2'], 'tries (CSV: one damaged, one clean; image: two damaged copies that complete each other)');
  has(r.verdict, 'put together from more than one try', 'a merged chip image is called that');
  eq(s.bridge.keyString().replace(/^i+/, 'i'), 'illrr', 'keys sent');
  const csv = await saved(s, '.csv'), bin = await saved(s, '.bin'), txt = await saved(s, '.txt');
  const clean = ref.dumps(s.bridge.gaugeBytes());         // what the gauge sent, before the damage
  sameBytes(csv.bytes, clean.csv[1].bytes, 'saved .csv against the gauge\'s CSV payload');
  sameBytes(bin.bytes, fs.readFileSync(img), 'saved .bin against the chip image');
  const seen = ref.dumps(splitCapture(txt.bytes).transcript);
  eq([seen.csv.map((c) => c.good), seen.raw.map((x) => x.good)], [[false, true], [false, false]], 'the capture keeps the damaged copies as they arrived');
  // reopened later, the capture gives the same answer
  const again = await openFile(s, txt.name, txt.bytes);
  eq([again.level, again.csv, again.image], ['good', 'verified', 'verified'], 'verdict when the capture is reopened');
  await rules(s);
});

test('damage that will not go away: three tries, then the page says DAMAGED and does not pass it off as a log', async () => {
  const gauge = new SimGauge({ image: image('unset'), steps: ['clock:14:20:00'] });
  const tamper = (line, ctx) => {
    if (ctx.block !== 'csv' || ctx.index !== 5) return line;
    const out = Buffer.from(line);
    out[out.length - 4] ^= 0x01;
    return out;
  };
  const s = await session(gauge, { fake: {}, tamper });
  await connect(s);
  await grab(s);
  const r = await result(s.page);
  eq([r.level, r.csv, r.image, r.logTries, r.imageTries, r.result], ['bad', 'damaged', 'verified', '3', '1', 'log-failed'], 'verdict');
  has(r.label, 'DAMAGED', 'the label');
  has(r.verdict, 'checksum does not match', 'the reason, in words');
  has(await s.page.evaluate(() => document.getElementById('lastH').textContent), 'last records that arrived', 'the last-moments heading no longer claims to be the end of the log');
  eq(s.bridge.keyString().replace(/^i+/, 'i'), 'illlr', 'keys sent: three tries at the log, and the chip image still taken');
  has(r.verdict, 'chip image', 'the chip image is still there');
  await rules(s);
});

test('reader stall: the gauge gives up (status=stalled), the page asks again and gets it', async () => {
  const gauge = new SimGauge({ image: image('wrapped'), steps: ['clock:11:00:00'], speed: 5 });
  const s = await session(gauge, { fake: {} });
  await connect(s);
  // the moment the first CSV dump starts, the "phone" stops taking data for long enough that the gauge gives up
  let stalled = false;
  const watch = gauge.onData;
  gauge.onData = (bytes) => {
    watch(bytes);
    if (!stalled && bytes.includes('#BBX CSV BEGIN')) { stalled = true; s.bridge.stall(2500); }
  };
  await grab(s, 90000);
  ok(stalled, 'the test never stalled the reader');
  const r = await result(s.page);
  const seen = ref.dumps(s.bridge.pageBytes());
  eq(seen.csv.map((c) => c.end && c.end.status), ['stalled', 'ok'], 'how the gauge ended each CSV dump');
  ok(+seen.csv[0].end.rows < 2210, 'the stalled dump should be short');
  eq([r.level, r.csv, r.image, r.rows, r.logTries], ['good', 'verified', 'verified', '2210', '2'], 'verdict');
  await rules(s);
});

test('serial: gauge unplugged in the middle of the log - what arrived is kept and called incomplete', async () => {
  const gauge = new SimGauge({ image: image('wrapped'), steps: ['clock:11:00:00'] });
  const s = await session(gauge, { fake: {} });
  await connect(s);
  let seen = 0, pulled = false;
  const watch = gauge.onData;
  gauge.onData = (bytes) => {
    watch(bytes);
    if (bytes.includes('#BBX CSV BEGIN')) seen = 1;
    if (seen && !pulled && (seen += bytes.length) > 60000) { pulled = true; s.bridge.unplug().then(() => gauge.kill()); }
  };
  await grab(s);
  ok(pulled, 'the test never pulled the cable');
  const st = await state(s.page);
  eq(st.state, 'idle', 'the page goes back to "not connected"');
  has(st.status, 'unplugged', 'status line');
  has(st.advice, 'Plug it in again', 'advice');
  const r = await result(s.page);
  eq([r.level, r.csv, r.image, r.result], ['bad', 'damaged', 'none', 'unplugged'], 'verdict');
  has(r.verdict, 'unplugged', 'verdict in words');
  has(r.verdict, 'it stops before its end line', 'verdict in words');
  ok(+r.rows > 50 && +r.rows < 2210, 'rows that arrived before the cable came out: ' + r.rows);
  eq(await s.page.evaluate(() => document.querySelectorAll('#keptList li').length), 1, 'the partial capture is kept');
  ok(await s.page.isVisible('#btnConnect') && !(await s.page.isVisible('#btnGrab')), 'Connect is offered again');
  const log = await s.bridge.log();
  eq(log.filter((e) => e.op === 'close').map((e) => [e.readableLocked, e.writableLocked]), [[false, false]], 'the dead port is closed with its streams released');
  eq(s.errors, [], 'script errors');
  eq(s.bridge.faults, [], 'rules of the wire');
});

test('usb: gauge unplugged during the chip image - the verified log stands, the image is called incomplete; plug in, one tap, grab again', async () => {
  const img = image('multi');
  const gauge = new SimGauge({ image: img, steps: ['clock:14:20:00'] });
  const s = await session(gauge, { fake: {}, context: { userAgent: ANDROID_UA } });
  eq(await s.page.isChecked('#optUsb'), true, 'an Android phone starts on USB');
  await connect(s);
  let seen = 0, pulled = false;
  const watch = gauge.onData;
  gauge.onData = (bytes) => {
    watch(bytes);
    if (bytes.includes('#BBX RAW BEGIN')) seen = 1;
    if (seen && !pulled && (seen += bytes.length) > 80000) { pulled = true; s.bridge.unplug().then(() => gauge.kill()); }
  };
  await grab(s);
  const r = await result(s.page);
  eq([r.level, r.csv, r.image, r.result, r.label], ['warn', 'verified', 'partial', 'unplugged', 'VERIFIED, WITH A WARNING'], 'verdict');
  has(r.verdict, 'chip image is NOT complete', 'verdict in words');
  has(r.verdict, 'No .bin is offered', 'half a chip is not offered as a file');
  eq(r.saves, ['all', '.txt', '.csv'], 'what can be saved');
  eq((await state(s.page)).state, 'idle', 'not connected any more');
  eq(await s.page.isVisible('#btnChoose'), false, 'no one-tap reconnect while the gauge is unplugged');

  // back in: the browser still knows the gauge, so Connect goes straight to it without the chooser
  const gauge2 = new SimGauge({ image: img, steps: ['clock:14:25:00'] }).start();
  gauge2.started = true;
  s.gauge = gauge2;
  open.push({ gauge: gauge2, context: { close: async () => {} } });
  s.bridge.setGauge(gauge2);
  await s.bridge.plug();
  await s.page.waitForSelector('#btnChoose:not([hidden])', { timeout: 5000 });
  const before = (await s.bridge.log()).filter((e) => e.op === 'requestDevice').length;
  await connect(s);
  eq((await s.bridge.log()).filter((e) => e.op === 'requestDevice').length, before, 'reconnecting to a known gauge must not open the chooser');
  await grab(s);
  const r2 = await result(s.page);
  eq([r2.level, r2.csv, r2.image], ['good', 'verified', 'verified'], 'verdict of the second grab');
  eq(await s.page.evaluate(() => document.querySelectorAll('#keptList li').length), 2, 'both captures are kept');
  const log = (await s.bridge.log()).filter((e) => e.api === 'usb');
  const claims = log.filter((e) => e.op === 'claimInterface').map((e) => e.number);
  eq(claims, [0, 1, 0, 1], 'claim order, both times');
  eq(s.errors, [], 'script errors');
  eq(s.bridge.faults, [], 'rules of the wire');
  eq((await s.bridge.log()).filter((e) => e.api === 'rig'), [], 'things a real browser would have refused');
});

test('old firmware: recognised by its help text, log rebuilt from the rows, clearly UNVERIFIED', async () => {
  const gauge = new LegacyGauge();
  const s = await session(gauge, { fake: {} });
  await connect(s);
  const st = await state(s.page);
  eq(st.proto, 'old', 'firmware dialect');
  has(st.facts, 'older firmware', 'what the page says after connecting');
  await grab(s);
  const r = await result(s.page);
  eq([r.level, r.csv, r.image, r.old, r.rows, r.sessions, r.label], ['warn', 'unverified', 'none', '1', '61', '2', 'UNVERIFIED (old firmware)'], 'verdict');
  has(r.verdict, 'without a checksum', 'verdict in words');
  for (const line of ['OK: the gauge announced 61 records, 61 arrived', 'OK: the record numbers run on without a gap', 'OK: every row has all 28 fields', 'OK: the dump reached its end line']) has(r.verdict, line, 'sanity checks');
  eq(r.saves, ['all', '.txt', '.csv'], 'no chip image from old firmware');
  eq(gauge.keys.replace(/^i+/, 'i'), 'il', 'keys sent: never r, never anything else');
  // the saved CSV: the fixture's rows, in today's column format
  const csv = await saved(s, '.csv');
  const fixture = fs.readFileSync(path.join(FIXTURES, 'legacy_capture.txt'), 'latin1').split('\n').map((l) => l.replace(/\r$/, ''));
  const rows = fixture.filter((l) => /^\d+,\d+,/.test(l));
  eq(rows.length, 61, 'rows in the fixture');
  const lines = csv.bytes.toString('latin1').split('\n');
  eq(lines.length, 63, 'lines in the saved CSV (header, 61 rows, final newline)');
  eq(lines[0], fixture.find((l) => l.startsWith('seq,session,time')), 'header');
  rows.forEach((row, i) => {
    const want = row.split(','), got = lines[i + 1].split(',');
    eq(got.length, 28, 'fields in row ' + (i + 1));
    want[2] = want[2] === '--:--:--' ? '' : want[2];
    want[25] = String(parseInt(want[25], 16));
    want[26] = '0x' + want[26];
    eq(got, want, 'row ' + (i + 1));
  });
  // read like any other log
  const page = s.page;
  const text = await page.evaluate(() => document.getElementById('sessions').innerText + '\n' + document.getElementById('timeline').innerText);
  has(text, 'PDM-E PUMP: tripped (38 A)', 'PDM events');
  has(text, 'PDM-L HIBM: fault (9 A)', 'PDM events');
  has(text, 'gauge clock not set', 'the session logged without a clock');
  has(text, 'OIL LOW', 'alarms');
  const chips = await page.evaluate(() => Array.from(document.querySelectorAll('#sessions [data-alarm]')).map((d) => d.dataset.alarm + '/' + d.dataset.sev));
  ok(chips.includes('OIL LOW/red') && chips.includes('CLT HOT/yellow'), 'alarm colours come from the mask, not the name: ' + chips);
  const cap = splitCapture((await saved(s, '.txt')).bytes);
  ok(Buffer.concat(s.bridge.toPage).indexOf(cap.transcript) >= 0, 'the capture is not the gauge\'s bytes verbatim');
  await rules(s);
});

test('old firmware that loses a row: asked again by itself; if rows stay missing it says INCOMPLETE', async () => {
  const drop = (lines, attempt) => (attempt === 1 ? lines.filter((l) => !l.toString('latin1').startsWith('17,')) : lines);
  let s = await session(new LegacyGauge({ mangle: drop }), { fake: {} });
  await connect(s);
  await grab(s);
  let r = await result(s.page);
  eq([r.level, r.csv, r.rows, r.logTries, r.label], ['warn', 'unverified', '61', '2', 'UNVERIFIED (old firmware)'], 'verdict after a retry');
  await rules(s);
  await teardown();

  s = await session(new LegacyGauge({ mangle: (lines) => lines.filter((l) => !l.toString('latin1').startsWith('17,')) }), { fake: {} });
  await connect(s);
  await grab(s);
  r = await result(s.page);
  eq([r.level, r.csv, r.rows, r.logTries, r.result], ['bad', 'damaged', '60', '3', 'log-failed'], 'verdict when every try is short');
  has(r.label, 'UNVERIFIED AND INCOMPLETE', 'the label');
  has(r.verdict, 'FAILED: the gauge announced 61 records, 60 arrived', 'what failed');
  has(r.verdict, 'FAILED: the record numbers jump in 1 place', 'what failed');
  await rules(s);
});

test('no answer: the page says what to check - 12 V, the cable, another program', async () => {
  const s = await session(new ScriptedGauge({}), { fake: {} });
  await s.page.click('#btnConnect');
  await s.page.waitForSelector('#advice:not([hidden])', { timeout: 15000 });
  const st = await state(s.page);
  eq(st.state, 'idle', 'state');
  has(st.status, 'did not answer', 'status');
  for (const word of ['12 V', 'cable', 'another program']) has(st.advice, word, 'advice');
  eq(s.gauge.keys, 'iii', 'three polite tries, nothing else');
  const log = await s.bridge.log();
  eq(log.filter((e) => e.op === 'close').length, 1, 'the port is closed again');
  await rules(s);
});

test('a gauge that talks but never answers: said differently from a dead one', async () => {
  const s = await session(new ScriptedGauge({ boot: '[ECU ] OK      rpm=0\n', chatter: '[FRAM] idle log 61/2210 s3 seq=62\n' }), { fake: {} });
  await s.page.click('#btnConnect');
  await s.page.waitForSelector('#advice:not([hidden])', { timeout: 15000 });
  has((await state(s.page)).advice, 'is sending, but it did not answer', 'advice');
  await rules(s);
});

test('no FRAM: present=0 / mounted=0 is reported as "no memory chip", and Grab is not offered', async () => {
  const info = '#BBX INFO proto=1 layout=5 recsize=44 capacity=2210 chip=131072 present=0 mounted=0 records=0 nextseq=1 nextidx=0 session=1 logging=0 rtc=unset uptime=7\n';
  const s = await session(new ScriptedGauge({ answers: { i: info, l: 'FRAM: not available\r\n', r: 'FRAM: not available\r\n' } }), { fake: {} });
  await connect(s);
  const st = await state(s.page);
  has(st.facts, 'no working memory chip (FRAM)', 'what the page says');
  has(st.status, 'no memory chip', 'status');
  eq(await s.page.isDisabled('#btnGrab'), true, 'Grab is disabled');
  eq(s.gauge.keys, 'i', 'keys sent');
  await rules(s);
});

test('a chip the gauge could not read at power-up (standdown=read): said as that, with what to do, and Grab is not offered', async () => {
  const info = '#BBX INFO proto=1 layout=5 recsize=44 capacity=2210 chip=131072 present=1 mounted=0 records=0 nextseq=1 nextidx=0 session=1 logging=0 rtc=unset uptime=7 held=0 offrec=0 offmax=300 standdown=read\n';
  const why = 'FRAM: not available - the chip could not be read at power-up and is left as it is. Switch the gauge off and on, then try again\r\n';
  const s = await session(new ScriptedGauge({ answers: { i: info, l: why, r: why } }), { fake: {} });
  await connect(s);
  const st = await state(s.page);
  has(st.facts, 'it could not read its memory chip (FRAM) when it was switched on', 'what the page says');
  has(st.facts, 'nothing on it was changed', 'and that nothing is lost');
  has(st.facts, 'switched off and on again', 'and what to do');
  has(st.facts, 'the fuel figure on the chip is not kept up', 'and what such a power-up costs besides');
  lacks(st.facts, 'no working memory chip', 'not called a missing chip');
  has(st.status, 'Switch it off and on', 'status');
  eq(await s.page.isDisabled('#btnGrab'), true, 'Grab is disabled');
  eq(s.gauge.keys, 'i', 'keys sent');
  // a capture saved from such a gauge says the same when it is opened
  const r = await openFile(s, 'unread.txt', Buffer.from('=== Rally CAN Gauge ===\r\n' + info.replace('\n', '\r\n') + why, 'latin1'));
  eq(r.label, 'CHIP NOT READ', 'an opened capture: the label');
  has(r.verdict, 'nothing on the chip was changed', 'an opened capture: the words');
  has(r.verdict, 'the fuel figure on the chip is not kept up', 'an opened capture: the fuel figure');
  await rules(s);
});

test('a status line that does not say why the chip is left alone (firmware of a few commits): neither cause is claimed', async () => {
  const info = '#BBX INFO proto=1 layout=5 recsize=44 capacity=2210 chip=131072 present=1 mounted=0 records=0 nextseq=1 nextidx=0 session=1 logging=0 rtc=unset uptime=7 held=0 offrec=0 offmax=300\n';
  const s = await session(new ScriptedGauge({ answers: { i: info, l: 'FRAM: not available\r\n', r: 'FRAM: not available\r\n' } }), { fake: {} });
  await connect(s);
  const st = await state(s.page);
  has(st.facts, 'it has left its memory chip (FRAM) alone since it was switched on', 'what the page says');
  has(st.facts, 'this firmware does not say which', 'and that it cannot tell');
  lacks(st.facts, 'nothing on it was changed', 'not said to be untouched: that firmware sent the same line after a failed format');
  lacks(st.facts, 'no working memory chip', 'not called a missing chip');
  has(st.status, 'has left its memory chip alone', 'status');
  eq(await s.page.isDisabled('#btnGrab'), true, 'Grab is disabled');
  const r = await openFile(s, 'alone.txt', Buffer.from('=== Rally CAN Gauge ===\r\n' + info.replace('\n', '\r\n') + 'FRAM: not available\r\n', 'latin1'));
  eq(r.label, 'CHIP LEFT ALONE', 'an opened capture: the label');
  lacks(r.verdict, 'nothing on the chip was changed', 'an opened capture: not said to be untouched');
  await rules(s);
});

test('a format that did not complete (standdown=format): not passed off as a chip on which nothing was changed', async () => {
  const info = '#BBX INFO proto=1 layout=5 recsize=44 capacity=2210 chip=131072 present=1 mounted=0 records=0 nextseq=1 nextidx=0 session=1 logging=0 rtc=unset uptime=7 held=0 offrec=0 offmax=300 standdown=format\n';
  const why = 'FRAM: not available - the format could not be completed (writes did not read back). Switch the gauge off and on, then try again\r\n';
  const s = await session(new ScriptedGauge({ answers: { i: info, l: why, r: why } }), { fake: {} });
  await connect(s);
  const st = await state(s.page);
  has(st.facts, 'a format of its memory chip (FRAM) did not complete', 'what the page says');
  has(st.facts, 'it then formats the chip again by itself', 'and what to do');
  has(st.facts, 'format again from a serial console (X, then Y)', '... or, if it does not');
  lacks(st.facts, 'stopped answering', 'the chip still answers');
  lacks(st.facts, 'nothing on it was changed', 'not said to be untouched');
  lacks(st.facts, 'no working memory chip', 'not called a missing chip');
  has(st.status, 'format of the gauge\'s memory chip did not complete', 'status');
  eq(await s.page.isDisabled('#btnGrab'), true, 'Grab is disabled');
  eq(s.gauge.keys, 'i', 'keys sent');
  const r = await openFile(s, 'format.txt', Buffer.from('=== Rally CAN Gauge ===\r\n' + info.replace('\n', '\r\n') + why, 'latin1'));
  eq(r.label, 'FORMAT FAILED', 'an opened capture: the label');
  lacks(r.verdict, 'nothing on the chip was changed', 'an opened capture: not said to be untouched');
  // standdown=read is the read that failed at power-up
  const unread = 'FRAM: not available - the chip could not be read at power-up and is left as it is. Switch the gauge off and on, then try again\r\n';
  const read = await openFile(s, 'read.txt', Buffer.from('=== Rally CAN Gauge ===\r\n' + info.replace('standdown=format', 'standdown=read').replace('\n', '\r\n') + unread, 'latin1'));
  eq(read.label, 'CHIP NOT READ', 'standdown=read: the label');
  await rules(s);
});

test('a format cut short by a chip that stopped answering (present=0, standdown=format): still a failed format, not a gauge without a chip', async () => {
  const info = '#BBX INFO proto=1 layout=5 recsize=44 capacity=2210 chip=131072 present=0 mounted=0 records=0 nextseq=1 nextidx=0 session=1 logging=0 rtc=unset uptime=7 held=0 offrec=0 offmax=300 standdown=format\n';
  const why = 'FRAM: not available - the format could not be completed (writes did not read back) - and the chip has since stopped answering. Switch the gauge off and on, then try again\r\n';
  const s = await session(new ScriptedGauge({ answers: { i: info, l: why, r: why } }), { fake: {} });
  await connect(s);
  const st = await state(s.page);
  has(st.facts, 'a format of its memory chip (FRAM) did not complete', 'what the page says');
  has(st.facts, 'and the chip has stopped answering since', 'and that the chip is silent now');
  has(st.facts, 'it then formats the chip again by itself', 'and what to do');
  lacks(st.facts, 'no working memory chip', 'not called a missing chip');
  has(st.status, 'format of the gauge\'s memory chip did not complete', 'status');
  eq(await s.page.isDisabled('#btnGrab'), true, 'Grab is disabled');
  eq(s.gauge.keys, 'i', 'keys sent');
  const r = await openFile(s, 'gone.txt', Buffer.from('=== Rally CAN Gauge ===\r\n' + info.replace('\n', '\r\n') + why, 'latin1'));
  eq(r.label, 'FORMAT FAILED', 'an opened capture: the label');
  await rules(s);
});

test('a terminal log whose last status line is older than the trouble: the gauge\'s own words say what happened', async () => {
  const ok = '#BBX INFO proto=1 layout=5 recsize=44 capacity=2210 chip=131072 present=1 mounted=1 records=36 nextseq=37 nextidx=36 session=3 logging=0 rtc=15:03:00 uptime=7 held=0 offrec=0 offmax=300 standdown=no\r\n';
  const failed = 'FORMAT ARMED: send \'Y\' within 5 s to erase the FRAM\r\nFRAM: formatting (header, fuel slots, log pointer, IMU level calibration, impact captures)...\r\n'
    + 'FRAM: WARNING the format could not be completed (writes did not read back). No black box and no fuel memory until the gauge is switched off and on again\r\n'
    + 'FRAM: FORMAT FAILED - switch the gauge off and on. It then formats the chip by itself; if the old log is still there instead, send X then Y again\r\n'
    + 'FRAM: not available - the format could not be completed (writes did not read back). Switch the gauge off and on, then try again\r\n';
  const unread = 'FRAM: not available - the chip could not be read at power-up and is left as it is. Switch the gauge off and on, then try again\r\n';
  const s = await session(new ScriptedGauge({}), { fake: {} });
  // the status line was asked for before the format failed: it still says "mounted"
  let r = await openFile(s, 'a.txt', Buffer.from('=== Rally CAN Gauge ===\r\n' + ok + failed, 'latin1'));
  eq(r.label, 'FORMAT FAILED', 'a format that failed after the status line');
  lacks(r.verdict, 'no working memory chip', 'not called a missing chip');
  // a healthy status line from an earlier power-up, then the power-up that could not read the chip: only the gauge's
  // words say so - when it happened, and in the answer to a key
  const banner = '\r\n=== Rally CAN Gauge ===\r\n';
  const standdown = 'FRAM: WARNING the chip could not be read at power-up and is left as it is. No black box and no fuel memory until the gauge is switched off and on again\r\n'
    + 'FRAM: the fuel figure on the chip is not kept up meanwhile - if the next power-up restores it, it is the one saved before this power-up, with none of this run\'s fuel taken off\r\n';
  for (const [name, words] of [['b1.txt', standdown + unread], ['b2.txt', standdown], ['b3.txt', unread]]) {
    r = await openFile(s, name, Buffer.from(banner + ok + banner + words, 'latin1'));
    eq(r.label, 'CHIP NOT READ', name + ': a chip that was not read, after a healthy status line');
    has(r.verdict, 'nothing on the chip was changed', name + ': the words');
  }
  // ... and the same with no status line anywhere in the file: it is a capture all the same
  r = await openFile(s, 'b4.txt', Buffer.from(banner + standdown + unread, 'latin1'));
  eq(r.label, 'CHIP NOT READ', 'no status line at all in the log');
  // the trouble, then a power-up that went well and no dump: the newer word counts, and there is simply no log here -
  // with a status line after it, and without one
  const mounted = 'FRAM: FM24V10 online, 128 KB, I2C at 1000 kHz\r\nFRAM: mounted - log resumes at seq 37 (36/2210 records), session 3\r\n';
  const reformatted = 'FRAM: FM24V10 online, 128 KB, I2C at 1000 kHz\r\nFRAM: the last format was not finished - doing it again\r\n'
    + 'FRAM: formatting (header, fuel slots, log pointer, IMU level calibration, impact captures)...\r\nFRAM: formatted - log holds 2210 records (73 min at 1 rec/2s)\r\n';
  const down = ok.replace('mounted=1', 'mounted=0').replace('standdown=no', 'standdown=read');
  for (const [name, text] of [['c1.txt', failed + banner + mounted + ok], ['c2.txt', ok + failed + banner + reformatted],
    ['c3.txt', ok + standdown + unread + banner + mounted], ['c4.txt', down + unread + banner + mounted]]) {
    r = await openFile(s, name, Buffer.from(banner + text, 'latin1'));
    eq(r.label, 'NO LOG', name + ': a later power-up that found the chip');
  }
  // a chip that stopped answering while the gauge ran: said when it happened, in the answer to a key, and - by older
  // firmware - in an answer that gives no reason, after a status line that had the chip in use
  const quit = 'FRAM: 8 consecutive errors (last: nack/bus error) - giving up on the chip\r\n';
  const given = 'FRAM: not available - the chip has stopped answering (8 failed transfers in a row) and is given up on until the gauge is switched off and on again\r\n';
  for (const [name, words] of [['d1.txt', quit], ['d2.txt', given], ['d3.txt', 'FRAM: not available\r\n'], ['d4.txt', quit + 'FRAM: not available\r\n']]) {
    r = await openFile(s, name, Buffer.from(banner + ok + words, 'latin1'));
    eq(r.label, 'CHIP STOPPED ANSWERING', name + ': a chip the gauge gave up on');
    has(r.verdict, 'Switch the gauge off and on, then grab again', name + ': what to do');
    lacks(r.verdict, 'no working memory chip', name + ': not called a missing chip');
  }
  // no chip at all: the bare answer with nothing before it, and the line of the power-up itself
  for (const [name, words] of [['e1.txt', 'FRAM: not available\r\n'], ['e2.txt', 'FRAM: no response at 0x50 - persistence and black box disabled\r\n']]) {
    r = await openFile(s, name, Buffer.from(banner + words, 'latin1'));
    eq(r.label, 'NO MEMORY CHIP', name + ': no chip');
  }
  // A terminal that attached after the lines of the second power-up had gone. The dump itself says that the chip is read
  // again: a damaged one is asked for again, and nothing is said of a chip there is no log to read from.
  const dumped = simRun(['--image', image('twoDrives'), '--no-debug', 'key:l', 'pump:9000']).toString('latin1');
  const bad = dumped.slice(dumped.indexOf('log: scanning ring')).replace(',0x', ',x');      // (one row arrives damaged)
  for (const [name, before] of [['g1.txt', 'FRAM: not available\r\n'], ['g2.txt', standdown + unread], ['g3.txt', down + unread], ['g4.txt', ok + quit + given]]) {
    r = await openFile(s, name, Buffer.from(banner + before + bad, 'latin1'));
    has(r.label, 'DAMAGED', name + ': the dump');
    has(r.verdict, 'If you can, grab the log again.', name + ': what to do');
    lacks(r.verdict, 'memory chip', name + ': nothing about the chip');
  }
  // and a file with nothing of the kind in it is still not a capture
  r = await openFile(s, 'f.txt', Buffer.from(banner + mounted, 'latin1'));
  has(await s.page.innerText('#fileNote'), 'f.txt does not look like a black-box capture', 'a log of a power-up and no more');
  await rules(s);
});

test('a capture slot that could not be read is not a chip that was not read: the gauge\'s warning about it changes nothing else', async () => {
  // The slot of the first capture fails all its tries, twice (the 48 transfers between are the other seven slots). The
  // black box is not touched by that: the log mounts, records, and the raw dump the gauge suggests for the captures runs.
  const boot = ['--boot-fail', '8:6', '--boot-fail', '48:6'];
  const said = simRun(['--image', image('hits'), '--no-debug'].concat(boot, ['key:e', 'pump:300', 'key:r', 'pump:20000']));
  has(said.toString('latin1'), 'FRAM: WARNING impact capture slot 0 could not be read at power-up', 'the gauge\'s warning');
  const s = await session(new ScriptedGauge({}), { fake: {} });
  let r = await openFile(s, 'slot.txt', said);
  eq(r.label, 'NO LOG', 'a raw dump under the warning, no status line');
  has(r.verdict, 'matches its checksum', 'the image is used');
  lacks(r.verdict, 'could not read its memory chip', 'not said of the chip');
  const before = simRun(['--image', image('hits'), '--no-debug', 'key:i', 'pump:300']);
  r = await openFile(s, 'slot2.txt', Buffer.concat([before, simRun(['--image', image('hits'), '--no-debug'].concat(boot, ['key:e', 'pump:300']))]));
  eq(r.label, 'NO LOG', 'the warning after a status line from an earlier power-up');
  await rules(s);
});

test('a log in the older record layout, formatted away by newer firmware: the page says that it is still on the chip, and how to get it', async () => {
  // The fixture is a chip of layout 4 with 61 records. This firmware formats it at its first power-up.
  const file = path.join(TMP, 'was4.bin');
  simRun(['--image', path.join(FIXTURES, 'legacy_image.bin'), '--save', file, '--no-debug', 'clock:10:00:00', 'alarm:10']);
  const s = await session(new SimGauge({ image: file }), { fake: {} });
  eq((await pageImage(s, file)).beneath, pythonImage(file).beneath, 'the page and tools/blackbox.py find the same');
  eq((await pageImage(s, image('twoDrives'))).beneath, null, 'nothing of the kind on another chip');
  await connect(s);
  await grab(s);
  const r = await result(s.page);
  eq(r.csv, 'verified', 'the new log');
  has(r.verdict, 'The chip also holds 50 records of a log in record layout 4, from before it was formatted for layout 5', 'the note');
  has(r.verdict, 'decode --layout 4 --leftovers old.csv', 'and how to get them');
  await rules(s);
});

test('a chip the gauge gave up on while it ran (present=0, mounted=1): not a gauge without a chip, and one power cycle from being read', async () => {
  // the real thing: the gauge mounts the chip, drives five seconds, and then nothing on the bus answers any more
  const s = await session(new SimGauge({ image: image('twoDrives'), steps: ['drive:5', 'fail:100000', 'drive:20'] }), { fake: {} });
  await connect(s);
  const st = await state(s.page);
  has(st.facts, 'Gauge found, but its memory chip (FRAM) has stopped answering', 'what the page says');
  has(st.facts, 'Switch the gauge off and on, then connect again: if the chip answers then, what was recorded before is still on it', 'and what to do');
  has(st.facts, 'the one from when the chip went quiet', 'and what it costs');
  lacks(st.facts, 'no working memory chip', 'not called a missing chip');
  has(st.status, 'Connected, but the gauge\'s memory chip has stopped answering. Switch the gauge off and on, then connect again.', 'status');
  eq(await s.page.isDisabled('#btnGrab'), true, 'Grab is disabled');
  eq(s.bridge.keys.map((k) => k.key).join(''), 'i', 'keys sent');
  await rules(s);
});

for (const [when, skip, tell] of [
  ['before the log is found', 100, async (s, r, st) => {
    eq(r.label, 'CHIP STOPPED ANSWERING', 'label');
    has(r.verdict, 'So there is no log in this capture. Switch the gauge off and on, then grab again', 'verdict');
    has(st.status, 'The gauge\'s memory chip has stopped answering. Switch the gauge off and on, then connect again.', 'status');
  }],
  ['in the middle of the log', 190, async (s, r, st) => {
    has(r.label, 'DAMAGED', 'label');
    has(r.verdict, 'The gauge\'s memory chip (FRAM) stopped answering during the grab', 'verdict');
    lacks(r.verdict, 'press Grab again', 'not the advice for a bad cable: the button is off, and no try can work');
    // the same capture opened later, and a terminal's log of the same thing: no "#HOST" line there says how it ended
    const again = await openFile(s, 'again.txt', (await saved(s, '.txt')).bytes);
    has(again.verdict, 'stopped answering during the grab', 'opened again');
    lacks(again.verdict, 'grab the log again', 'opened again: not the general advice');
    const typed = simRun(['--image', image('twoDrives'), '--no-debug', 'failafter:190:100000', 'key:i', 'pump:300'].concat(...Array(4).fill(['key:l', 'pump:3000'])));
    has(typed.toString('latin1'), 'giving up on the chip', 'the gauge\'s own words are in the log');
    const log = await openFile(s, 'typed.txt', typed);
    has(log.label, 'DAMAGED', 'a terminal\'s log: the label');
    has(log.verdict, 'The gauge\'s memory chip has stopped answering. Switch the gauge off and on', 'a terminal\'s log: what to do');
    lacks(log.verdict, 'If you can, grab the log again', 'a terminal\'s log: not the general advice');
    has(st.status, 'The gauge\'s memory chip has stopped answering. Switch the gauge off and on, then connect again.', 'status');
  }],
  ['in the chip image', 1500, async (s, r, st) => {
    eq(r.csv, 'verified', 'the log came first, and is whole');
    has(r.label, 'VERIFIED, WITH A WARNING', 'label');
    has(r.verdict, 'The gauge\'s memory chip (FRAM) stopped answering during the grab', 'verdict');
    has(st.status, 'The log is read and verified: save it below. The chip image is missing - the gauge\'s memory chip has stopped answering.', 'status');
    // the saved capture says the same when it is opened again
    const file = await saved(s, '.txt');
    has(file.bytes.toString('latin1'), '#HOST result=chip-gone', 'the capture\'s own note');
    const again = await openFile(s, 'again.txt', file.bytes);
    has(again.verdict, 'The gauge\'s memory chip (FRAM) stopped answering during the grab', 'opened again');
  }]
]) {
  test('the chip stops answering during a grab, ' + when + ': the page stops asking and says what the gauge needs', async () => {
    const s = await session(new SimGauge({ image: image('twoDrives'), steps: ['failafter:' + skip + ':100000'] }), { fake: {} });
    await connect(s);
    eq(await s.page.isDisabled('#btnGrab'), false, 'Grab is offered: the chip is in use');
    const took = await grab(s);
    const st = await state(s.page);
    await tell(s, await result(s.page), st);
    has(st.facts, 'its memory chip (FRAM) has stopped answering', 'the facts box is brought up to date');
    eq(await s.page.isDisabled('#btnGrab'), true, 'Grab is not offered again');
    ok(took < 20000, 'it did not go on asking a gauge that cannot answer (' + took + ' ms)');
    await rules(s);
  });
}

test('old firmware with no FRAM ("FRAM: not available"): reported, nothing grabbed', async () => {
  const s = await session(new ScriptedGauge({ answers: { i: 'FRAM: not available\r\n' } }), { fake: {} });
  await connect(s);
  const st = await state(s.page);
  eq(st.proto, 'old', 'dialect');
  has(st.facts, 'no working memory chip', 'what the page says');
  eq(await s.page.isDisabled('#btnGrab'), true, 'Grab is disabled');
  await rules(s);
});

test('history broken by a damaged record: INFO records > CSV rows is a warning that points at the chip image', async () => {
  // a gauge that counts 61 records but can only walk back over 12 of them
  const st = await stockGrab();
  const a = ref.analyse(st.csv.bytes);
  const payload = Buffer.from(a.header.join(',') + '\n' + a.rows.slice(-12).map((row) => row.join(',') + '\n').join(''), 'latin1');
  const hex = (n) => ('0000000' + n.toString(16).toUpperCase()).slice(-8);
  const info = '#BBX INFO proto=1 layout=5 recsize=44 capacity=2210 chip=131072 present=1 mounted=1 records=61 nextseq=900 nextidx=61 session=3 logging=0 rtc=12:00:00 uptime=7\n';
  const dump = 'log: scanning ring (send \'q\' to abort)...\r\nlog: 12 readable records, oldest first:\n#BBX CSV BEGIN rows=12\n' + payload.toString('latin1')
    + '#BBX CSV END rows=12 crc32=' + hex(ref.crc32(payload)) + ' status=ok\nlog: dump done\n';
  const image = Buffer.alloc(131072, 0xA5);
  let raw = 'raw: the whole chip as hex, 4096 lines (send \'q\' to abort)\n#BBX RAW BEGIN size=131072 line=32\n';
  for (let addr = 0; addr < image.length; addr += 32) {
    const bytes = image.subarray(addr, addr + 32);
    const crc = ref.crc16(Buffer.concat([Buffer.from([(addr >> 16) & 255, (addr >> 8) & 255, addr & 255]), bytes]));
    raw += ('0000' + addr.toString(16).toUpperCase()).slice(-5) + ':' + bytes.toString('hex').toUpperCase() + ':' + ('000' + crc.toString(16).toUpperCase()).slice(-4) + '\n';
  }
  raw += '#BBX RAW END lines=4096 crc32=' + hex(ref.crc32(image)) + ' status=ok\nraw: dump done\n';
  const s = await session(new ScriptedGauge({ answers: { i: info, l: dump, r: raw } }), { fake: {} });
  await connect(s);
  await grab(s);
  const r = await result(s.page);
  eq([r.level, r.csv, r.image, r.rows, r.label], ['warn', 'verified', 'verified', '12', 'VERIFIED, WITH A WARNING'], 'verdict');
  has(r.verdict, 'holds 61 records but only 12 can be read in order', 'the warning');
  has(r.verdict, 'tools/blackbox.py decode', 'where the rest is');
  sameBytes((await saved(s, '.bin')).bytes, image, 'saved .bin');
  await rules(s);
});

test('the END line is lost while the gauge keeps talking: noticed in seconds, asked again, verified', async () => {
  // The gauge's once-a-second status text does not stop when a dump goes wrong. Bytes arriving are not progress.
  const gauge = new SimGauge({ image: image('multi'), steps: ['clock:14:20:00'] });
  const lost = [];
  const tamper = (line, ctx) => {
    for (const kind of ['CSV', 'RAW']) {
      if (ctx.text.includes('#BBX ' + kind + ' END') && !lost.includes(kind)) { lost.push(kind); return null; }
    }
    return line;
  };
  const s = await session(gauge, { fake: {}, tamper });
  await connect(s);
  const took = await grab(s, 90000);
  eq(lost, ['CSV', 'RAW'], 'END lines lost in transit');
  ok(/\[\w+\]/.test(s.bridge.pageBytes().toString('latin1')), 'the gauge\'s status text was not running: this test proves nothing without it');
  const r = await result(s.page);
  eq([r.level, r.csv, r.image, r.logTries, r.imageTries], ['good', 'verified', 'verified', '2', '2'], 'verdict');
  ok(took < 45000, 'the grab took ' + took + ' ms: the page waited on a dump that was never going to end');
  eq(s.bridge.keyString().replace(/^i+/, 'i'), 'ilqlrqr', 'keys sent');
  await rules(s);
});

test('a key is lost on the way to the gauge: not waited on, sent again', async () => {
  const gauge = new SimGauge({ image: image('multi'), steps: ['clock:14:20:00'] });
  const seen = { l: 0, r: 0 };
  const s = await session(gauge, { fake: {}, dropKey: (key) => key in seen && ++seen[key] === 1 });
  await connect(s);
  const took = await grab(s, 90000);
  const r = await result(s.page);
  eq([r.level, r.csv, r.image, r.logTries, r.imageTries], ['good', 'verified', 'verified', '2', '2'], 'verdict');
  ok(took < 30000, 'the grab took ' + took + ' ms for two lost keys');
  eq(s.bridge.keys.filter((k) => k.lost).map((k) => k.key), ['l', 'r'], 'keys lost');
  await rules(s);
});

test('the last moments are where the engine last turned, not where the log ends', async () => {
  const gauge = new SimGauge({ image: image('stopped'), steps: ['clock:17:10:00'] });
  const s = await session(gauge, { fake: {} });
  await connect(s);
  await grab(s);
  const r = await result(s.page);
  eq([r.level, r.csv, r.image], ['good', 'verified', 'verified'], 'verdict');
  const a = ref.analyse((await saved(s, '.csv')).bytes);
  const rpm = a.col('rpm');
  let stop = -1;
  a.rows.forEach((row, i) => { if (+row[rpm] > 0) stop = i; });
  ok(stop > 30 && stop < a.rows.length - 20, 'the test log should end with a long stretch of engine-off records: ' + stop + ' of ' + a.rows.length);
  eq(a.sessions.length, 2, 'sessions in the test log');
  const last = await s.page.evaluate(() => ({
    title: document.getElementById('lastH').textContent, note: document.getElementById('lastNote').textContent,
    rows: Array.from(document.querySelectorAll('#lastWrap tr.rec')).map((tr) => ({ seq: tr.dataset.seq, bold: tr.classList.contains('last'), head: tr.cells[0].innerText.replace(/\s+/g, ' ') })),
    asides: Array.from(document.querySelectorAll('#lastWrap tr.brk')).map((tr) => tr.innerText)
  }));
  eq(last.title, 'The last moments with the engine turning', 'heading');
  eq(last.rows.map((x) => x.seq), a.rows.slice(stop + 1 - 25, stop + 4).map((row) => row[0]), 'records shown: 25 up to the engine\'s last turn and 3 after');
  const marked = last.rows.filter((x) => x.bold);
  eq(marked.map((x) => x.seq), [a.rows[stop][0]], 'the row that is marked');
  has(marked[0].head, 'engine last turning', 'its label');
  const rest = a.rows.length - (stop + 4), later = a.sessions[1].n;
  has(last.note, 'The engine last turns in #' + a.rows[stop][0] + ' at ' + a.rows[stop][2], 'the note says where');
  has(last.note, 'Then ' + rest + ' more records with the engine stopped: ' + (rest - later) + ' in the same session; ' + later + ' in 1 later session', 'the note accounts for the rest');
  has(last.asides.join(' | '), rest + ' more records with the engine stopped', 'the table says that it is not the end');
  // the newest session never has the engine turning, and its card says so... by its numbers
  const card = await s.page.evaluate(() => document.querySelector('#sessions article.session').dataset.records);
  eq(+card, later, 'the newest session is the bench power-up');
  await rules(s);
});

// What tools/blackbox.py makes of a chip image: the yardstick for the page's own reading of it.
function pythonImage(file) {
  const code = 'import sys, json; sys.path.insert(0, "tools"); import blackbox; i = blackbox.Image(open(sys.argv[1], "rb").read()); '
    + 'print(json.dumps({"seq": i.next_seq, "idx": i.next_idx, "session": i.ptr_session, "formats": i.format_count, "history": len(i.history), '
    + '"tail": i.tail.seq if i.tail else None, "doubt": i.doubt.seq if i.doubt else None, '
    + '"tailSecs": i.tail.secs if i.tail else None, "doubtSecs": i.doubt.secs if i.doubt else None, '
    + '"rows": [r.csv() for r in i.history], "older": [r.csv() for r in i.older], "unreadable": len(i.unreadable), "leftovers": len(i.leftovers), "beneath": i.beneath, '
    + '"tailWhy": i.tail_why, "doubtHow": i.doubt_how, "nextRow": (i.tail or i.doubt).csv() if (i.tail or i.doubt) else None}))';
  const done = require('child_process').spawnSync('python3', ['-c', code, file], { cwd: REPO, maxBuffer: 64 << 20 });
  if (done.status !== 0) throw new Failure('python: ' + done.stderr);
  return JSON.parse(done.stdout);
}
// The same of the page.
const pageImage = (s, file) => s.page.evaluate((b64) => {
  const k = window.blackbox.readImage(Uint8Array.from(atob(b64), (ch) => ch.charCodeAt(0)));
  const next = k && (k.tail || k.doubt);
  return k && { seq: k.ptr.seq, idx: k.ptr.idx, session: k.ptr.session, formats: k.formats, history: k.history.length,
    tail: k.tail ? k.tail.seq : null, doubt: k.doubt ? k.doubt.seq : null, tailSecs: k.tail ? k.tail.secs : null, doubtSecs: k.doubt ? k.doubt.secs : null,
    rows: k.history.map((r) => r.row), older: k.older.map((r) => r.row), unreadable: k.unreadable, leftovers: k.leftovers, beneath: k.beneath ? [k.beneath.layout, k.beneath.count] : null,
    tailWhy: k.tailWhy, doubtHow: k.doubtHow, nextRow: next ? next.row : null };
}, fs.readFileSync(file).toString('base64'));

// A chip image with one record made unreadable (a byte of it changed), as a failed cell or a bad write would.
function damaged(name, from, seq) {
  const file = path.join(TMP, name + '.bin');
  const bytes = Buffer.from(fs.readFileSync(image(from)));
  bytes[0x400 + (seq - 1) * 44 + 12] ^= 0x5A;          // record #seq sits in slot seq-1 while the ring has not gone round
  fs.writeFileSync(file, bytes);
  return file;
}

// A chip whose first 256 records hold every value the IMU's four bytes can take (the hardest hit: all 256 codes; the
// two averages: every signed byte, -128 "no data" in the first of them among them), each with its checksum made good.
function everyG(name, from) {
  const file = path.join(TMP, name + '.bin');
  const code = 'import sys, struct; sys.path.insert(0, "tools"); import blackbox\n'
    + 'b = bytearray(open(sys.argv[1], "rb").read())\n'
    + 'for k in range(256):\n'
    + '    at = blackbox.ADDR_LOG + k * 44\n'
    + '    struct.pack_into("<bbBB", b, at + 38, k - 128, 127 - k, k, 255 - k)\n'
    + '    struct.pack_into("<H", b, at + 42, blackbox.crc16(bytes(b[at:at + 42])))\n'
    + 'open(sys.argv[2], "wb").write(b)\n';
  const done = require('child_process').spawnSync('python3', ['-c', code, image(from), file], { cwd: REPO });
  if (done.status !== 0) throw new Failure('python: ' + done.stderr);
  return file;
}

// What the gauge prints when i, l and r are pressed on a chip: a terminal's log of it, with no "#HOST" lines.
function transcript(file, steps) {
  return simRun(['--image', file, '--no-debug'].concat(steps || [], ['key:i', 'pump:400', 'key:l', 'pump:9000', 'key:r', 'pump:25000']));
}
const hostLines = (stamp, gauge, host, gap, result) => Buffer.from('#HOST tool=test version=0\n#HOST grabbed=' + stamp + ' transport=serial\n'
  + '#HOST gauge_clock=' + gauge + ' host_clock=' + host + ' gauge_minus_host_s=' + gap + '\n#HOST result=' + result + ' log_tries=1 image_tries=1\n', 'latin1');
// What tools/blackbox.py parse writes as the .csv of a capture.
function pythonCsv(name, bytes) {
  const file = path.join(TMP, name + '.txt'), out = path.join(TMP, name + '-out');
  fs.writeFileSync(file, bytes);
  const done = require('child_process').spawnSync('python3', [path.join(REPO, 'tools', 'blackbox.py'), 'parse', file, '-o', out], { cwd: REPO });
  if (done.status !== 0) throw new Failure('tools/blackbox.py parse: ' + done.stderr + done.stdout);
  return { csv: fs.readFileSync(path.join(out, name + '.csv')), said: done.stdout.toString() };
}
const lastRows = (page) => page.evaluate(() => ({
  title: document.getElementById('lastH').textContent, note: document.getElementById('lastNote').textContent,
  rows: Array.from(document.querySelectorAll('#lastWrap tr.rec')).map((tr) => ({ seq: tr.dataset.seq, src: tr.dataset.src, bold: tr.classList.contains('last'), head: tr.cells[0].innerText.replace(/\s+/g, ' ') })),
  asides: Array.from(document.querySelectorAll('#lastWrap tr.brk')).map((tr) => tr.innerText)
}));

// The impact captures of a chip as tools/blackbox.py reads them: each one's three lines, and the waveform CSV.
function pythonImpacts(file) {
  const code = 'import sys, json; sys.path.insert(0, "tools"); import blackbox; i = blackbox.Image(open(sys.argv[1], "rb").read()); '
    + 'print(json.dumps({"ids": [c.id for c in i.captures], "slots": [c.slot for c in i.captures], "lines": [c.summary() for c in i.captures], "csv": i.impacts_csv()}))';
  const done = require('child_process').spawnSync('python3', ['-c', code, file], { cwd: REPO, maxBuffer: 64 << 20 });
  if (done.status !== 0) throw new Failure('python: ' + done.stderr);
  return JSON.parse(done.stdout);
}
// The same of the page.
const pageImpacts = (s, file) => s.page.evaluate((b64) => {
  const bytes = Uint8Array.from(atob(b64), (ch) => ch.charCodeAt(0)), B = window.blackbox, caps = B.readImpacts(bytes);
  return { ids: caps.map((c) => c.id), slots: caps.map((c) => c.slot), lines: caps.map((c) => B.impactLines(c, '')), csv: B.impactsCsv(bytes, caps) };
}, fs.readFileSync(file).toString('base64'));

// A chip whose capture slots hold what no gauge would write, each header with its checksum made good: every byte
// value in every place a frame can be, header copies that differ, numbers at the ends of their ranges, geometries
// that make no sense, values that fall exactly between two printed decimals.
function oddHits(name, from) {
  const file = path.join(TMP, name + '.bin');
  const code = [
    'import sys, struct; sys.path.insert(0, "tools"); import blackbox',
    'b = bytearray(open(sys.argv[1], "rb").read())',
    'x = 12345',
    'for at in range(blackbox.ADDR_EVENTS, blackbox.CHIP_SIZE):',
    '    x = (x * 1103515245 + 12345) & 0x7FFFFFFF',
    '    b[at] = (x >> 16) & 0xFF',
    'def head(slot, copy, sound=True, **kw):',
    '    f = dict(magic=0xE30E, state=2, rev=1, id=1, log_seq=7, session=3, hh=10, mm=0, ss=59, blocks_written=100, blocks_total=100, pre_blocks=20,',
    '             trigger_frame=5, rate=960, decim=4, block_frames=12, flags=3, tps=80, rpm=4500, full_scale=320, trig100=600, peak100=1331,',
    '             peak_lon100=50, peak_lat100=-25, peak_vert100=1330, peak_frame=250, over_ms=9, dv_lon100=1, dv_lat100=0, dv_vert100=114, air_ms=0,',
    '             pad=bytes(10), crc=0)',
    '    f.update(kw)',
    '    at = blackbox.ADDR_EVENTS + slot * 4096 + copy * 64',
    '    struct.pack_into(blackbox.EVENT_FMT, b, at, *[f[n] for n in blackbox.EVENT_FIELDS])',
    '    struct.pack_into("<H", b, at + 62, blackbox.crc16(bytes(b[at:at + 62])) ^ (0 if sound else 0x0100))',
    'head(0, 0, id=7, rev=9)',                                  // the same capture twice: the later rewrite counts
    'head(0, 1, id=7, rev=7, state=1, blocks_written=40)',
    'head(1, 0, id=50)',                                        // two captures in one slot: the newer one counts
    'head(1, 1, id=51, rev=0, state=1, hh=255, flags=15, blocks_written=255, rate=0, decim=0, full_scale=0, trig100=625, peak100=65535,',
    '     peak_lon100=-32768, peak_lat100=32767, peak_vert100=-1, dv_lon100=-32768, dv_lat100=32767, dv_vert100=-5, air_ms=65535, over_ms=65535,',
    '     rpm=65535, tps=255, session=255, log_seq=4294967295)',
    'head(2, 0, id=3, block_frames=13); head(2, 1, id=3, block_frames=13)',      // more frames than a block holds: no rows
    'head(3, 0, id=4, block_frames=0, flags=0); head(3, 1, id=9, sound=False)',   // one copy damaged
    'head(4, 0, id=8, sound=False)',
    'head(4, 1, id=5, block_frames=5, rate=1000, decim=3, full_scale=100, pre_blocks=2, trigger_frame=3, trig100=1225, blocks_written=101, peak100=12)',
    'head(5, 0, id=7, full_scale=16, rate=833, decim=7, blocks_written=10, hh=9, mm=5, ss=3); head(5, 1, id=6)',   // a number another slot has too
    'head(6, 0, magic=0xE30F); head(6, 1, magic=0x0EE3)',       // not a capture
    'head(7, 0, id=0); head(7, 1, id=0)',                       // nor this
    'open(sys.argv[2], "wb").write(b)'
  ].join('\n') + '\n';
  const done = require('child_process').spawnSync('python3', ['-c', code, image(from), file], { cwd: REPO });
  if (done.status !== 0) throw new Failure('python: ' + done.stderr);
  return file;
}

test('impact captures: the page reads them from the chip image as tools/blackbox.py does, to the character', async () => {
  const s = await session(null, {});
  for (const name of ['hits', 'imu', 'multi']) {
    const py = pythonImpacts(image(name)), js = await pageImpacts(s, image(name));
    eq(js, py, name + ': the page against tools/blackbox.py');
    eq(py.ids, { hits: [1, 2, 3], imu: [1], multi: [] }[name], name + ': the captures on the chip');
  }
  const hits = pythonImpacts(image('hits'));
  eq(hits.csv.split('\n').filter((ln) => /^\d/.test(ln)).length, (200 + +/(\d+)\/100 blocks/.exec(hits.lines[2][0])[1]) * 12, 'rows: twelve frames a block');
  has(hits.lines[2][0], 'INCOMPLETE (power lost while recording?)', 'the capture the power cut short');
  // what no gauge would write
  const odd = oddHits('oddHits', 'hits'), py = pythonImpacts(odd), js = await pageImpacts(s, odd);
  eq([py.ids, py.slots], [[7, 51, 3, 4, 5, 7], [0, 1, 2, 3, 4, 5]], 'odd chip: which header copy counts, and what is no capture');
  eq(js.lines, py.lines, 'odd chip: the lines, the page against tools/blackbox.py');
  ok(js.csv === py.csv, 'odd chip: the waveform CSV, the page against tools/blackbox.py (' + js.csv.length + ' and ' + py.csv.length + ' characters)');
  has(py.lines[1][0], 'impact 51 (slot 1): INCOMPLETE (power lost while recording?), 255/100 blocks, session 255 at --:--:--, black-box seq 4294967295', 'odd chip: the ends of the ranges');
  has(py.lines[1][1], 'peak 655.35 g (lon -327.68, lat +327.67, vert -0.01), dv lon -327.68 lat +327.67 vert -0.05 m/s, 65535 ms over 6.2 g, air 65535 ms', 'odd chip: 6.25 prints as C prints it');
  has(py.lines[1][2], 'rpm 65535, tps 255%, flags: level-set SAMPLES-LOST SENSOR-CLIPPED', 'odd chip: every flag');
  has(py.lines[3][2], 'flags: NOT-level-set trim-unsettled', 'odd chip: no flag');
  has(py.lines[4][1], ' ms over 12.2 g', 'odd chip: 12.25 prints as C prints it');
  const rowsOf = (id) => py.csv.split('\n').filter((ln) => ln.startsWith(id + ','));
  eq([rowsOf(51).length, rowsOf(3).length, rowsOf(4).length, rowsOf(5).length, rowsOf(7).length], [101 * 12, 0, 0, 101 * 5, 100 * 12 + 10 * 12], 'odd chip: rows of each capture');
  ok(rowsOf(51).some((ln) => /^51,-0\.0,/.test(ln)) && rowsOf(51).some((ln) => /,-0\.00,/.test(ln)), 'odd chip: a full scale of nothing prints the sign it has, as C does');
  // a chip of the layout before the captures, and ones with no readable header
  const junk = await s.page.evaluate(() => [new Uint8Array(131072), new Uint8Array(1000), new Uint8Array(131072).fill(255)].map((b) => window.blackbox.readImpacts(b).length));
  eq(junk, [0, 0, 0], 'no readable header: no captures');
  eq(s.errors, [], 'script errors');
});

test('impact captures on the page: listed newest first with the gauge\'s own words, drawn, and saved as a CSV', async () => {
  const s = await session(null, {});
  const cap = Buffer.concat([hostLines('2026-12-24T14:35:02+01:00', '10:00:25', '10:00:25', '+0', 'ok'), transcript(image('hits'))]);
  const r = await openFile(s, 'hits.txt', cap);
  eq([r.level, r.csv, r.image, r.impacts], ['good', 'verified', 'verified', '3'], 'verdict');
  eq(r.saves, ['all', '.txt', '.csv', '.bin', '-impacts.csv'], 'what can be saved');
  has(r.saveText, 'Save all 4 files', 'the button for all of them');
  const bin = await saved(s, '.bin'), waves = await saved(s, '-impacts.csv');
  ok(/^blackbox-\d{8}-\d{6}-impacts\.csv$/.test(waves.name), 'the file name: ' + waves.name);
  const file = path.join(TMP, 'hits-page.bin');
  fs.writeFileSync(file, bin.bytes);
  const py = pythonImpacts(file);
  ok(waves.bytes.toString('latin1') === py.csv, 'the saved waveforms against tools/blackbox.py on the saved chip image');
  const seen = () => s.page.evaluate(() => ({
    hidden: document.getElementById('impactSec').hidden, note: document.getElementById('impactNote').textContent,
    list: Array.from(document.querySelectorAll('#impacts details.impact')).map((d) => ({
      id: d.dataset.impact, complete: d.dataset.complete, open: d.open, title: d.querySelector('summary').textContent, lines: d.querySelector('pre.raw').textContent.split('\n'),
      panels: Array.from(d.querySelectorAll('figure.panel')).map((f) => f.dataset.wave), paths: d.querySelectorAll('figure.panel svg path.ln').length,
      label: (d.querySelector('figure.panel svg') || { getAttribute: () => '' }).getAttribute('aria-label'), zoom: (d.querySelector('button') || {}).textContent || '' }))
  }));
  let v = await seen();
  eq([v.hidden, v.list.map((x) => x.id), v.list.map((x) => x.open), v.list.map((x) => x.complete)], [false, ['3', '2', '1'], [true, false, false], ['0', '1', '1']], 'three captures, newest first, the newest open');
  has(v.note, '3 captures on the chip, newest first', 'the note');
  eq(v.list.map((x) => x.lines), [py.lines[2], py.lines[1], py.lines[0]], 'each in the gauge\'s own three lines');
  ok(/^Impact #3: 56\.0 g, session 1 at 10:00:\d\d - INCOMPLETE$/.test(v.list[0].title) && /^Impact #2: 29\.0 g, session 1 at 10:00:\d\d$/.test(v.list[1].title), 'titles: ' + v.list.map((x) => x.title).join(' | '));
  eq([v.list[0].panels, v.list[0].paths, v.list[1].panels], [['Vertical', 'Longitudinal', 'Lateral', 'Roll and pitch'], 5, []], 'the open one is drawn: three axes, then roll and pitch');
  has(v.list[0].label, 'Vertical, g, from -1042 to ', 'the whole capture, from a second before the trigger');
  // the half second around the hit, and back
  await s.page.click('#impacts details.impact[data-impact="3"] button');
  v = await seen();
  has(v.list[0].label, 'Vertical, g, from -100 to 400 ms around the trigger', 'zoomed');
  eq(v.list[0].zoom, 'Show the whole capture', 'the button says what it does next');
  await s.page.click('#impacts details.impact[data-impact="3"] button');
  // another one opened: drawn then
  await s.page.click('#impacts details.impact[data-impact="1"] summary');
  await s.page.waitForFunction(() => document.querySelectorAll('#impacts details.impact[data-impact="1"] figure.panel').length === 4, null, { timeout: 5000 });
  v = await seen();
  has(v.list[2].label, 'from -1042 to 3954 ms around the trigger', 'a whole capture: one second before to four after');
  has(v.list[2].label, ' to 13.', 'its vertical peak is on the chart');
  const wide = await s.page.evaluate(() => Array.from(document.querySelectorAll('#impacts figure.panel svg')).every((g) => g.getBoundingClientRect().right <= document.documentElement.clientWidth + 1));
  ok(wide, 'no chart runs off the side');
  // a log with no captures, and a chip of the layout before them: the section is not there
  const none = Buffer.concat([hostLines('2026-12-24T14:35:02+01:00', '10:00:25', '10:00:25', '+0', 'ok'), transcript(image('multi'))]);
  const r2 = await openFile(s, 'none.txt', none);
  eq([r2.impacts, r2.saves, (await seen()).hidden], ['0', ['all', '.txt', '.csv', '.bin'], true], 'no captures: no section, no file');
  const r3 = await openFile(s, 'v4.txt', require('zlib').gunzipSync(fs.readFileSync(path.join(FIXTURES, 'v4_capture.txt.gz'))));
  eq([r3.impacts, (await seen()).hidden], ['0', true], 'a chip from before the captures');
  eq(s.errors, [], 'script errors');
});

test('the chip image: the page reads it as tools/blackbox.py does - every row, the record in the next slot, and why', async () => {
  const s = await session(null, {});
  const want = { multi: [null, null], wrapped: [null, null], blank: [null, null], torn: ['tail', null], tornFormatted: ['tail', null], formatted: [null, null],
    oneThenFormat: [null, 'doubt'], doubt: [null, 'doubt'], doubtAlone: [null, 'doubt'], saturday: ['tail', null], twoFormats: [null, null], events: [null, null], lost: [null, null], night: [null, null], unset: [null, null], imu: [null, null] };
  for (const name of Object.keys(want)) {
    const file = image(name), py = pythonImage(file), js = await pageImage(s, file);
    eq(js, py, name + ': the page against tools/blackbox.py');
    eq([js.tail !== null ? 'tail' : null, js.doubt !== null ? 'doubt' : null], want[name], name + ': what is in the next slot');
  }
  const ev = pythonImage(image('events')).rows.map((row) => row.split(',')[23]).filter((x) => x);
  eq(new Set(ev.map((x) => x.split(':').slice(0, 2).join(':'))).size, 27, 'the events chip names every output of both boxes (STRT twice)');
  // a record damaged in the middle: the gauge's walk stops there, the numbering does not
  const hurt = damaged('hurt', 'twoDrives', 31), py = pythonImage(hurt), js = await pageImage(s, hurt);
  eq(js, py, 'damaged record: the page against tools/blackbox.py');
  eq([js.older.length, js.unreadable], [30, 1], 'damaged record: what lies behind it');
  // the IMU's cells: a chip with real ones, and one with every value their bytes can take
  const g = pythonImage(image('imu')).rows.map((row) => row.split(',').slice(26, 30).join(','));
  ok(g.includes('0.50,-0.24,1.1,') && g.includes(',,,1') && g.some((x) => /^0\.50,-0\.24,1[23]\.\d,1$/.test(x)), 'the imu chip has g cells and an impact: ' + g.join(' | '));
  const all = everyG('everyG', 'multi'), pyAll = pythonImage(all), jsAll = await pageImage(s, all);
  ok(pyAll.rows.length >= 256, 'the chip with every g value holds 256 records and more: ' + pyAll.rows.length);
  eq(jsAll, pyAll, 'every g value: the page against tools/blackbox.py');
  eq(pyAll.rows.slice(0, 3).concat(pyAll.rows.slice(254, 256)).map((row) => row.split(',').slice(26, 30).join(',')),
    [',,,255', '-2.54,2.52,0.0,254', '-2.52,2.50,0.0,253', '2.52,-2.54,317.5,1', '2.54,-2.56,320.0,'], 'what those cells read');
  // every pointer position of a damaged or foreign chip is tools/blackbox.py's business, not the page's
  const junk = await s.page.evaluate(() => [window.blackbox.readImage(new Uint8Array(131072)), window.blackbox.readImage(new Uint8Array(1000)), window.blackbox.readImage(new Uint8Array(131072).fill(255))]);
  eq(junk, [null, null, null], 'a chip with no readable header');
  eq(s.errors, [], 'script errors');
});

test('power lost as a record was written: the page reads that record from the chip image and shows it as the last one', async () => {
  const gauge = new SimGauge({ image: image('torn'), steps: ['clock:12:30:00'] });
  const s = await session(gauge, { fake: {} });
  await connect(s);
  await grab(s);
  const r = await result(s.page);
  const py = pythonImage(image('torn'));
  eq([r.level, r.csv, r.image, r.label], ['warn', 'verified', 'verified', 'VERIFIED, WITH A WARNING'], 'verdict');
  eq([r.beyond, +r.dumpRows, +r.rows, r.apart], ['tail:' + py.tail, py.history, py.history + 1, '0'], 'the record the gauge\'s own log does not show');
  has(r.verdict, 'Read ' + py.history + ' records. The log matches the gauge\'s checksum', 'the gauge\'s own log is counted by itself');
  has(r.verdict, 'one record more than the log the gauge printed: #' + py.tail + ' at 12:00:', 'said in words');
  has(r.verdict, 'It is taken for this log\'s because ' + py.tailWhy, 'and on what evidence');
  has(r.tiles, py.history + ' from the gauge\'s log, 1 from the chip image', 'the tile counts both');
  const last = await lastRows(s.page), end = last.rows[last.rows.length - 1];
  eq([end.seq, end.src], [String(py.tail), 'tail'], 'the last-moments table ends with it');
  has(end.head, 'written as the power went (from the chip image)', 'and says where it is from');
  has(last.note, 'were read from the chip image', 'the note under the table too');
  // the files: the capture as it came, and a .csv with that record in it - the very one tools/blackbox.py writes
  const txt = await saved(s, '.txt'), csv = await saved(s, '.csv');
  const ours = pythonCsv('torn-capture', txt.bytes);
  sameBytes(csv.bytes, ours.csv, 'the saved .csv against tools/blackbox.py parse');
  eq(csv.bytes.toString('latin1').trimEnd().split('\n').pop(), py.nextRow, 'its last row is the record from the image');
  has(await s.page.evaluate(() => document.getElementById('saveNote').textContent), '1 record read from the chip image', 'the page says what the .csv holds');
  const again = await openFile(s, txt.name, txt.bytes);
  eq([again.beyond, +again.rows], ['tail:' + py.tail, py.history + 1], 'the capture, reopened');
  await rules(s);

  // after a format the same slot holds the old log's record of that number: that is NOT one more record
  const g2 = new SimGauge({ image: image('formatted'), steps: ['clock:12:30:00'] });
  const s2 = await session(g2, { fake: {} });
  await connect(s2);
  await grab(s2);
  const r2 = await result(s2.page);
  eq([r2.level, r2.csv, r2.image, r2.beyond, r2.apart], ['good', 'verified', 'verified', '', '0'], 'a formatted chip, switched off normally');
  await rules(s2);

  // and where the chip cannot say, the page does not pretend: the record is described, not put in the log
  const s3 = await session(null, {});
  for (const name of ['doubt', 'doubtAlone']) {
    const d = await openFile(s3, name + '.txt', transcript(image(name)));
    const pd = pythonImage(image(name));
    eq([d.level, d.csv, d.image, d.beyond, +d.rows, +d.dumpRows], ['warn', 'verified', 'verified', 'doubt:' + pd.doubt, pd.history, pd.history], name + ': a record that may or may not be the last one');
    has(d.verdict, 'the chip does not say which (' + pd.doubtHow + '), so it is not in the log below', name + ': said in words, with the reason');
    has(d.verdict, 'Its readings: ', name + ': and its readings are given');
    const tbl = await lastRows(s3.page);
    eq(tbl.rows[tbl.rows.length - 1].seq, String(pd.history), name + ': the table ends with the last record the gauge counted');
    sameBytes((await saved(s3, '.csv')).bytes, pythonCsv(name + '-capture', transcript(image(name))).csv, name + ': the saved .csv against tools/blackbox.py parse');
  }
  eq(s3.errors, [], 'script errors');
});

test('two grabs in one file: each is read with its own status and host lines; an older dump is never passed off as the newest', async () => {
  const s = await session(null, {});
  const A = transcript(image('monday'), ['clock:12:01:00']), B = transcript(image('saturday'), ['clock:15:05:00']);
  const hostA = hostLines('2026-12-21T12:01:00+00:00', '12:00:40', '12:01:00', '-20', 'unplugged');
  const hostB = hostLines('2026-12-26T15:05:00+00:00', '15:02:10', '15:05:00', '-170', 'ok');
  const pyA = pythonImage(image('monday')), pyB = pythonImage(image('saturday'));
  eq([pyA.history, pyA.tail, pyB.tail], [22, null, pyB.history + 1], 'the two chips');
  const text = B.toString('latin1'), csvAt = text.indexOf('#BBX CSV BEGIN'), rawAt = text.indexOf('#BBX RAW BEGIN');
  const flipped = Buffer.from(B);
  flipped[text.indexOf(',', csvAt + 400) + 1] ^= 0x01;                       // one digit of a row of B's log

  // both whole: the newer one is shown, with ITS date, clock and result - not those of the first lines in the file
  let r = await openFile(s, 'both.txt', Buffer.concat([hostA, A, hostB, B]));
  eq([r.level, r.csv, r.image, +r.dumpRows, +r.rows, r.beyond, r.result, r.name], ['warn', 'verified', 'verified', pyB.history, pyB.history + 1, 'tail:' + pyB.tail, 'ok', 'blackbox-20261226-150500'], 'both whole');
  lacks(r.verdict, 'NOTE:', 'nothing is stale');
  lacks(r.verdict, 'unplugged', 'the first capture\'s result is not this one\'s');
  has(r.tiles, 'gauge 15:02:10, device 15:05:00', 'the clock comparison is the second capture\'s');
  has(r.tiles, '2 min 50 s behind', 'and so is the offset');

  // the newer grab failed (a damaged row, the image cut off): Monday's is shown - and the page says so, loudly
  r = await openFile(s, 'newer-bad.txt', Buffer.concat([hostA, A, hostB, flipped.subarray(0, rawAt + 60000)]));
  eq([r.level, r.label, r.csv, r.image, +r.rows, r.name], ['warn', 'VERIFIED, WITH A WARNING', 'verified', 'verified', 22, 'blackbox-20261221-120100'], 'newer grab failed');
  has(r.verdict, 'NOTE: this file holds a later log dump that did not come through (the checksum does not match', 'the log dump on screen is not the last');
  has(r.verdict, 'What is shown here is dump 1 of 2', 'which one it is');
  has(r.verdict, 'NOTE: this file holds a later chip image dump that did not come through', 'the image neither');
  has(r.verdict, 'The gauge was unplugged', 'and the result shown is the first capture\'s own');

  // the newer log is damaged but its chip image is whole: Monday's log, plus what the image has - Saturday's drive
  r = await openFile(s, 'newer-image.txt', Buffer.concat([hostA, A, hostB, flipped]));
  eq([r.level, r.csv, r.image, +r.dumpRows, +r.rows, r.beyond, +r.newer, r.apart], ['warn', 'verified', 'verified', 22, pyB.history + 1, 'tail:' + pyB.tail, pyB.history - 22, '0'], 'newer log failed, newer image whole');
  has(r.verdict, 'NOTE: this file holds a later log dump that did not come through', 'says the log dump is an older one');
  has(r.verdict, 'The chip image was dumped after the log and holds ' + (pyB.history - 22) + ' more records', 'and where the rest comes from');
  lacks(r.verdict, 'While this was being read', 'a whole drive is not "recorded while this was being read"');
  const last = await lastRows(s.page);
  eq(last.rows[last.rows.length - 1].seq, String(pyB.tail), 'the last moments are Saturday\'s, not Monday\'s');
  sameBytes((await saved(s, '.csv')).bytes, pythonCsv('newer-image', Buffer.concat([hostA, A, hostB, flipped])).csv, 'the saved .csv against tools/blackbox.py parse');

  // the log of one chip and the image of another: not the same log, and nothing is made of the image
  const C = transcript(image('other')).toString('latin1');
  r = await openFile(s, 'two-gauges.txt', Buffer.concat([A.subarray(0, A.toString('latin1').indexOf('raw: the whole chip')), Buffer.from(C.slice(C.indexOf('raw: the whole chip')), 'latin1')]));
  eq([r.level, r.csv, r.image, +r.rows, r.beyond, +r.newer, r.apart], ['warn', 'verified', 'verified', 22, '', 0, '1'], 'two gauges in one file');
  has(r.verdict, 'is not the same log as the log shown here (they disagree about 22 records, #1 the first)', 'said, with the reason');
  lacks(r.verdict, 'one record more', 'no last record is claimed');
  eq(s.errors, [], 'script errors');
});

test('a damaged record in the middle of the log: the gauge prints what comes after it, the page reads the rest from the chip image', async () => {
  const s = await session(null, {});
  const hurt = damaged('hurt', 'twoDrives', 31), py = pythonImage(hurt);
  const K = transcript(hurt, ['clock:15:05:00']), A = transcript(image('monday'), ['clock:12:01:00']);
  eq([py.older.length, py.unreadable, py.tail], [30, 1, null], 'the chip');
  for (const [name, bytes] of [['K.txt', K], ['A-then-K.txt', Buffer.concat([A, K])]]) {
    const r = await openFile(s, name, bytes);
    eq([r.level, r.csv, r.image, +r.dumpRows, +r.rows, +r.older], ['warn', 'verified', 'verified', py.history, py.history + 30, 30], name + ': verdict');
    has(r.verdict, 'A damaged record breaks the gauge\'s own log: it could print only what comes after the damage (' + py.history + ' records). The 30 records before it (#1 at 12:00:01 to #30 at 15:00:', name + ': said in words');
    has(r.verdict, '1 record cannot be read at all', name + ': and what is lost');
    has(r.tiles, py.history + ' from the gauge\'s log, 30 from the chip image', name + ': the tile');
    sameBytes((await saved(s, '.csv')).bytes, pythonCsv('hurt-' + name.replace('.txt', ''), bytes).csv, name + ': the saved .csv against tools/blackbox.py parse');
  }
  eq(await s.page.evaluate(() => { document.getElementById('tableBox').open = true; document.getElementById('tableBox').dispatchEvent(new Event('toggle')); return true; }), true, 'open the table');
  await s.page.waitForSelector('#fullTable tr.fromimg', { timeout: 5000 });
  eq(await s.page.evaluate(() => document.querySelectorAll('#fullTable tr.fromimg').length), 30, 'rows from the image are marked in the table');
  eq(s.errors, [], 'script errors');
});

test('the engine computer drops off the bus: readings that are only repeats are not called a turning engine', async () => {
  const gauge = new SimGauge({ image: image('lost'), steps: ['clock:14:30:00'] });
  const s = await session(gauge, { fake: {} });
  await connect(s);
  await grab(s);
  const r = await result(s.page);
  eq([r.level, r.csv, r.image], ['good', 'verified', 'verified'], 'verdict');
  const a = ref.analyse((await saved(s, '.csv')).bytes);
  const rpm = a.col('rpm'), names = a.col('alarms');
  const firstBlind = a.rows.findIndex((row) => row[names].split('+').includes('NO CAN'));
  ok(firstBlind > 2 && +a.rows[a.rows.length - 1][rpm] > 0, 'the test log should end with NO CAN and a frozen rpm: ' + firstBlind);
  eq(a.rows[firstBlind - 1][rpm], a.rows[firstBlind][rpm], 'the record before NO CAN already repeats the last reading');
  let live = firstBlind - 1;
  while (live > 0 && a.rows[live - 1].slice(4, 14).join() === a.rows[firstBlind].slice(4, 14).join()) live--;      // the first record to show those values
  const last = await lastRows(s.page);
  eq(last.title, 'The last moments with the engine turning', 'heading');
  const marked = last.rows.filter((x) => x.bold);
  eq(marked.map((x) => x.seq), [a.rows[live][0]], 'the row that is marked');
  has(marked[0].head, 'engine last known to be turning', 'its label');
  has(last.rows.find((x) => x.seq === a.rows[live + 1][0]).head, 'repeats the last rpm received (NO CAN follows)', 'the repeat is called a repeat');
  has(last.note, 'The last record that shows the engine turning is #' + a.rows[live][0] + ' at ' + a.rows[live][2] + '. After it the rpm does not move: '
    + (a.rows.length - 1 - live) + ' records, to #' + a.rows[a.rows.length - 1][0] + ' at ' + a.rows[a.rows.length - 1][2] + ', repeat it to the digit, with NO CAN showing from #'
    + a.rows[firstBlind][0] + ' (the alarm takes 3 s to come up).', 'the note says where, and what is seen after it');
  has(last.note, 'so those records do not show a turning engine, and the log does not say when the engine stopped.', 'and why nothing more is known');
  eq(last.asides.filter((t) => /more record/.test(t)).map((t) => /with the engine stopped|NO CAN/.test(t)), [false], 'the records after it are not called anything they may not be');
  lacks(last.note, 'stops with the engine turning', 'a frozen rpm is not a turning engine');
  lacks(last.note, 'with the engine stopped', 'nor a stopped one');
  // tools/blackbox.py says the same of the saved capture
  const file = path.join(TMP, 'lost-capture.txt');
  fs.writeFileSync(file, (await saved(s, '.txt')).bytes);
  const show = require('child_process').spawnSync('python3', [path.join(REPO, 'tools', 'blackbox.py'), 'show', file], { cwd: REPO });
  has(show.stdout.toString(), 'The last record that shows the engine turning is #' + a.rows[live][0] + ' at ' + a.rows[live][2], 'tools/blackbox.py show');
  await rules(s);
});

// What tools/blackbox.py show says of a capture: how many power-ups, and its closing words up to where it turns to
// the table - in the page's spelling ("3 records", no session number after a record).
function pythonShow(name, bytes) {
  const file = path.join(TMP, name + '.txt');
  fs.writeFileSync(file, bytes);
  const done = require('child_process').spawnSync('python3', [path.join(REPO, 'tools', 'blackbox.py'), 'show', file], { cwd: REPO, maxBuffer: 64 << 20 });
  if (done.status !== 0) throw new Failure('tools/blackbox.py show: ' + done.stderr + done.stdout);
  const out = done.stdout.toString(), lines = out.split('\n');
  const head = lines.find((line) => /^\d+ records, #/.test(line)) || '';
  const closing = lines.filter((line) => /^(The (log|engine|last record|records of)|No record in) /.test(line)).pop() || '';
  const words = closing.replace(/ (The last \d+ record\(s\):|The \d+ record\(s\) up to there.*|Its last \d+ record\(s\):)$/, '')
    .replace(/, session \d+/g, '').replace(/ \(#\d+[^)]*\)\./, '.').replace(/\b1 record\(s\)/g, '1 record').replace(/record\(s\)/g, 'records');
  return { out, sessions: +(/ in (\d+) session\(s\)/.exec(head) || [0, 0])[1], words, moving: (out.match(/NO CAN with engine readings moving in (\d+) record/g) || []).length };
}
const pageWords = (note) => note.replace(/ (The final \d+ records? before it stops.*|The \d+ records? up to there.*|Its final \d+ records?,.*)$/, '')
  .replace(/\b1 record, to (#\S+( at [\d:]+)?), repeats it/, '1 record, to $1, repeat it').replace(': the gauge was powered with an alarm showing.', '.');

test('where the engine last turned: the page and tools/blackbox.py show say the same, word for word', async () => {
  const s = await session(null, {});
  const said = {};
  for (const name of ['multi', 'stopped', 'lost', 'back', 'endRepeats', 'endRepeatsThenDump', 'noDash', 'noDashThenLost', 'night', 'monday', 'saturday', 'holeAfterFormat', 'holeLost', 'unset']) {
    const bytes = transcript(image(name), ['clock:17:00:00']);
    const r = await openFile(s, name + '.txt', bytes), last = await lastRows(s.page), py = pythonShow('words-' + name, bytes);
    ok(py.words.length > 20, name + ': no closing words found in what tools/blackbox.py show printed: ' + py.out.slice(-300));
    eq(pageWords(last.note), py.words, name + ': the closing words');
    eq(+r.sessions, py.sessions, name + ': how many power-ups');
    eq(await s.page.evaluate(() => document.querySelectorAll('#sessions p[data-moving]').length), py.moving, name + ': sessions with NO CAN over a live rpm');
    said[name] = last;
  }
  // ... and they say the right thing. One message missing: NO CAN is up, the rpm moves, the engine turns.
  has(said.noDash.note, 'The log stops with the engine turning.', 'NO CAN with a live rpm');
  lacks(said.noDash.note, 'does not move', 'NO CAN with a live rpm is not a frozen one');
  eq(said.noDash.title, 'The last moments', 'NO CAN with a live rpm: heading');
  has(await (async () => { await openFile(s, 'noDash.txt', transcript(image('noDash'), ['clock:17:00:00'])); return s.page.evaluate(() => document.getElementById('sessions').innerText); })(),
    'NO CAN with engine readings moving in 149 records: the engine computer was talking there', 'the session card says what NO CAN meant there');
  // the whole computer goes quiet after that: now the rpm does stand still
  has(said.noDashThenLost.note, 'After it the rpm does not move: 10 records, to #40 at 14:01:19', 'one message missing, then all of them');
  has(said.noDashThenLost.note, 'repeat it to the digit, with NO CAN showing. That is what', 'NO CAN was up already: no "from #"');
  // the computer comes back, engine stopped: the readings are live again, and the page says from where
  has(said.back.note, 'so those records do not show a turning engine. In #16 at 14:00:31 the rpm is live again and reads 0: the engine stopped somewhere in between, and the log does not say when.', 'the computer came back');
  lacks(said.back.note, 'and the log does not say when the engine stopped', 'the computer came back: not "from there on"');
  // the power goes 2 s after the computer went quiet: the last records repeat, NO CAN never came up
  has(said.endRepeats.note, 'The log stops with the engine turning. But the last 2 records of that power-up, from #30 at 14:00:59, carry the same engine readings to the digit', 'a power-up that ends in repeats');
  has(said.endRepeats.note, 'The last record sure to show live readings is #30.', 'what is sure');
  has(said.endRepeatsThenDump.note, 'The engine last turns in #31 at 14:01:01. But the last 2 records of that power-up, from #30 at 14:00:59', 'the same with a later power-up behind it');
  lacks(said.multi.note, 'carry the same engine readings', 'a drive that just ends');
  // one session number, two power-ups: across the hole in the numbering the clock runs backwards
  eq(await (async () => { const r = await openFile(s, 'holeAfterFormat.txt', transcript(image('holeAfterFormat'), ['clock:17:00:00'])); return +r.sessions; })(), 2, 'a hole in the numbering with the clock running backwards splits a session');
  has((await lastRows(s.page)).asides.join(' | '), 'Another power-up of the gauge begins here, under the same session number', 'and the table says so');
  eq(s.errors, [], 'script errors');
});

test('a full ring and a record written as the power went: one record short, and nothing damaged', async () => {
  const s = await session(new SimGauge({ image: image('fullTail'), steps: ['clock:11:30:00'] }), { fake: {} });
  await connect(s);
  await grab(s);
  const r = await result(s.page);
  eq([r.level, r.csv, r.image, r.dumpRows, r.rows, r.beyond], ['warn', 'verified', 'verified', '2209', '2210', 'tail:3400'], 'verdict');
  has(r.verdict, 'The gauge counts 2,210 records and its own log shows 2,209: nothing is damaged. Its memory was full, so the record written as the power went took the slot of the oldest one, which is gone.', 'said in words');
  lacks(r.verdict, 'a damaged record breaks the history', 'not called damage');
  has(r.verdict, 'The chip image holds one record more than the log the gauge printed: #3400', 'the record itself');
  await rules(s);
});

test('odd files: no rpm column, a power-up that runs through the night, a log saved cut short, an image whose END line is missing', async () => {
  const st = await stockGrab();
  const s = await session(null, {});
  // no engine speed at all: the page does not guess
  const a = ref.analyse(st.csv.bytes), rpm = a.col('rpm');
  const noRpm = [a.header.filter((_, c) => c !== rpm).join(',')].concat(a.rows.map((row) => row.filter((_, c) => c !== rpm).join(','))).join('\n') + '\n';
  let r = await openFile(s, 'no-rpm.csv', Buffer.from(noRpm, 'latin1'));
  has((await lastRows(s.page)).note, 'no readable engine speed (rpm), so this page cannot tell where the engine last turned', 'no rpm column');
  // thirteen hours of nothing inside one power-up: the gauge cannot set its clock, so the clock did not "change"
  r = await openFile(s, 'night.txt', transcript(image('night')));
  const night = pythonImage(image('night'));
  ok(night.history >= 12, 'the night chip should hold records from both ends of the night: ' + night.history);
  eq([r.level, +r.rows, +r.sessions], ['good', night.history, 1], 'a power-up through the night');
  const card = await s.page.evaluate(() => document.querySelector('#sessions article.session').innerText);
  has(card, '23:00:01 to 12:00:', 'its span');
  has(card, '13 h', 'counted through midnight');
  lacks(card, 'clock changed', 'nobody changed the clock');
  // a log that was cut short: what arrived can be saved, under a name that says what it is
  const text = st.txt.bytes.toString('latin1'), csvAt = text.indexOf('#BBX CSV BEGIN'), csvEnd = text.indexOf('#BBX CSV END'), rawEnd = text.indexOf('#BBX RAW END');
  r = await openFile(s, 'cut.txt', st.txt.bytes.subarray(0, csvAt + Math.floor((csvEnd - csvAt) / 2)));
  eq([r.level, r.csv], ['bad', 'damaged'], 'cut short');
  has(r.saveText, 'Save what arrived of the log (.csv, INCOMPLETE)', 'the button says so');
  const part = await saved(s, '.csv');
  ok(/-INCOMPLETE\.csv$/.test(part.name), 'and so does the file\'s name: ' + part.name);
  r = await openFile(s, part.name, part.bytes);
  eq([r.level, r.csv, r.label], ['bad', 'damaged', 'UNVERIFIED AND INCOMPLETE'], 'that file, opened again');
  has(r.verdict, 'the name of this file says it was saved from a copy of the log that was damaged or cut short', 'is not taken for a whole log');
  has((await lastRows(s.page)).title, 'The last records that arrived', 'nor is its end taken for the log\'s end');
  // a chip image that arrived whole except for its END line: offered, as what it is, under a name that says so
  r = await openFile(s, 'no-end.txt', st.txt.bytes.subarray(0, rawEnd));
  eq([r.csv, r.image], ['verified', 'unconfirmed'], 'END line missing');
  has(r.verdict, 'the line that carries the gauge\'s checksum for the whole image did not', 'said in words');
  const bin = await saved(s, '.bin');
  ok(/-UNVERIFIED\.bin$/.test(bin.name), 'the .bin\'s name says it is not verified: ' + bin.name);
  sameBytes(bin.bytes, st.bin.bytes, 'and it is that dump');
  // the same, and then half of another dump of a chip that has moved on: two states are not mixed into one file
  const other = transcript(image('saturday')).toString('latin1');
  const half = other.slice(other.indexOf('#BBX RAW BEGIN'), other.indexOf('\n', other.indexOf('#BBX RAW BEGIN') + 30000) + 1);
  r = await openFile(s, 'two-states.txt', Buffer.concat([st.txt.bytes.subarray(0, rawEnd), Buffer.from(half, 'latin1')]));
  eq(r.image, 'unconfirmed', 'one whole dump without END, then part of another');
  sameBytes((await saved(s, '.bin')).bytes, st.bin.bytes, 'the .bin is the one whole dump, not a mixture');
  // ... and when the BEGIN line of the second is lost as well, its lines are still not taken for the first dump's
  r = await openFile(s, 'two-states-headless.txt', Buffer.concat([st.txt.bytes.subarray(0, rawEnd), Buffer.from(half.slice(half.indexOf('\n') + 1), 'latin1')]));
  eq(r.image, 'unconfirmed', 'the second dump has no BEGIN line');
  sameBytes((await saved(s, '.bin')).bytes, st.bin.bytes, 'still the one whole dump');
  eq(s.errors, [], 'script errors');
});

test('Stop pressed twice: the second press changes nothing, and the next grab works', async () => {
  const gauge = new SimGauge({ image: image('wrapped'), steps: ['clock:14:20:00'] });
  const s = await session(gauge, { fake: {} });
  await connect(s);
  await s.page.click('#btnGrab');
  await s.page.waitForFunction(() => /chip image/.test(document.getElementById('progText').textContent), null, { timeout: 60000 });
  await sleep(300);
  await s.page.evaluate(() => { const b = document.getElementById('btnStop'); b.click(); setTimeout(() => { b.disabled = false; b.click(); }, 30); });
  await s.page.waitForFunction(() => document.getElementById('gaugeCard').dataset.state !== 'grabbing', null, { timeout: 30000 });
  let r = await result(s.page);
  eq([r.csv, r.result], ['verified', 'stopped'], 'the stopped grab');
  await grab(s);
  r = await result(s.page);
  eq([r.level, r.csv, r.image, r.result], ['good', 'verified', 'verified', 'ok'], 'the next grab');
  await rules(s);
});

test('a write that fails with the link still up: the grab ends with the truth, and the page is not left stuck', async () => {
  for (const kind of ['serial', 'usb']) {
    let failed = 0;
    const gauge = new SimGauge({ image: image('multi'), steps: ['clock:14:20:00'] });
    const s = await session(gauge, { fake: {}, failKey: (key) => key === 'l' && !failed++ });
    if (kind === 'usb') { await s.page.click('#connOptions > summary'); await s.page.check('#optUsb'); }
    await connect(s);
    await grab(s);
    eq(failed, 1, kind + ': one write failed');
    let r = await result(s.page);
    eq([r.level, r.csv, r.image, r.result], ['bad', 'none', 'none', 'error'], kind + ': the grab that could not send');
    has(r.verdict, 'The grab ended early: the page could not send to the gauge', kind + ': said in words');
    const st = await state(s.page);
    ok(st.state === 'connected' || st.state === 'idle', kind + ': the page is not left grabbing: ' + st.state);
    eq(await s.page.isHidden('#btnStop'), true, kind + ': nothing is left to stop');
    // the way out the page names: disconnect, connect, grab
    if (st.state === 'connected') { await s.page.click('#btnDisconnect'); await waitState(s.page, 'idle'); }
    await connect(s);
    await grab(s);
    r = await result(s.page);
    eq([r.level, r.csv, r.image, r.result], ['good', 'verified', 'verified', 'ok'], kind + ': the grab after reconnecting');
    eq(s.bridge.faults, [], kind + ': rules of the wire');
    ok(/^[ilrq]*$/.test(s.bridge.keyString()), kind + ': keys sent: ' + s.bridge.keyString());
    eq(s.errors, [], kind + ': script errors');
  }
});

test('the chip image dumped before the log: a record that was overwritten in between is shown, and not put in the log', async () => {
  // 'r' on a chip whose last record was written as the power went; the gauge then records on (over that slot); then 'l'
  const torn = image('torn'), py = pythonImage(torn);
  ok(py.tail !== null, 'the torn chip should have a record written as the power went');
  const first = simRun(['--image', torn, '--no-debug', 'clock:12:30:00', 'key:i', 'pump:400', 'key:r', 'pump:25000']);
  const again = path.join(TMP, 'torn-again.bin');
  simRun(['--image', torn, '--save', again, '--no-debug', 'clock:12:31:00', 'alarm:4']);
  const second = simRun(['--image', again, '--no-debug', 'clock:12:32:00', 'key:l', 'pump:9000']);
  const bytes = Buffer.concat([first, second]);
  const s = await session(null, {});
  const r = await openFile(s, 'image-first.txt', bytes);
  const now = pythonImage(again);
  eq([r.level, r.csv, r.image, r.beyond, +r.rows, +r.dumpRows, r.apart], ['warn', 'verified', 'verified', 'lost:' + py.tail, now.history, now.history, '0'], 'verdict');
  has(r.verdict, 'was dumped before the log', 'the order is said');
  has(r.verdict, '#' + py.tail, 'and the record named');
  has(r.verdict, 'Its readings: ', 'with its readings');
  lacks(r.verdict, 'is not the same log', 'the two are one log');
  const ours = pythonCsv('image-first', bytes);
  sameBytes((await saved(s, '.csv')).bytes, ours.csv, 'the saved .csv against tools/blackbox.py parse');
  has(ours.said, 'was dumped before the log. It holds a record the log does not: #' + py.tail, 'tools/blackbox.py says the same');
  eq(s.errors, [], 'script errors');
});

test('a record left in place by a failed write, and a file of old logs: named and kept apart, as tools/blackbox.py does', async () => {
  const s = await session(null, {});
  const tool = (...args) => { const d = require('child_process').spawnSync('python3', [path.join(REPO, 'tools', 'blackbox.py')].concat(args), { cwd: REPO }); if (d.status !== 0) throw new Failure('tools/blackbox.py ' + args.join(' ') + ': ' + d.stderr); return d.stdout.toString(); };
  // the write of #6 fails on a formatted chip: its slot keeps the old log's #6, and the gauge prints that one
  const bytes = transcript(image('stray'), ['clock:16:30:00']);
  let r = await openFile(s, 'stray.txt', bytes);
  eq([r.level, r.csv, r.image, +r.dumpRows, +r.rows, +r.strays, +r.sessions], ['warn', 'verified', 'verified', 10, 9, 1, 1], 'verdict');
  const note = 'NOTE: record #6 (session 1, 10:00:06) does not fit where it stands: #5 before it and #7 after it are from one power-up (session 1, 16:00:05 and 16:00:07), and it does not come between them.';
  has(r.verdict, note, 'said in words');
  has(r.verdict, 'It is left out of what is shown below; the saved files keep it. Its readings: ', 'and what is done with it');
  const last = await lastRows(s.page);
  eq(last.rows.map((x) => x.seq).includes('6'), false, 'it is not in the last-moments table');
  const csv = await saved(s, '.csv');
  sameBytes(csv.bytes, pythonCsv('stray', bytes).csv, 'the saved .csv against tools/blackbox.py parse');
  eq(csv.bytes.toString('latin1').trimEnd().split('\n').length, 11, 'the file keeps all ten records');
  const file = path.join(TMP, 'stray.txt');
  has(tool('show', file), note, 'tools/blackbox.py show says the same');
  // two writes fail in a row: both old records are named, with the good records on either side
  const two = transcript(image('strayTwo'), ['clock:16:30:00']);
  fs.writeFileSync(path.join(TMP, 'strayTwo.txt'), two);
  r = await openFile(s, 'strayTwo.txt', two);
  eq([r.level, +r.dumpRows, +r.rows, +r.strays], ['warn', 17, 15, 2], 'two old records in a row');
  for (const [seq, time] of [[13, '10:00:13'], [14, '10:00:14']]) {
    const said = 'NOTE: record #' + seq + ' (session 1, ' + time + ') does not fit where it stands: #12 before it and #15 after it are from one power-up (session 1, 16:00:23 and 16:00:27), and it does not come between them.';
    has(r.verdict, said, 'the old record is named, with the good records on either side');
    has(tool('show', path.join(TMP, 'strayTwo.txt')), said, 'tools/blackbox.py show says the same');
  }
  // ... and with the two logs' clocks agreeing to the second (old #13 has the very second of the new #11): read
  // one way #13 and #14 are the old ones, read the other #11 and #12 are. Nothing in the log tells the readings
  // apart, so the four are named as a doubt and none for certain.
  const pair = transcript(image('strayPair'), ['clock:16:30:00']);
  fs.writeFileSync(path.join(TMP, 'strayPair.txt'), pair);
  r = await openFile(s, 'strayPair.txt', pair);
  eq([r.level, +r.dumpRows, +r.rows, +r.strays], ['warn', 17, 13, 4], 'two old records beside clocks that agree');
  const four = 'NOTE: records #11 (session 1, 10:00:21), #12 (session 1, 10:00:23), #13 (session 1, 10:00:21) and #14 (session 1, 10:00:22) do not all fit where they stand, between #10 (session 1, 10:00:19) and #15 (session 1, 10:00:27), and the log does not show which of them is out of place.';
  has(r.verdict, four, 'named as a doubt');
  has(tool('show', path.join(TMP, 'strayPair.txt')), four, 'tools/blackbox.py show says the same');
  lacks(r.verdict, 'does not fit', 'and nothing is said for certain');
  // the write of the second record of a power-up fails: the old record has the session number of the power-up
  // before, and with its last record it points at the good first record. Only the old one goes.
  const edge = transcript(image('strayEdge'), ['clock:17:00:00']);
  fs.writeFileSync(path.join(TMP, 'strayEdge.txt'), edge);
  r = await openFile(s, 'strayEdge.txt', edge);
  eq([r.level, +r.dumpRows, +r.rows, +r.strays, +r.sessions], ['warn', 16, 15, 1, 2], 'an old record beside the first record of a power-up');
  const one = 'NOTE: record #10 (session 1, 14:00:10) does not fit where it stands: #9 before it and #11 after it are from one power-up (session 2, 13:30:01 and 13:30:03), and it does not come between them.';
  has(r.verdict, one, 'the old record is named with the two good ones around it');
  has(tool('show', path.join(TMP, 'strayEdge.txt')), one, 'tools/blackbox.py show says the same');
  lacks(r.verdict, 'NOTE: record #9', 'the first record of the power-up is not thrown out');
  // logs written by hand: an old record where one power-up ends and the next begins, pointed at by nothing ...
  const head = csv.bytes.toString('latin1').split('\n')[0].trim(), names = head.split(',');
  const made = (name, recs) => {
    const text = [head].concat(recs.map(([seq, session, time]) => names.map((col) => col === 'seq' ? seq : col === 'session' ? session
      : col === 'time' ? time : col === 'alarm_hex' ? '0x0000000000' : /^(pdm_event|event_A|alarms)$/.test(col) ? '' : '0').join(','))).join('\n') + '\n';
    fs.writeFileSync(path.join(TMP, name), text);
    return Buffer.from(text);
  };
  r = await openFile(s, 'strayFit.csv', made('strayFit.csv', [[7, 1, '13:00:07'], [8, 1, '13:00:08'], [9, 2, '13:30:01'], [10, 1, '14:00:10'], [11, 3, '15:00:01'], [12, 3, '15:00:02']]));
  eq([+r.rows, +r.strays, +r.sessions], [5, 1, 3], 'an old record between two power-ups');
  const fit = 'NOTE: record #10 (session 1, 14:00:10) does not fit where it stands: from one record to the next a session number stays or goes up by one (by two where a power-up left no record), within one power-up the clock is set or it is not, and the gauge writes one record a second at most. By that it does not go between #9 (session 2, 13:30:01) and #11 (session 3, 15:00:01), which fit together without it. It is most likely an older log\'s record of the same number, still in its slot because the write of the real #10 failed.';
  has(r.verdict, fit, 'named by what does not fit');
  has(tool('show', path.join(TMP, 'strayFit.csv')), fit, 'tools/blackbox.py show says the same');
  // ... and with no clock, a good record and an old one that cannot be told apart: both are named, and the page says so
  r = await openFile(s, 'strayBlind.csv', made('strayBlind.csv', [[7, 1, ''], [8, 1, ''], [9, 2, ''], [10, 1, ''], [11, 2, ''], [12, 2, '']]));
  eq([+r.rows, +r.strays], [4, 2], 'two records, one of them out of place');
  const blind = 'NOTE: records #9 (session 2) and #10 (session 1) do not all fit where they stand, between #8 (session 1) and #11 (session 2), and the log does not show which of them is out of place. At least one is most likely an older log\'s record of the same number, still in its slot because a write failed.';
  has(r.verdict, blind, 'said as a doubt, not as a finding');
  has(tool('show', path.join(TMP, 'strayBlind.csv')), blind, 'tools/blackbox.py show says the same');
  lacks(r.verdict, 'does not fit', 'and nothing is said to be certain');
  // two writes fail right after the first record of a power-up, and the old records left there have the session
  // number of the power-up before: one good record against two old ones. The good one keeps step with the next.
  r = await openFile(s, 'strayStep.csv', made('strayStep.csv', [[3, 108, '12:07:41'], [4, 108, '12:07:42'], [5, 108, '12:08:17'], [6, 109, '10:29:25'],
    [7, 108, '22:09:09'], [8, 108, '22:09:10'], [9, 109, '10:29:31'], [10, 109, '10:29:32'], [11, 109, '10:29:34'], [12, 109, '10:29:35']]));
  eq([+r.rows, +r.strays, +r.sessions], [8, 2, 2], 'one good record against two old ones');
  const step = 'NOTE: record #7 (session 108, 22:09:09) does not fit where it stands: #6 before it and #9 after it are from one power-up (session 109, 10:29:25 and 10:29:31), and it does not come between them.';
  has(r.verdict, step, 'the old ones are named');
  has(tool('show', path.join(TMP, 'strayStep.csv')), step, 'tools/blackbox.py show says the same');
  lacks(r.verdict, 'NOTE: record #6', 'and the good one stays');
  // the last write of all fails: no record follows to show which of the last two is the old one
  r = await openFile(s, 'strayEnd.csv', made('strayEnd.csv', [[3, 78, '16:54:35'], [4, 78, '16:54:37'], [5, 78, '16:54:39'], [6, 79, '02:59:19'], [7, 78, '02:17:04']]));
  eq([+r.rows, +r.strays], [3, 2], 'the last two records of the log');
  const end = 'NOTE: records #6 (session 79, 02:59:19) and #7 (session 78, 02:17:04) do not all fit where they stand, after #5 (session 78, 16:54:39), where the log ends, and the log does not show which of them is out of place.';
  has(r.verdict, end, 'said as a doubt, with where it is');
  has(tool('show', path.join(TMP, 'strayEnd.csv')), end, 'tools/blackbox.py show says the same');
  has(r.verdict, 'They are left out of what is shown below; the saved files keep them. Their readings: #6: ', 'and their readings are given, as the tool prints their rows');
  has(r.verdict, '; #7: ', 'both of them');
  const mind = 'Mind the NOTE: 2 records after #5, at the end of this log, are left out here. So the log does not end where this says: the gauge wrote, or tried to write, after #5.';
  has(await s.page.evaluate(() => document.getElementById('lastNote').innerText), mind, 'the closing words say that the log does not end there');
  has(tool('show', path.join(TMP, 'strayEnd.csv')), mind, 'and so does tools/blackbox.py show');
  // The page and the tool, word for word: every NOTE up to what is done with the record, and the closing "Mind".
  const notesOf = (text) => (String(text).match(/NOTE: records? #[\s\S]*?(?= It is left out| They are left out| Both are kept)/g) || []).map((x) => x.replace(/\s+/g, ' ').trim());
  const mindOf = (text) => (/Mind the NOTE: [^\n]*?tried to write, after #\d+\./.exec(String(text)) || [''])[0];
  const closeOf = (text) => (/Mind the NOTE about [^\n]*?the log does not end where this says\./.exec(String(text)) || [''])[0];
  const caveat = '(Which record is the old one is the likeliest reading, not a proven one: it is the other way round if five or more writes failed in a row there, '
    + 'or if writes failed in two places a few records apart.)';
  const both = async (name, recs, rows, kinds, what, leftOut) => {
    const res = await openFile(s, name, made(name, recs)), said = tool('show', path.join(TMP, name));
    const page = notesOf(res.verdict), closing = await s.page.evaluate(() => document.getElementById('lastNote').innerText);
    eq(page, notesOf(said), what + ': the page\'s NOTEs against tools/blackbox.py show');
    eq(mindOf(closing), mindOf(said), what + ': the closing words against tools/blackbox.py show');
    eq(closeOf(closing), closeOf(said), what + ': the word on what is named close to the end, against tools/blackbox.py show');
    eq([res.verdict.includes(caveat), said.includes(caveat)], Array(2).fill(kinds.includes('cannot')), what + ': "the likeliest reading" is said with every NOTE that names a record as the old one');
    eq([+res.rows, +res.strays], [rows, leftOut === undefined ? kinds.length : leftOut], what + ': records shown and left out');
    eq(page.map((x) => /cannot both be this log's/.test(x) ? 'both' : /does not fit/.test(x) ? 'cannot' : /may not be this log's/.test(x) ? 'may not' : 'which'), kinds, what + ': how sure each NOTE is');
    return { page, closing, res };
  };
  const rules = 'from one record to the next a session number stays or goes up by one (by two where a power-up left no record), within one power-up the clock is set or it is not, and the gauge writes one record a second at most';
  // The write of the last record of all fails, and the pointer after it is written: what the gauge prints as its
  // last record is the old log's - after a crash, the one row that matters most. No record follows to hold it
  // against, but a session number never goes back.
  const six = [1, 2, 3, 4, 5, 6].map((n) => [n, 78, '16:54:3' + n]);
  let got = await both('strayLast.csv', six.concat([[7, 77, '02:17:04']]), 6, ['cannot'], 'the last record of all is an older log\'s');
  has(got.page[0], 'NOTE: record #7 (session 77, 02:17:04) does not fit after #6 (session 78, 16:54:36), the record before it, where the log ends: ' + rules
    + '. It is most likely an older log\'s record of the same number, still in its slot because the write of the real #7 failed.', 'said in words');
  has(got.closing, 'Mind the NOTE: 1 record after #6, at the end of this log, is left out here. So the log does not end where this says: the gauge wrote, or tried to write, after #6.', 'and the closing words say that the log does not end there');
  eq((await lastRows(s.page)).rows.map((x) => x.seq).includes('7'), false, 'it is not among the last records shown');
  await both('strayLastBare.csv', six.concat([[7, 78, '']]), 6, ['cannot'], 'the same, the old record with no clock');
  await both('strayLastThree.csv', six.concat([[7, 9, '02:17:04'], [8, 9, '02:17:05'], [9, 9, '02:17:07']]), 6, ['cannot', 'cannot', 'cannot'], 'three old records where the log ends');
  // (after four records only, the four could as well be the old ones: nothing is left out, and the two that cannot both be this log's are named)
  got = await both('strayLastShort.csv', six.slice(0, 4).concat([[5, 9, '02:17:04'], [6, 9, '02:17:05'], [7, 9, '02:17:07']]), 7, ['both'], 'three old records after four good ones', 0);
  has(got.page[0], 'NOTE: records #4 (session 78, 16:54:34) and #5 (session 9, 02:17:04) cannot both be this log\'s as they stand: ' + rules + '.', 'said in words');
  has(got.res.verdict, 'Both are kept in what is shown below: read it with that in mind.', 'and both are kept');
  has(got.closing, 'Mind the NOTE about #4 and #5, close to the end of this log: if the records after them are an older log\'s as well, the log does not end where this says.', 'with a word on where the log may end');
  got = await both('strayFirst.csv', [[1, 9, '02:17:04']].concat([2, 3, 4, 5, 6].map((n) => [n, 3, '16:54:3' + n])), 5, ['cannot'], 'the first record is an older log\'s');
  has(got.page[0], 'NOTE: record #1 (session 9, 02:17:04) does not fit before #2 (session 3, 16:54:32), the record after it, where the log begins: ' + rules + '.', 'said in words');
  eq(mindOf(got.closing), '', 'nothing is left out where the log ends');
  // an old record that carries this power-up's number and a later time of day: nothing can tell it from a good one
  await both('strayNone.csv', six.concat([[7, 78, '19:10:00']]), 7, [], 'a last record that fits');
  // A power-up whose one record was never written still leaves its number behind: 5, then 7 two records on, is no
  // proof against either - the 2 between them is.
  const day = [[1, 5, '08:00:01'], [2, 5, '08:00:02'], [3, 5, '08:00:04'], [4, 5, '08:00:05']];
  got = await both('strayLost.csv', day.concat([[5, 2, '11:11:11'], [6, 7, '09:30:00'], [7, 7, '09:30:01'], [8, 7, '09:30:03'], [9, 7, '09:30:04']]), 8, ['cannot'], 'an old record after a power-up that recorded nothing');
  has(got.page[0], 'By that it does not go between #4 (session 5, 08:00:05) and #6 (session 7, 09:30:00), which fit together without it.', 'said in words');
  // two old records with a clock in a log that has none: within one power-up the clock is set or it is not
  got = await both('strayBare.csv', [1, 2, 3, 4].map((n) => [n, 5, '']).concat([[5, 5, '11:11:11'], [6, 5, '11:11:12']], [7, 8, 9, 10].map((n) => [n, 5, ''])), 8, ['cannot', 'cannot'],
    'records with a clock in a power-up that has none');
  has(got.page[0], '#4 before it and #7 after it are from one power-up (session 5 and the clock not set), and it does not come between them.', 'said in words');
  // ... two that keep step with each other where one power-up ends: counting would throw out the good #24
  await both('strayKeep.csv', [18, 19, 20, 21].map((n) => [n, 20, '']).concat([[22, 20, '11:07:40'], [23, 20, '11:07:42']], [24, 25, 26, 27].map((n) => [n, 22, ''])), 8, ['cannot', 'cannot'],
    'two old records in step where one power-up ends');
  // A clock that runs backwards is no proof: the records carry no date, and a gauge left powered all day writes
  // the next record of the same power-up half a day later.
  await both('strayDay.csv', [[1, 5, '08:00:01'], [2, 5, '08:00:02'], [3, 5, '08:00:04'], [4, 5, '21:30:05'], [5, 5, '21:30:06'], [6, 5, '21:30:08'], [7, 5, '21:30:09']], 7, [],
    'a gauge left powered for half a day');
  // ... with an old record right behind such a gap only the old record goes: the gap is no fault
  got = await both('strayNight.csv', [[1, 5, '18:00:01'], [2, 5, '08:00:02'], [3, 9, '11:11:11'], [4, 5, '08:00:05'], [5, 5, '08:00:06'], [6, 5, '08:00:08'], [7, 5, '08:00:09']], 6,
    ['cannot'], 'an old record behind an overnight gap');
  has(got.page[0], 'NOTE: record #3 (session 9, 11:11:11) does not fit where it stands: #2 before it and #4 after it are from one power-up (session 5, 08:00:02 and 08:00:05), and it does not come between them.', 'said in words');
  // A gauge left powered for more than a day, with two records written by themselves in that time: on a clock
  // without a date they do not come between their neighbours. No fault - named, and nothing said for certain.
  got = await both('strayDays.csv', [[8, 217, '18:18:49'], [9, 217, '18:18:50'], [10, 217, '18:18:51'], [11, 217, '18:18:53'], [12, 217, '20:18:53'], [13, 217, '10:12:13'], [14, 217, '18:32:13'],
    [15, 217, '18:32:14'], [16, 217, '18:32:15']], 7, ['may not', 'may not'], 'a gauge left powered for more than a day');
  has(got.page[0], 'NOTE: record #12 (session 217, 20:18:53), between #11 (session 217, 18:18:53) and #14 (session 217, 18:32:13), may not be this log\'s - the log does not show it for certain either way.', 'said in words');
  // an old record where the recording paused: its clock is against it, but its neighbours do not keep step
  await both('strayPause.csv', [[1, 1, '10:00:00'], [2, 1, '10:00:01'], [3, 1, '10:00:03'], [4, 1, '03:00:00'], [5, 1, '10:07:00'], [6, 1, '10:07:01'], [7, 1, '10:07:03']], 6, ['may not'],
    'an old record beside a pause');
  // an old record with the next power-up's number, before a pause of fourteen hours: either it or the two after it
  got = await both('strayEither.csv', [[6, 185, '10:59:32'], [7, 185, '11:00:07'], [8, 185, '13:00:07'], [9, 186, '20:21:22'], [10, 185, '03:23:27'], [11, 185, '03:30:07'], [12, 186, '21:18:38'],
    [13, 186, '21:18:39'], [14, 186, '21:18:41']], 6, ['which'], 'a backwards clock settles nothing', 3);
  has(got.page[0], 'NOTE: records #9 (session 186, 20:21:22), #10 (session 185, 03:23:27) and #11 (session 185, 03:30:07) do not all fit where they stand, between #8 (session 185, 13:00:07) and #12 (session 186, 21:18:38), and the log does not show which of them is out of place.', 'said in words');
  // Two logs written at the same time of day under the same session numbers: #7 and #8 are the old ones, and #7
  // keeps step with #4 by chance. That pair points at the good #5 and #6 - half a minute off: no "cannot".
  got = await both('strayChance.csv', [[1, 1, '03:31:56'], [2, 1, '03:38:36'], [3, 1, '03:38:37'], [4, 1, '03:38:39'], [5, 1, '03:39:14'], [6, 1, '03:39:15'], [7, 1, '03:38:45'],
    [8, 1, '03:45:25'], [9, 2, '06:46:06'], [10, 2, '06:46:07'], [11, 2, '06:46:42']], 9, ['may not', 'may not'], 'clocks that agree by chance');
  has(got.page[0], 'NOTE: record #5 (session 1, 03:39:14), between #4 (session 1, 03:38:39) and #7 (session 1, 03:38:45), may not be this log\'s', 'said in words');
  // a log of three records, or of two: nothing to hold any of them against, so nothing is left out - the two that
  // cannot both be this log's are named
  await both('strayThree.csv', [[1, 5, ''], [2, 9, ''], [3, 9, '']], 3, ['both'], 'a log of three records', 0);
  got = await both('strayPairOnly.csv', [[1, 5, ''], [2, 9, '']], 2, ['both'], 'a log of two records', 0);
  has(got.page[0], 'NOTE: records #1 (session 5) and #2 (session 9) cannot both be this log\'s as they stand: ' + rules + '.', 'said in words');
  // Four writes that fail in a row - the most one outage of the bus can cost. The old four make pairs with the
  // next power-up, which point at the good #18 and #19; those keep step with #13.
  const pad = (x) => String(x).padStart(2, '0');
  const fourOld = [8, 9, 10, 11, 12, 13].map((n) => [n, 1, '14:20:' + pad(n)]).concat([[14, 2, '11:00:01'], [15, 2, '11:00:03'], [16, 2, '11:00:05'], [17, 2, '11:00:07'],
    [18, 1, '14:20:18'], [19, 1, '14:20:19']], [20, 21, 22, 23, 24, 25].map((n) => [n, 2, '15:00:' + pad(2 * (n - 20) + 1)]));
  got = await both('strayFour.csv', fourOld, 14, ['cannot', 'cannot', 'cannot', 'cannot'], 'four old records in a row');
  has(got.page[0], 'NOTE: record #14 (session 2, 11:00:01) does not fit where it stands: #13 before it and #18 after it are from one power-up (session 1, 14:20:13 and 14:20:18)', 'said in words');
  has(got.res.verdict, caveat, 'and that this is the likeliest reading, not a proven one');
  // a log that ends in four old records - and in five, which is more than the rule sees across
  const tail = [6, 7, 8, 9, 10, 11, 12, 13].map((n) => [n, 1, '14:20:' + pad(n)]).concat([[14, 13, '11:00:03'], [15, 13, '11:00:05'], [16, 13, '11:00:07'], [17, 13, '11:00:09']]);
  got = await both('strayTail4.csv', tail, 8, ['cannot', 'cannot', 'cannot', 'cannot'], 'a log that ends in four old records');
  has(got.closing, 'Mind the NOTE: 4 records after #13, at the end of this log, are left out here.', 'the closing words say so');
  got = await both('strayTail5.csv', tail.concat([[18, 13, '11:00:11']]), 13, ['both'], 'a log that ends in five old records', 0);
  has(got.page[0], 'NOTE: records #13 (session 1, 14:20:13) and #14 (session 13, 11:00:03) cannot both be this log\'s as they stand: ' + rules + '.', 'the two are named');
  has(got.closing, 'Mind the NOTE about #13 and #14, close to the end of this log: if the records after them are an older log\'s as well, the log does not end where this says.', 'with a word on where the log may end');
  // A power-up that left no record uses up a session number: two up between neighbours is no fault ...
  const torn = [40, 41, 42, 43, 44, 45, 46].map((n) => [n, 3, '14:20:' + pad(n - 30)]);
  await both('strayTornOn.csv', torn.concat([47, 48, 49, 50, 51, 52].map((n) => [n, 5, '08:00:' + pad(n - 46)])), 13, [], 'a power-up that left no record');
  // ... but where the log ends an older log's record looks the same, and is the likelier: named, not for certain
  got = await both('strayTorn.csv', torn.concat([[47, 5, '08:00:01']]), 7, ['may not'], 'a session number two up at the last record');
  has(got.page[0], 'NOTE: record #47 (session 5, 08:00:01), after #46 (session 3, 14:20:16), where the log ends, may not be this log\'s', 'said in words');
  // times a spreadsheet has rewritten are read as the times they are: nothing is out of place
  await both('strayShortTime.csv', [[1, 3, '9:59:58'], [2, 3, '9:59:59'], [3, 3, '10:00:01'], [4, 3, '10:00:02']], 4, [], 'times written without the leading zero');
  // old firmware's log: the saved .csv keeps a record that is left out of what is shown, as the note says
  const strayed = fs.readFileSync(path.join(FIXTURES, 'legacy_capture.txt'), 'latin1').replace(/^10,1,[0-9:]{8},/m, '10,9,02:17:04,');
  r = await openFile(s, 'legacy-stray.txt', Buffer.from(strayed, 'latin1'));
  eq([+r.rows, +r.strays], [60, 1], 'old firmware: one record is left out of what is shown');
  has(r.verdict, 'NOTE: record #10 (session 9, 02:17:04) does not fit where it stands', 'and named');
  const again = (await saved(s, '.csv')).bytes.toString('latin1').split('\n').filter((l) => /^\d+,/.test(l));
  eq([again.length, again.filter((l) => /^10,9,02:17:04,/.test(l)).length], [61, 1], 'the saved .csv keeps it');
  // a healthy log has none
  r = await openFile(s, 'multi.txt', (await stockGrab()).txt.bytes);
  eq([r.level, +r.strays], ['good', 0], 'a healthy log');

  // old logs written out by decode --leftovers: an empty line between them, and each shown apart from the next
  const old = path.join(TMP, 'old-logs.csv'), py = pythonImage(image('twoFormats'));
  tool('decode', image('twoFormats'), '-o', path.join(TMP, 'old-logs-new.csv'), '--leftovers', old);
  const text = fs.readFileSync(old, 'latin1');
  eq(text.split('\n\n').length, 2, 'the file holds two runs');
  r = await openFile(s, 'old-logs.csv', Buffer.from(text, 'latin1'));
  eq([r.level, r.csv, +r.rows, +r.sessions], ['warn', 'unverified', py.leftovers, 2], 'the old logs');
  has(r.verdict, 'This file holds 2 runs of records with an empty line between them', 'said in words');
  eq((await saved(s, '.csv')).bytes.toString('latin1'), text, 'saved again from the page, the file is the same - empty line and all');
  has(tool('show', old), py.leftovers + ' records, #9 to #30, in 2 session(s)', 'tools/blackbox.py show agrees');
  // the numbers of one run on into the other: without the empty line nothing tells them apart
  r = await openFile(s, 'joined.csv', Buffer.from(text.replace('\n\n', '\n'), 'latin1'));
  eq([+r.rows, +r.sessions], [py.leftovers, 1], 'the same rows with the empty line taken out');
  // ... and an empty line in a capture means nothing
  const cap = (await stockGrab()).txt.bytes.toString('latin1');
  const at = cap.indexOf('\n', cap.indexOf('#BBX CSV BEGIN') + 600) + 1;
  r = await openFile(s, 'blank-line.txt', Buffer.from(cap.slice(0, at) + '\r\n' + cap.slice(at), 'latin1'));
  eq(+r.sessions, +(await openFile(s, 'multi.txt', (await stockGrab()).txt.bytes)).sessions, 'an empty line inside a capture');
  eq(s.errors, [], 'script errors');
});

test('device chooser: filtered to Teensy first; "show every device" when that finds nothing; cancel is not an error', async () => {
  const gauge = new SimGauge({ image: image('unset'), steps: ['clock:14:20:00'] });
  const s = await session(gauge, { fake: { chooser: 'needs-all' } });
  await s.page.click('#btnConnect');
  await s.page.waitForSelector('#btnShowAll', { timeout: 5000 });
  let st = await state(s.page);
  eq(st.state, 'idle', 'state after an empty chooser');
  has(st.advice, 'No device was chosen', 'advice');
  has(st.advice, '12 V', 'advice');
  await s.page.click('#btnShowAll');
  await waitState(s.page, 'connected');
  eq(await s.page.isChecked('#chkAll'), true, 'the "show every device" box is now ticked');
  let asked = (await s.bridge.log()).filter((e) => e.op === 'requestPort').map((e) => e.options);
  eq(asked, [{ filters: [{ usbVendorId: 0x16C0 }] }, {}], 'chooser options, first and second time');
  // the other transport, and its own way of saying "everything"
  await s.page.click('#btnDisconnect');
  await waitState(s.page, 'idle');
  await s.page.click('#connOptions > summary');
  await s.page.check('#optUsb');
  await s.page.click('#btnConnect');
  await waitState(s.page, 'connected');
  asked = (await s.bridge.log()).filter((e) => e.op === 'requestDevice').map((e) => e.options);
  eq(asked, [{ filters: [] }], 'WebUSB chooser with "show every device" ticked');
  eq(s.bridge.opens, ['serial', 'usb'], 'transports used');
  await rules(s);
});

test('the choice of transport is remembered; a known gauge reconnects with one tap', async () => {
  const gauge = new SimGauge({ image: image('unset'), steps: ['clock:14:20:00'] });
  const s = await session(gauge, { fake: { granted: true } });
  eq([await s.page.isChecked('#optSerial'), await s.page.isChecked('#optUsb')], [true, false], 'a laptop starts on the serial port');
  await s.page.waitForSelector('#btnChoose:not([hidden])');
  await connect(s);
  let log = await s.bridge.log();
  eq(log.filter((e) => e.op === 'requestPort').length, 0, 'a gauge the browser already knows needs no chooser');
  await s.page.click('#btnDisconnect');
  await waitState(s.page, 'idle');
  await s.page.click('#connOptions > summary');
  await s.page.check('#optUsb');
  await s.page.reload();
  await s.page.waitForFunction(() => !!window.blackbox);
  eq(await s.page.isChecked('#optUsb'), true, 'the transport chosen by hand survives a reload');
  await s.page.click('#btnChoose');
  await waitState(s.page, 'connected');
  log = await s.bridge.log();
  eq(log.filter((e) => e.op === 'requestDevice').length, 1, '"Choose another device" opens the chooser');
  eq(s.bridge.opens, ['serial', 'usb'], 'transports used');
  await rules(s);
});

test('Stop during a grab: one deliberate q, the gauge is left idle, and the next grab works', async () => {
  const gauge = new SimGauge({ image: image('wrapped'), steps: ['clock:11:00:00'] });
  const s = await session(gauge, { fake: {} });
  await connect(s);
  await s.page.click('#btnGrab');
  await s.page.waitForFunction(() => /Reading the log: [1-9]/.test(document.getElementById('progText').textContent), null, { timeout: 20000 });
  await s.page.click('#btnStop');
  await waitState(s.page, 'connected');
  let r = await result(s.page);
  eq([r.result, r.level, r.csv], ['stopped', 'bad', 'damaged'], 'verdict of the stopped grab');
  has(r.verdict, 'stopped', 'verdict in words');
  eq(s.bridge.keyString().replace(/^i+/, 'i'), 'ilq', 'keys sent');
  const dumps = ref.dumps(s.bridge.pageBytes());
  eq(dumps.csv[0].end && dumps.csv[0].end.status, 'aborted', 'the gauge confirms the abort');
  await grab(s, 90000);
  r = await result(s.page);
  eq([r.level, r.csv, r.image, r.rows], ['good', 'verified', 'verified', '2210'], 'verdict of the next grab');
  await rules(s);
});

test('kept on the device: stored the moment a grab succeeds, survives a reload, opens and deletes', async () => {
  const gauge = new SimGauge({ image: image('unset'), steps: ['clock:14:20:00'] });
  const s = await session(gauge, { fake: {} });
  await connect(s);
  await grab(s);
  const r = await result(s.page);
  const kept = () => s.page.evaluate(() => Array.from(document.querySelectorAll('#keptList li')).map((li) => li.innerText.replace(/\s+/g, ' ')));
  let list = await kept();
  eq(list.length, 1, 'kept captures');
  has(list[0], r.name, 'kept under the name of its files');
  has(list[0], 'VERIFIED', 'kept with its verdict');
  await s.page.reload();
  await s.page.waitForFunction(() => document.querySelectorAll('#keptList li').length === 1);
  eq((await result(s.page)).hidden, true, 'nothing on screen after a reload');
  await s.page.click('#keptList li button:not(.quiet)');
  await s.page.waitForSelector('#result:not([hidden])');
  const again = await result(s.page);
  eq([again.level, again.csv, again.image, again.rows, again.name], [r.level, r.csv, r.image, r.rows, r.name], 'the kept capture reads back the same');
  has(again.heading, 'Kept log', 'heading');
  s.page.once('dialog', (d) => d.accept());
  await s.page.click('#keptList li button.quiet');
  await s.page.waitForFunction(() => document.querySelectorAll('#keptList li').length === 0);
  eq(s.errors, [], 'script errors');
});

test('share: offered where the browser can share files - the capture and the CSV, not the binary', async () => {
  const st = await stockGrab();
  let s = await session(null, { fake: { share: true } });
  await openFile(s, st.txt.name, st.txt.bytes);
  await s.page.click('#btnShare');
  await s.page.waitForFunction(() => window.__bbx.log.some((e) => e.api === 'share'));
  const shared = (await s.page.evaluate(() => window.__bbx.log)).find((e) => e.api === 'share');
  eq(shared.files.map((f) => [f.name, f.type, f.size]), [[st.txt.name, 'text/plain', st.txt.bytes.length], [st.csv.name, 'text/csv', st.csv.bytes.length]], 'files shared');
  await teardown();
  s = await session(null, {});
  await openFile(s, st.txt.name, st.txt.bytes);
  eq(await s.page.locator('#btnShare').count(), 0, 'no Share button where the browser cannot share files');
});

test('open a saved capture: same checks, same verdict, same files out again, no gauge needed', async () => {
  const st = await stockGrab();
  const s = await session(null, {});
  const r = await openFile(s, st.txt.name, st.txt.bytes);
  eq([r.level, r.csv, r.image, r.label, r.name + '.txt'], ['good', 'verified', 'verified', 'VERIFIED', st.txt.name], 'verdict');
  has(r.heading, st.txt.name, 'heading');
  sameBytes((await saved(s, '.csv')).bytes, st.csv.bytes, '.csv made again from the capture');
  sameBytes((await saved(s, '.bin')).bytes, st.bin.bytes, '.bin made again from the capture');
  sameBytes((await saved(s, '.txt')).bytes, st.txt.bytes, '.txt');
  // "Save all" hands over the same three
  const got = [];
  s.page.on('download', (d) => got.push(d.suggestedFilename()));
  await s.page.click('#saveRow [data-save="all"]');
  for (let i = 0; i < 40 && got.length < 3; i++) await sleep(100);
  eq(got.sort(), [st.bin.name, st.csv.name, st.txt.name].sort(), 'files from "Save all"');
  eq(s.requests.filter((u) => !/^(file|blob|data|about):/.test(u)), [], 'requests');
  eq(s.errors, [], 'script errors');
});

test('open a capture with CRLF line ends, and one with a terminal\'s timestamp before every line', async () => {
  const st = await stockGrab();
  const s = await session(null, {});
  const text = st.txt.bytes.toString('latin1');
  const crlf = Buffer.from(text.replace(/\r?\n/g, '\r\n'), 'latin1');
  let r = await openFile(s, 'crlf.txt', crlf);
  eq([r.level, r.csv, r.image], ['good', 'verified', 'verified'], 'CRLF capture');
  sameBytes((await saved(s, '.csv')).bytes, st.csv.bytes, '.csv from the CRLF capture');

  let n = 0;
  const stamp = () => { n++; return '12:' + String(10 + Math.floor(n / 600) % 50) + ':' + String(10 + Math.floor(n / 10) % 50) + '.' + String(100 + n % 900) + ' '; };
  const stamped = Buffer.from(text.split('\n').map((l) => (l === '' ? l : stamp() + l)).join('\r\n'), 'latin1');
  r = await openFile(s, 'stamped.txt', stamped);
  eq([r.level, r.csv, r.image], ['good', 'verified', 'verified'], 'timestamped capture');
  sameBytes((await saved(s, '.csv')).bytes, st.csv.bytes, '.csv from the timestamped capture');
  sameBytes((await saved(s, '.bin')).bytes, st.bin.bytes, '.bin from the timestamped capture');

  // the hard one: a timestamp that ends in a digit, hard up against the data
  n = 0;
  const tight = Buffer.from(text.split('\n').map((l) => (l === '' ? l : '[' + String(100000 + (n++)) + ']' + '0915' + l)).join('\n'), 'latin1');
  r = await openFile(s, 'tight.txt', tight);
  eq([r.level, r.csv, r.image], ['good', 'verified', 'verified'], 'capture with a prefix that runs straight into the data');
  sameBytes((await saved(s, '.csv')).bytes, st.csv.bytes, '.csv from that capture');
  eq(s.errors, [], 'script errors');
});

test('a capture from the firmware before the IMU (40-byte records, 28 columns): read as it always was', async () => {
  // what the virtual gauge built from that firmware printed for i, l and r - a grab someone still has on file
  const bytes = require('zlib').gunzipSync(fs.readFileSync(path.join(FIXTURES, 'v4_capture.txt.gz')));
  has(bytes.toString('latin1'), '#BBX INFO proto=1 layout=4 recsize=40 capacity=3251 ', 'the fixture');
  const s = await session(null, {});
  const r = await openFile(s, 'v4.txt', bytes);
  eq([r.level, r.csv, r.image, r.dumpRows, r.rows, r.sessions], ['good', 'verified', 'verified', '69', '78', '2'], 'verdict');
  has(r.verdict, 'The chip image was dumped after the log and holds 9 more records (#70 at 15:02:36 to #78 at 15:02:44)', 'the records only the chip image has');
  const csv = await saved(s, '.csv'), ours = pythonCsv('v4', bytes);
  sameBytes(csv.bytes, ours.csv, 'the saved .csv against tools/blackbox.py parse');
  const lines = csv.bytes.toString('latin1').trimEnd().split('\n');
  eq([lines.length, lines[0].split(',').length, lines[78].split(',').length], [79, 28, 28], 'header and 78 rows of 28 cells');
  const py = pythonImage(path.join(TMP, 'v4-out', 'v4.bin')), js = await s.page.evaluate(() => { const k = window.blackbox.app.model.chip; return k && [k.layout, k.history.length, k.ptr.seq]; });
  eq(js, [4, py.history, py.seq], 'the chip image: layout 4, read as tools/blackbox.py reads it');
  // rows with no header in front of them: 28 cells are the old columns
  const late = Buffer.from(lines.slice(1, 6).join('\n') + '\n', 'latin1');
  const r2 = await openFile(s, 'late.txt', late);
  eq([r2.rows, r2.sessions], ['5', '1'], 'five rows of the old columns with no header line');
  eq(s.errors, [], 'script errors');
});

test('open a capture that was cut short, and ones with a flipped bit: called damaged, in words', async () => {
  const st = await stockGrab();
  const s = await session(null, {});
  const bytes = st.txt.bytes, text = bytes.toString('latin1');
  const csvAt = text.indexOf('#BBX CSV BEGIN'), csvEnd = text.indexOf('#BBX CSV END'), rawAt = text.indexOf('#BBX RAW BEGIN');

  let r = await openFile(s, 'cut.txt', bytes.subarray(0, csvAt + Math.floor((csvEnd - csvAt) / 2)));
  eq([r.level, r.csv, r.image], ['bad', 'damaged', 'none'], 'capture cut off in the middle of the log');
  has(r.label, 'DAMAGED', 'label');
  has(r.verdict, 'it stops before its end line', 'reason');
  ok(+r.rows > 10, 'the rows that are there are still shown: ' + r.rows);
  has(r.verdict, 'newest records', 'says which end is missing');

  r = await openFile(s, 'cut2.txt', bytes.subarray(0, rawAt + 30000));
  eq([r.level, r.csv, r.image, r.label], ['warn', 'verified', 'partial', 'VERIFIED, WITH A WARNING'], 'capture cut off in the middle of the chip image');
  has(r.verdict, 'chip image is NOT complete', 'reason');

  const flipped = Buffer.from(bytes);
  let at = csvAt + 2000;                                         // a digit in a row (not an empty cell)
  while (!(text[at - 1] === ',' && /\d/.test(text[at]))) at++;
  flipped[at] ^= 0x01;
  r = await openFile(s, 'flip.txt', flipped);
  eq([r.level, r.csv, r.image], ['bad', 'damaged', 'verified'], 'one bit flipped in a CSV row');
  has(r.verdict, 'checksum does not match', 'reason');

  const flipped2 = Buffer.from(bytes);
  flipped2[text.indexOf('\n', rawAt + 20000) + 20] ^= 0x04;      // a hex digit of a raw line
  r = await openFile(s, 'flip2.txt', flipped2);
  eq([r.level, r.csv, r.image], ['warn', 'verified', 'partial'], 'one bit flipped in a raw line');
  has(r.verdict, '4,095 of 4,096 lines arrived intact', 'reason');

  const flipped3 = Buffer.from(bytes);
  const endLine = text.indexOf('crc32=', csvEnd) + 6;
  flipped3[endLine] = flipped3[endLine] === 0x30 ? 0x31 : 0x30;  // the checksum itself
  r = await openFile(s, 'flip3.txt', flipped3);
  eq([r.level, r.csv], ['bad', 'damaged'], 'a damaged END line');
  eq(s.errors, [], 'script errors');
});

test('open other files: the legacy fixture, a bare .csv, a chip image, and something that is not a log', async () => {
  const st = await stockGrab();
  const s = await session(null, {});
  let r = await openFile(s, 'legacy_capture.txt', fs.readFileSync(path.join(FIXTURES, 'legacy_capture.txt')));
  eq([r.level, r.csv, r.old, r.rows, r.sessions, r.label], ['warn', 'unverified', '1', '61', '2', 'UNVERIFIED (old firmware)'], 'the legacy fixture');
  eq(r.saves, ['all', '.txt', '.csv'], 'what can be saved from it');

  r = await openFile(s, 'log.csv', st.csv.bytes);
  eq([r.level, r.csv, r.rows, r.label], ['warn', 'unverified', String(ref.analyse(st.csv.bytes).rows.length), 'UNVERIFIED (no checksum)'], 'a bare CSV');
  has(r.verdict, 'A plain CSV file carries no checksum', 'reason');
  eq(r.saves, ['.csv'], 'what can be saved from it');
  sameBytes((await saved(s, '.csv')).bytes, st.csv.bytes, 'a bare CSV comes out as it went in');

  const holed = Buffer.from(st.csv.bytes.toString('latin1').split('\n').filter((l, i) => i !== 30).join('\n'), 'latin1');
  r = await openFile(s, 'holed.csv', holed);
  eq([r.level, r.csv], ['bad', 'damaged'], 'a CSV with a row missing');
  has(r.verdict, 'FAILED: the record numbers jump in 1 place', 'reason');

  await s.page.setInputFiles('#fileInput', { name: 'image.bin', mimeType: 'application/octet-stream', buffer: st.bin.bytes });
  await s.page.waitForSelector('#fileNote:not([hidden])');
  has(await s.page.evaluate(() => document.getElementById('fileNote').textContent), 'tools/blackbox.py decode', 'a chip image is pointed at the decoder');
  await s.page.setInputFiles('#fileInput', { name: 'notes.txt', mimeType: 'text/plain', buffer: Buffer.from('shopping list\nmilk\n') });
  await s.page.waitForFunction(() => document.getElementById('fileNote').textContent.includes('notes.txt'));
  has(await s.page.evaluate(() => document.getElementById('fileNote').textContent), 'does not look like', 'a file that is no log');
  eq(s.errors, [], 'script errors');
});

test('numbers are read strictly: an empty cell is "no data", lambda 0.00 is no reading, junk is flagged', async () => {
  const header = 'seq,session,time,ecu_err,rpm,oil_psi,oil_C,clt_C,map_kPa,tps,lambda,lambda_tgt,batt_V,inj_duty,fuel_sender,fuel_calc,pack_A,cell_min_V,batt_C,pdme_C,pdml_C,pdme_A,pdml_A,pdm_event,event_A,roof_sw,alarm_hex,alarms';
  const row = (seq, o) => [seq, 1, o.time || '10:00:0' + seq, 0, o.rpm, o.oil, 90, 80, 50, 10, o.lambda || '0.95', '0.88', o.batt || '13.8', 10, 50, 50, 1, '3.30', 20, o.pdme === undefined ? 40 : o.pdme, 30, 5, 5, '', '', 0, '0x0000000000', ''].join(',');
  const csv = [header,
    row(1, { rpm: 3000, oil: 45 }),
    row(2, { rpm: 3100, oil: '', pdme: '' }),          // no oil reading, PDM-E silent
    row(3, { rpm: 3200, oil: '4x', lambda: '0.00' }),  // junk in a cell; lambda not reading
    row(4, { rpm: '0x1F', oil: 40, batt: '1e1' }),     // things Number() would swallow
    row(5, { rpm: 900, oil: 38 })
  ].join('\n') + '\n';
  const s = await session(null, {});
  const r = await openFile(s, 'strict.csv', Buffer.from(csv));
  eq(r.rows, '5', 'rows');
  has(r.verdict, '3 values could not be read as numbers', 'junk is counted, not guessed at');
  const stats = await s.page.evaluate(() => Object.fromEntries(Array.from(document.querySelectorAll('#sessions [data-stat]')).map((d) => [d.dataset.stat, d.dataset.value])));
  eq(stats, { maxRpm: '3200', minOilRunning: '38', maxClt: '80', maxOilT: '90', minBatt: '13.8' }, 'extremes skip empty and unreadable cells (an empty oil pressure is not 0 psi)');
  const last = await s.page.evaluate(() => Array.from(document.querySelectorAll('#lastWrap tr.rec')).map((tr) => Array.from(tr.cells).map((c) => c.innerText.replace(/\s+/g, ' ').trim())));
  eq([last[1][3], last[2][7]], ['–', '–'], 'an empty cell and lambda 0.00 are shown as a dash');
  await s.page.click('#tableBox > summary');
  await s.page.waitForSelector('#fullTable tbody tr');
  const flagged = await s.page.evaluate(() => Array.from(document.querySelectorAll('#fullTable td.badcell')).map((td) => td.textContent));
  eq(flagged.sort(), ['0x1F', '1e1', '4x'], 'unreadable cells are marked in the table');
  eq(s.errors, [], 'script errors');
});

test('a browser with neither interface: says so plainly, and saved logs still open', async () => {
  const st = await stockGrab();
  const s = await session(null, { fake: { serial: false, usb: false } });
  eq(await s.page.isDisabled('#btnConnect'), true, 'Connect is disabled');
  has(await s.page.evaluate(() => document.getElementById('unsupported').innerText), 'cannot talk to USB devices', 'the reason');
  const r = await openFile(s, st.txt.name, st.txt.bytes);
  eq([r.level, r.csv, r.image], ['good', 'verified', 'verified'], 'files still open');
  eq(s.errors, [], 'script errors');
});

test('at 360 px wide: nothing runs off the side, controls are real and labelled, status is announced', async () => {
  const st = await stockGrab();
  const s = await session(null, { context: { viewport: { width: 360, height: 740 }, deviceScaleFactor: 2, isMobile: true, hasTouch: true, userAgent: ANDROID_UA }, fake: {} });
  await openFile(s, st.txt.name, st.txt.bytes);
  const page = s.page;
  const facts = await page.evaluate(() => {
    const wide = [];
    const vw = document.documentElement.clientWidth;
    for (const el of document.querySelectorAll('main *')) {
      const r = el.getBoundingClientRect();
      if (r.width && r.right > vw + 1 && !el.closest('.scroll') && !el.closest('svg')) wide.push(el.tagName + '#' + el.id + '.' + el.className);
    }
    const unlabelled = Array.from(document.querySelectorAll('input:not([type=file]), select, progress')).filter((el) => !(el.labels && el.labels.length) && !el.getAttribute('aria-label') && !el.getAttribute('aria-labelledby')).map((el) => el.id);
    const small = Array.from(document.querySelectorAll('button')).filter((b) => b.offsetParent && b.getBoundingClientRect().height < 44).map((b) => b.id || b.textContent);
    const status = document.getElementById('status');
    return {
      scroll: [document.documentElement.scrollWidth, vw], wide, unlabelled, small,
      live: [status.getAttribute('role'), status.getAttribute('aria-live')],
      fakeButtons: document.querySelectorAll('[onclick], a[href="#"], div[role=button]').length,
      svgWidths: Array.from(document.querySelectorAll('#charts svg')).map((g) => Math.round(g.getBoundingClientRect().width)),
      font: parseFloat(getComputedStyle(document.body).fontSize)
    };
  });
  ok(facts.scroll[0] <= facts.scroll[1], 'the page is ' + facts.scroll[0] + ' px wide in a ' + facts.scroll[1] + ' px window');
  eq(facts.wide, [], 'elements that stick out past the right edge');
  eq(facts.unlabelled, [], 'controls without a label');
  eq(facts.small, [], 'buttons smaller than a fingertip');
  eq(facts.live, ['status', 'polite'], 'the status line is a live region');
  eq(facts.fakeButtons, 0, 'things that only pretend to be buttons');
  ok(facts.font >= 16, 'body text is ' + facts.font + ' px');
  ok(facts.svgWidths.length === 7 && facts.svgWidths.every((w) => w > 250 && w <= 360), 'chart widths: ' + facts.svgWidths);
  // a finger on a chart reads a value
  const box = await page.locator('#charts figure.panel svg').nth(1).boundingBox();
  await page.evaluate(() => document.getElementById('chartSec').scrollIntoView());
  const box2 = await page.locator('#charts figure.panel svg').nth(1).boundingBox();
  await page.touchscreen.tap(box2.x + box2.width * 0.6, box2.y + box2.height / 2);
  ok(/^\d+$/.test(await page.evaluate(() => document.getElementById('readout').dataset.seq)), 'a tap on a chart did not bring up a reading (first box ' + JSON.stringify(box) + ')');
  eq(s.errors, [], 'script errors');
});

test('offline: after one visit the service worker serves the page with the server gone; it keeps only its own files and picks up changes', async () => {
  const files = () => Object.fromEntries(['index.html', 'sw.js', 'manifest.webmanifest', 'icon.svg', 'icon-192.png', 'icon-512.png', 'icon-maskable-512.png'].map((f) => [f, fs.readFileSync(path.join(PAGE_DIR, f))]));
  const types = { html: 'text/html; charset=utf-8', js: 'text/javascript', webmanifest: 'application/manifest+json', svg: 'image/svg+xml', png: 'image/png', txt: 'text/plain' };
  let served = files();
  const hits = [];
  const serve = (port) => new Promise((resolve) => {
    const srv = http.createServer((req, res) => {
      const name = decodeURIComponent(req.url.split('?')[0]).replace(/^\//, '') || 'index.html';
      hits.push(name);
      if (name === 'other.txt') { res.writeHead(200, { 'content-type': types.txt }); res.end('not part of the page'); return; }
      if (!served[name]) { res.writeHead(404); res.end(); return; }
      res.writeHead(200, { 'content-type': types[name.split('.').pop()], 'cache-control': 'no-cache' });
      res.end(served[name]);
    });
    srv.listen(port || 0, '127.0.0.1', () => resolve(srv));
  });
  const stop = (srv) => new Promise((resolve) => { srv.closeAllConnections(); srv.close(resolve); });

  let srv = await serve(0);
  const port = srv.address().port, origin = 'http://127.0.0.1:' + port;
  const s = await session(null, { url: origin + '/', allowOrigin: origin });
  const page = s.page;
  await page.evaluate(() => navigator.serviceWorker.ready);
  await page.waitForFunction(() => !!navigator.serviceWorker.controller, null, { timeout: 15000 });
  const kept = () => page.evaluate(async () => ({ caches: await caches.keys(), files: (await (await caches.open('gauge-blackbox-page')).keys()).map((r) => new URL(r.url).pathname).sort() }));
  const want = { caches: ['gauge-blackbox-page'], files: ['/icon-192.png', '/icon-512.png', '/icon-maskable-512.png', '/icon.svg', '/index.html', '/manifest.webmanifest'] };
  eq(await kept(), want, 'what the service worker keeps');
  eq(await page.evaluate(() => fetch('other.txt').then((r) => r.text())), 'not part of the page', 'other requests pass straight through');
  eq(await kept(), want, 'nothing else is ever kept');

  await stop(srv);                                    // no signal
  await page.reload();
  await page.waitForFunction(() => !!window.blackbox);
  eq(await page.title(), 'Gauge black box', 'the page opens with the server gone');
  const st = await stockGrab();
  const r = await openFile(s, st.txt.name, st.txt.bytes);
  eq([r.level, r.csv, r.image], ['good', 'verified', 'verified'], 'and reads a saved capture offline');
  eq(await page.evaluate(() => fetch('other.txt').then(() => 'answered', () => 'failed')), 'failed', 'what was never kept is not there offline');

  // the page changes on the server: the open page is told, and a reload shows the new one
  served = files();
  served['index.html'] = Buffer.from(served['index.html'].toString('utf8').replace('<title>Gauge black box</title>', '<title>Gauge black box v2</title>'));
  srv = await serve(port);
  await page.reload();
  await page.waitForFunction(() => !!window.blackbox);
  eq(await page.title(), 'Gauge black box', 'the kept copy is shown at once');
  await page.waitForSelector('#updateNote:not([hidden])', { timeout: 15000 });
  await page.click('#btnReload');
  await page.waitForFunction(() => document.title === 'Gauge black box v2', null, { timeout: 15000 });
  await stop(srv);
  eq(s.outside, [], 'requests to anywhere but the page\'s own address');
  ok(s.requests.every((u) => u.startsWith(origin + '/') || /^(blob|data):/.test(u)), 'requests to anywhere but the page\'s own address: ' + s.requests.filter((u) => !u.startsWith(origin + '/')));
  eq(s.errors, [], 'script errors');
});

test('opened from disk: no service worker, nothing fetched from anywhere, manifest and icons in place', async () => {
  const s = await session(null, {});
  eq(await s.page.evaluate(() => navigator.serviceWorker ? navigator.serviceWorker.getRegistrations().then((r) => r.length, () => 0) : 0), 0, 'service workers registered from file://');
  const html = fs.readFileSync(path.join(PAGE_DIR, 'index.html'), 'utf8');
  const urls = (html.match(/(?:src|href)\s*=\s*"[^"]*"/g) || []).map((m) => m.replace(/^[^"]*"|"$/g, ''));
  eq(urls.filter((u) => /^(https?:)?\/\//.test(u)), [], 'addresses the page would load from');
  ok(!/@import|url\(\s*['"]?https?:/.test(html), 'the stylesheet loads something from elsewhere');
  eq((html.match(/<script\b[^>]*\bsrc=/g) || []).length + (html.match(/<link\b[^>]*rel="stylesheet"/g) || []).length, 0, 'external scripts or stylesheets');
  const manifest = JSON.parse(fs.readFileSync(path.join(PAGE_DIR, 'manifest.webmanifest'), 'utf8'));
  for (const icon of manifest.icons) ok(fs.existsSync(path.join(PAGE_DIR, icon.src)), 'manifest icon missing: ' + icon.src);
  ok(manifest.icons.some((i) => i.sizes === '192x192') && manifest.icons.some((i) => i.sizes === '512x512'), 'manifest needs 192 and 512 px icons');
  eq(fs.readFileSync(path.join(REPO, 'docs', '.nojekyll')).length, 0, 'docs/.nojekyll is an empty file');
  // the page's own guard against the two things it must never do
  const guard = await s.page.evaluate(() => { try { return String(window.blackbox && 1); } catch (e) { return String(e); } });
  eq(guard, '1', 'page hook');
  eq(s.requests.filter((u) => !/^(file|blob|data|about):/.test(u)), [], 'requests');
  eq(s.errors, [], 'script errors');
});

test('screenshots: phone and laptop, light and dark, with a real multi-session log', async () => {
  const st = await stockGrab();
  fs.mkdirSync(SHOTS, { recursive: true });
  const shots = [];
  for (const [device, context] of [
    ['phone', { viewport: { width: 390, height: 844 }, deviceScaleFactor: 2, isMobile: true, hasTouch: true, userAgent: ANDROID_UA }],
    ['laptop', { viewport: { width: 1280, height: 800 }, deviceScaleFactor: 2 }]
  ]) {
    for (const scheme of ['light', 'dark']) {
      const s = await session(null, { context: Object.assign({ colorScheme: scheme }, context), fake: {} });
      const page = s.page;
      await openFile(s, st.txt.name, st.txt.bytes);
      const shoot = async (what, id, prepare) => {
        await page.evaluate((x) => { document.getElementById(x).scrollIntoView({ block: 'start' }); window.scrollBy(0, -8); }, id);
        if (prepare) await prepare();
        const file = path.join(SHOTS, device + '-' + scheme + '-' + what + '.png');
        await page.screenshot({ path: file });
        shots.push(file);
      };
      await shoot('summary', 'result');
      await shoot('last-moments', 'lastSec');
      await shoot('sessions', 'sessSec');
      await shoot('charts', 'chartSec', async () => {
        const box = await page.locator('#charts figure.panel svg').nth(1).boundingBox();
        if (device === 'phone') await page.touchscreen.tap(box.x + box.width * 0.72, box.y + box.height / 2);
        else await page.mouse.move(box.x + box.width * 0.72, box.y + box.height / 2);
      });
      await shoot('charts-2', 'charts', async () => { await page.evaluate(() => window.scrollBy(0, 760)); });
      await page.evaluate(() => window.scrollTo(0, 0));
      const full = path.join(SHOTS, device + '-' + scheme + '-full.png');
      await page.screenshot({ path: full, fullPage: true });
      shots.push(full);
      eq(s.errors, [], 'script errors');
      await teardown();
    }
  }
  for (const f of shots) ok(fs.statSync(f).size > 20000, 'screenshot looks empty: ' + f);
  console.log('      screenshots: ' + SHOTS + ' (' + shots.length + ' files)');
});

// ================================================ run them ==================================================

(async () => {
  if (ARGS.includes('--list')) { for (const t of tests) console.log(t.name); return 0; }
  const why = ensureSim();
  if (why) { console.log('FAIL: the virtual gauge could not be built - ' + why); return 1; }
  try {
    browser = await chromium.launch();
  } catch (e) {
    console.log('SKIP: Playwright is installed but its Chromium would not start (' + String(e.message).split('\n')[0] + ').');
    return 0;
  }
  const chosen = tests.filter((t) => !ONLY || t.name.toLowerCase().includes(ONLY.toLowerCase()))
    .filter((t, i) => i % +PART[2] === +PART[1] - 1);
  const t0 = Date.now();
  let passed = 0;
  const failed = [];
  for (const t of chosen) {
    const t1 = Date.now();
    try {
      await t.fn();
      passed++;
      console.log('ok    ' + t.name + '  (' + ((Date.now() - t1) / 1000).toFixed(1) + ' s)');
    } catch (e) {
      failed.push(t.name);
      console.log('FAIL  ' + t.name + '\n      ' + (e instanceof Failure ? e.message : String(e && e.stack || e)).split('\n').join('\n      '));
    }
    await teardown();
  }
  await browser.close();
  console.log('\nweb page tests: ' + passed + ' passed, ' + failed.length + ' failed, ' + (tests.length - chosen.length) + ' not run  (' + ((Date.now() - t0) / 1000).toFixed(0) + ' s)');
  return failed.length ? 1 : 0;
})().then((code) => {
  try { fs.rmSync(TMP, { recursive: true, force: true }); } catch (e) { /* leave it */ }
  process.exit(code);
}, (e) => {
  console.log('FAIL: the test run itself broke - ' + (e && e.stack || e));
  process.exit(1);
});
