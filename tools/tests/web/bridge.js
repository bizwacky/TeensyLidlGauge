'use strict';
// The cable. Joins a gauge (gauge.js) to the fake navigator.serial / navigator.usb inside a page (fakes.js), and
// keeps the record the tests judge the page by:
//
//   fromGauge   every byte the gauge sent, untouched
//   toPage      every byte handed to the page (the same, unless a test damages or drops something on the way)
//   keys        every byte the page sent, with when, and whether a dump was running at that moment
//   faults      rules the page broke: a byte that is not i/l/r/q, a key while a dump runs, keys too close together
//
// What a test can do to the cable: tamper with lines in transit (opt.tamper), stop taking data for a while
// (stall), pull it out (unplug).

const installFakes = require('./fakes.js');

const ALLOWED = new Set(['i', 'l', 'r', 'q']);
const KEY_GAP_MS = 100;            // docs/FRAM_BLACKBOX.md: "Keys: one at a time, 100 ms or more apart"
const END_MARKS = ['#BBX CSV END', '#BBX RAW END', 'log: dump ', 'log: empty'];

class Bridge {
  // opt.fake    - config for fakes.js (granted, chooser, share, serial:false ...)
  // opt.tamper  - function(line: Buffer, ctx) -> Buffer | null; called for every whole line on its way to the page.
  //               ctx = { block: 'csv' | 'raw' | null, nth (1 = the first such dump), index (line within the block) }
  // opt.dropKey - function(key, n) -> true to lose that key on its way to the gauge (n = how many keys came before)
  // opt.failKey - function(key, n) -> true to make the page's write of that key fail (the key is lost as well)
  constructor(page, gauge, opt) {
    this.page = page;
    this.gauge = gauge;
    this.opt = opt || {};
    this.fromGauge = [];
    this.toPage = [];
    this.keys = [];
    this.faults = [];
    this.opens = [];
    this.open = false;
    this.dumpRunning = false;
    this.tail = '';
    this.backlog = [];
    this.partial = Buffer.alloc(0);
    this.ctx = { block: null, nth: 0, index: 0, csv: 0, raw: 0 };
    this.chain = Promise.resolve();
    this.unplugged = false;
  }

  async attach() {
    await this.page.exposeFunction('__bbxHost', (op, arg) => this._fromPage(op, arg));
    await this.page.addInitScript(installFakes, this.opt.fake || {});
    this.gauge.onData = (bytes) => this._fromGauge(bytes);
    return this;
  }

  // Swap in another gauge (the car was switched off and on, or a different car).
  setGauge(gauge) {
    this.gauge = gauge;
    gauge.onData = (bytes) => this._fromGauge(bytes);
  }

  _fromPage(op, arg) {
    if (op === 'open') {
      this.opens.push(arg);
      this.open = true;
      // What the gauge said while nobody was listening: a real port hands over the tail of it on opening.
      const stale = Buffer.concat(this.backlog).subarray(-2048);
      this.backlog = [];
      if (stale.length) this._deliver(stale);
    } else if (op === 'close') {
      this.open = false;
    } else if (op === 'tx') {
      const now = Date.now();
      if (arg.length !== 1) this.faults.push('the page sent ' + arg.length + ' bytes in one write: ' + JSON.stringify(arg));
      for (const code of arg) {
        const key = String.fromCharCode(code);
        const last = this.keys[this.keys.length - 1];
        if (!ALLOWED.has(key)) this.faults.push('the page sent a byte it must never send: ' + JSON.stringify(key) + ' (0x' + code.toString(16) + ')');
        if (this.dumpRunning && key !== 'q') this.faults.push('the page sent ' + JSON.stringify(key) + ' while a dump was running');
        if (last && now - last.at < KEY_GAP_MS) this.faults.push('keys ' + JSON.stringify(last.key) + ' and ' + JSON.stringify(key) + ' only ' + (now - last.at) + ' ms apart');
        const failed = !!this.opt.failKey && this.opt.failKey(key, this.keys.length);
        const lost = failed || (!!this.opt.dropKey && this.opt.dropKey(key, this.keys.length));
        this.keys.push({ key, at: now, duringDump: this.dumpRunning, lost, failed });
        if (failed) throw new Error('the write failed');      // the page's write() rejects; the link itself stays up
        if (lost) continue;
        if (key === 'l' || key === 'r') this.dumpRunning = true;
        if (key === 'q') this.dumpRunning = false;           // the deliberate abort: whatever ran is over
        if (!this.unplugged) this.gauge.write(Buffer.from([code]));
      }
    }
    return null;
  }

  _fromGauge(bytes) {
    this.fromGauge.push(bytes);
    // Has the dump ended? (looked for in what the gauge really said, whatever happens to it on the way)
    const text = this.tail + bytes.toString('latin1');
    if (END_MARKS.some((m) => text.includes(m))) this.dumpRunning = false;
    this.tail = text.slice(-24);
    if (this.unplugged) return;
    if (!this.open) { this.backlog.push(bytes); return; }
    if (!this.opt.tamper) { this._deliver(bytes); return; }

    // Tampering works on whole lines; the page still gets them cut up every which way (fakes.js).
    let buf = Buffer.concat([this.partial, bytes]), at = 0;
    const out = [];
    for (;;) {
      const nl = buf.indexOf(10, at);
      if (nl < 0) break;
      const line = buf.subarray(at, nl + 1);
      at = nl + 1;
      const text1 = line.toString('latin1');
      const c = this.ctx;
      if (text1.includes('#BBX CSV BEGIN')) { c.block = 'csv'; c.nth = ++c.csv; c.index = -1; }
      else if (text1.includes('#BBX RAW BEGIN')) { c.block = 'raw'; c.nth = ++c.raw; c.index = -1; }
      else if (text1.includes('#BBX CSV END') || text1.includes('#BBX RAW END')) { c.block = null; }
      const changed = this.opt.tamper(line, { block: c.block, nth: c.nth, index: c.index, text: text1 });
      if (c.block) c.index++;
      if (changed !== null) out.push(changed === undefined ? line : changed);
    }
    this.partial = Buffer.from(buf.subarray(at));
    if (out.length) this._deliver(Buffer.concat(out));
  }

  _deliver(bytes) {
    this.toPage.push(bytes);
    const b64 = bytes.toString('base64');
    this.chain = this.chain.then(() => this.page.evaluate((x) => window.__bbx.rx(x), b64)).catch(() => {});
  }

  // The host stops taking data for 'ms' (a phone that went to sleep), then carries on.
  async stall(ms) {
    this.gauge.pause();
    await new Promise((r) => setTimeout(r, ms));
    this.gauge.resume();
  }

  // The cable comes out: the gauge is cut off, the page's port dies under it.
  async unplug() {
    this.unplugged = true;
    this.open = false;
    await this.chain;
    await this.page.evaluate(() => window.__bbx.unplug());
  }

  // ...and goes back in (with this.gauge, or one given via setGauge before).
  async plug() {
    this.unplugged = false;
    this.backlog = [];
    this.partial = Buffer.alloc(0);
    await this.page.evaluate(() => window.__bbx.plug());
  }

  // Resolves once everything the gauge has sent so far has reached the page's fake port.
  async flushed() { await this.chain; }

  gaugeBytes() { return Buffer.concat(this.fromGauge); }
  pageBytes() { return Buffer.concat(this.toPage); }
  keyString() { return this.keys.map((k) => k.key).join(''); }
  log() { return this.page.evaluate(() => window.__bbx.log); }
  rig() { return this.page.evaluate(() => ({ reads: window.__bbx.state.reads, delivered: window.__bbx.state.delivered, sizes: window.__bbx.state.sizes, splitCrlf: window.__bbx.state.splitCrlf })); }
}

module.exports = { Bridge };
