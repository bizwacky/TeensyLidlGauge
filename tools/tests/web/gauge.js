'use strict';
// The gauges the page is tested against, as seen from Node.
//
//   SimGauge      - the virtual gauge (tools/sim: this firmware's own logger and console) running in "serve" mode
//                   as a child process; its stdin/stdout are the USB cable.
//   LegacyGauge   - a gauge on the firmware from before the "#BBX" format, replayed from the capture in
//                   tools/tests/fixtures/legacy_capture.txt: 'i' gets that firmware's help text, 'l' gets the
//                   fixture's dump, 1 Hz status lines and all.
//   ScriptedGauge - says exactly what a test tells it to (a gauge with no memory chip, a gauge that never answers).
//
// All three have the same shape: onData(bytes) is called with whatever the gauge sends, write(bytes) is what the
// host sends, pause()/resume() stop and restart the host taking data, close() ends it.

const { spawn, spawnSync } = require('child_process');
const fs = require('fs');
const path = require('path');

const REPO = path.resolve(__dirname, '..', '..', '..');
const SIM = path.join(REPO, 'tools', 'sim', 'build', 'sim');
const FIXTURES = path.join(REPO, 'tools', 'tests', 'fixtures');

// Build the virtual gauge if it is not there yet. Returns null, or the reason it could not be built.
function ensureSim() {
  if (fs.existsSync(SIM)) return null;
  const r = spawnSync('bash', [path.join(REPO, 'tools', 'sim', 'build.sh')], { cwd: REPO, encoding: 'utf8' });
  if (r.status !== 0 || !fs.existsSync(SIM)) return 'tools/sim/build.sh failed:\n' + (r.stderr || r.stdout || String(r.error));
  return null;
}

// One power cycle of the virtual gauge, start to finish (no serve): returns what it printed.
function simRun(args) {
  const r = spawnSync(SIM, args, { cwd: REPO, maxBuffer: 64 << 20 });
  if (r.status !== 0) throw new Error('sim ' + args.join(' ') + ' failed: ' + (r.stderr || r.error));
  return r.stdout;
}

// A chip image made by one or more power cycles; each entry of 'cycles' is the list of steps of one.
function makeImage(file, cycles) {
  cycles.forEach((steps, i) => simRun((i ? ['--image', file] : []).concat(['--save', file, '--no-debug'], steps)));
  return file;
}

class SimGauge {
  // opt: image (chip image to boot from), save (where the chip image goes when the gauge is closed),
  //      steps (before serve, e.g. ['clock:14:20:00']), speed (gauge seconds per wall second), debug (1 Hz chatter)
  constructor(opt) {
    this.opt = Object.assign({ steps: [], speed: 1, debug: true }, opt);
    this.onData = null;
    this.stderr = '';
    this.exited = null;
  }
  start() {
    const o = this.opt;
    const args = [];
    if (o.image) args.push('--image', o.image);
    if (o.save) args.push('--save', o.save);
    if (!o.debug) args.push('--no-debug');
    args.push(...o.steps, 'serve:' + o.speed);
    this.child = spawn(SIM, args, { cwd: REPO, stdio: ['pipe', 'pipe', 'pipe'] });
    this.child.stdout.on('data', (b) => { if (this.onData) this.onData(b); });
    this.child.stderr.on('data', (b) => { this.stderr += b; });
    this.child.stdin.on('error', () => {});
    this.exited = new Promise((resolve) => this.child.on('exit', (code, signal) => resolve({ code, signal })));
    return this;
  }
  write(bytes) { if (this.child && this.child.stdin.writable) this.child.stdin.write(Buffer.from(bytes)); }
  // The host stops taking data: the pipe fills, the gauge's own transmit buffer fills, and it sees a stalled reader.
  pause() { this.child.stdout.pause(); }
  resume() { this.child.stdout.resume(); }
  // Unplug the cable and let the gauge finish: it then writes its chip image to opt.save.
  async close() {
    if (!this.child) return null;
    this.child.stdout.resume();
    this.child.stdin.end();
    const timer = setTimeout(() => this.child.kill('SIGKILL'), 5000);
    const how = await this.exited;
    clearTimeout(timer);
    return how;
  }
  kill() { if (this.child) this.child.kill('SIGKILL'); }
}

// ---- a gauge on the previous firmware ---------------------------------------------------------------------
const LEGACY_HELP = 'FRAM console:  l = dump black box as CSV   f = show fuel slots\r\n'
  + '               X then Y = FORMAT (erases fuel record + log)   q = abort dump\r\n';

class LegacyGauge {
  // opt.mangle(lines, attempt) may return a changed list of dump lines (to lose a row in transit, say).
  constructor(opt) {
    this.opt = opt || {};
    this.onData = null;
    const raw = fs.readFileSync(path.join(FIXTURES, 'legacy_capture.txt'));
    const lines = [];
    for (let at = 0; at < raw.length;) {
      const nl = raw.indexOf(10, at);
      const end = nl < 0 ? raw.length : nl + 1;
      lines.push(raw.subarray(at, end));
      at = end;
    }
    const find = (text, from) => lines.findIndex((l, i) => i >= (from || 0) && l.includes(text));
    const scan = find('log: scanning ring'), done = find('log: dump done');
    const firstBlock = find('[ECU ]');
    this.boot = Buffer.concat(lines.slice(0, firstBlock));
    this.status = Buffer.concat(lines.slice(firstBlock, find('[ECU ]', firstBlock + 1)));      // one 1 Hz block
    this.dump = lines.slice(scan, done + 1);                                                   // 'l' ... "log: dump done"
    this.attempts = 0;
    this.sending = false;
    this.paused = false;
    this.keys = '';
  }
  start() {
    this._emit(this.boot);
    this.timer = setInterval(() => { if (!this.sending) this._emit(this.status); }, 1000);
    return this;
  }
  _emit(bytes) { if (this.onData && !this.closed) this.onData(Buffer.from(bytes)); }
  write(bytes) {
    for (const b of Buffer.from(bytes)) {
      const key = String.fromCharCode(b);
      this.keys += key;
      if (key === '\r' || key === '\n') continue;
      if (this.sending) { this.aborted = true; continue; }          // any key aborts a running dump
      if (key === 'l' || key === 'L') this._dump();
      else this._emit(LEGACY_HELP);                                  // 'i', 'r', 'q' with nothing running: it knows none of them
    }
  }
  async _dump() {
    this.sending = true;
    this.aborted = false;
    let lines = this.dump;
    if (this.opt.mangle) lines = this.opt.mangle(lines.slice(), ++this.attempts) || lines;
    for (let i = 0; i < lines.length && !this.closed; i += 7) {
      if (this.aborted) { this._emit('log: dump ABORTED\n'); break; }
      this._emit(Buffer.concat(lines.slice(i, i + 7)));
      await new Promise((r) => setTimeout(r, 3));
    }
    this.sending = false;
  }
  pause() {}
  resume() {}
  async close() { this.closed = true; clearInterval(this.timer); return { code: 0 }; }
  kill() { this.close(); }
}

// ---- a gauge that says what it is told to -----------------------------------------------------------------
class ScriptedGauge {
  // answers: { i: '...', l: '...' } - text sent 60 ms after that key arrives; chatter: text sent once a second
  constructor(opt) {
    this.opt = Object.assign({ answers: {}, chatter: '', boot: '' }, opt);
    this.onData = null;
    this.keys = '';
  }
  start() {
    if (this.opt.boot) this._emit(this.opt.boot);
    if (this.opt.chatter) this.timer = setInterval(() => this._emit(this.opt.chatter), 1000);
    return this;
  }
  _emit(text) { if (this.onData && !this.closed) this.onData(Buffer.from(text, 'latin1')); }
  write(bytes) {
    for (const b of Buffer.from(bytes)) {
      const key = String.fromCharCode(b);
      this.keys += key;
      const answer = this.opt.answers[key];
      if (answer !== undefined) setTimeout(() => this._emit(typeof answer === 'function' ? answer(this) : answer), 60);
    }
  }
  pause() {}
  resume() {}
  async close() { this.closed = true; clearInterval(this.timer); return { code: 0 }; }
  kill() { this.close(); }
}

module.exports = { REPO, SIM, FIXTURES, ensureSim, simRun, makeImage, SimGauge, LegacyGauge, ScriptedGauge, LEGACY_HELP };
