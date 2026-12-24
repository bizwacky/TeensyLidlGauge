'use strict';
// The browser side of the test rig. installFakes() is serialised by Playwright (page.addInitScript) and runs
// INSIDE the page before any of the page's own scripts: it replaces navigator.serial and navigator.usb with
// stand-ins whose reads and writes go to a gauge that lives in the Node process (see bridge.js).
//
// The stand-ins are deliberately awkward, the way real ports are:
//   * data arrives in chunks of odd sizes - one byte, a few, thousands - cut mid-line, and ALWAYS cut between a
//     CR and its LF;
//   * the fake USB device looks like a Teensy (vendor 0x16C0; interface 0 = CDC control with an interrupt IN
//     endpoint, interface 1 = CDC data with bulk OUT and bulk IN) and REFUSES claimInterface on the data
//     interface until the control interface has been claimed, which is how Android behaves while its own serial
//     driver still holds the port;
//   * closing a serial port with a stream still locked fails, as it does in Chrome.
//
// Everything the page does to either API is written to window.__bbx.log for the tests to inspect.
//
// It must stay self-contained: no require(), nothing from the enclosing scope.

module.exports = function installFakes(config) {
  const log = [];
  const note = (api, op, more) => { log.push(Object.assign({ api, op, t: performance.now() }, more || {})); };
  const host = (op, arg) => window.__bbxHost(op, arg);          // exposed from Node by bridge.js

  const VENDOR = config.vendorId || 0x16C0, PRODUCT = 0x0483;
  const state = {
    plugged: config.plugged !== false,
    granted: { serial: !!config.granted, usb: !!config.granted },
    buf: new Uint8Array(1 << 16), start: 0, end: 0,       // bytes from the gauge the page has not read yet
    wake: [],                                             // readers waiting for bytes
    turn: 0, reads: 0, delivered: 0, sizes: {}, splitCrlf: 0,
    epoch: 0                                              // goes up on unplug: reads from before it fail
  };

  // ---- the byte queue, and the awkward way it is handed out -------------------------------------------
  const SIZES = [1, 2, 61, 1, 7, 512, 3, 64, 4096, 1, 63, 16384, 5, 1000, 8191, 1, 127, 2048, 9, 300, 1, 1, 33, 16000];

  function push(bytes) {
    const need = state.end - state.start + bytes.length;
    if (state.start + need > state.buf.length) {
      const bigger = new Uint8Array(Math.max(state.buf.length * 2, need + 65536));
      bigger.set(state.buf.subarray(state.start, state.end));
      state.end -= state.start;
      state.start = 0;
      state.buf = bigger;
    }
    state.buf.set(bytes, state.end);
    state.end += bytes.length;
    for (const w of state.wake.splice(0)) w();
  }

  function take(max) {
    const have = state.end - state.start;
    if (!have) return null;
    let n = Math.min(SIZES[state.turn++ % SIZES.length], max, have);
    const view = state.buf.subarray(state.start, state.start + n);
    const cr = view.indexOf(13);
    // never a CR and its LF in one piece: stop right after the CR
    if (cr >= 0 && cr + 1 < n && view[cr + 1] === 10) { n = cr + 1; state.splitCrlf++; }
    else if (cr === n - 1 && state.start + n < state.end && state.buf[state.start + n] === 10) state.splitCrlf++;
    const out = state.buf.slice(state.start, state.start + n);       // a fresh array each time, as a real port gives
    state.start += n;
    state.reads++;
    state.delivered += n;
    state.sizes[n] = (state.sizes[n] || 0) + 1;
    return out;
  }

  const lost = () => new DOMException('The device has been lost.', 'NetworkError');

  // The next piece of data, when there is one. 'stop()' lets a cancelled reader out; returns null then.
  async function read(max, stop) {
    const epoch = state.epoch;
    for (;;) {
      if (epoch !== state.epoch || !state.plugged) throw lost();
      if (stop && stop()) return null;
      const piece = take(max);
      if (piece) {
        // every few pieces, let the page's timers and rendering have a turn, as real I/O would
        if (state.reads % 8 === 0) await new Promise((r) => setTimeout(r, 0));
        if (epoch !== state.epoch) throw lost();
        return piece;
      }
      await new Promise((r) => state.wake.push(r));
    }
  }
  const wakeAll = () => { for (const w of state.wake.splice(0)) w(); };

  const needGesture = (what) => {
    if (config.requireGesture !== false && !(navigator.userActivation && navigator.userActivation.isActive)) {
      note('rig', 'no-gesture', { what });
      throw new DOMException('Must be handling a user gesture to show a permission request.', 'SecurityError');
    }
  };
  const nothingChosen = (what) => new DOMException('Failed to execute \'' + what + '\': No device selected.', 'NotFoundError');
  const plain = (x) => JSON.parse(JSON.stringify(x === undefined ? null : x));

  // ---- Web Serial --------------------------------------------------------------------------------------
  class FakeSerialPort extends EventTarget {
    constructor() {
      super();
      this.readable = null;
      this.writable = null;
      this._open = false;
      this._reading = null;                       // { cancelled } of the readable now on offer
    }
    getInfo() { return { usbVendorId: VENDOR, usbProductId: PRODUCT }; }
    async open(options) {
      note('serial', 'open', { options: plain(options) });
      if (!state.plugged) throw lost();
      if (this._open) throw new DOMException('The port is already open.', 'InvalidStateError');
      if (config.openFails) throw new DOMException('Failed to open serial port.', 'NetworkError');
      this._open = true;
      this._newReadable();
      this.writable = new WritableStream({
        async write(chunk) {
          if (!state.plugged) throw lost();
          note('serial', 'write', { bytes: Array.from(chunk) });
          await host('tx', Array.from(chunk));
        }
      });
      await host('open', 'serial');
    }
    _newReadable() {
      const port = this, mine = { cancelled: false };
      port._reading = mine;
      port.readable = new ReadableStream({
        async pull(controller) {
          let piece;
          try {
            piece = await read(65536, () => mine.cancelled);
          } catch (e) {
            if (port._reading === mine) port.readable = null;       // a lost device: Chrome leaves 'readable' null
            controller.error(e);
            return;
          }
          if (piece) controller.enqueue(piece);
        },
        cancel() {
          // Chrome forgets a cancelled stream; an open port then offers a new one.
          mine.cancelled = true;
          wakeAll();
          if (port._reading === mine) { port.readable = null; if (port._open && state.plugged) port._newReadable(); }
        }
      }, { highWaterMark: 0 });
    }
    async setSignals(signals) { note('serial', 'setSignals', { signals: plain(signals) }); if (!this._open) throw new DOMException('The port is closed.', 'InvalidStateError'); }
    async getSignals() { return { dataCarrierDetect: false, clearToSend: false, ringIndicator: false, dataSetReady: false }; }
    async close() {
      note('serial', 'close', { readableLocked: !!(this.readable && this.readable.locked), writableLocked: !!(this.writable && this.writable.locked) });
      if (!this._open) throw new DOMException('The port is already closed.', 'InvalidStateError');
      if ((this.readable && this.readable.locked) || (this.writable && this.writable.locked)) {
        note('rig', 'close-with-locked-stream');
        throw new TypeError('Cannot close a port while one of its streams is locked');
      }
      this._open = false;
      if (this._reading) this._reading.cancelled = true;
      this.readable = null;
      this.writable = null;
      wakeAll();
      await host('close', 'serial');
    }
    async forget() { state.granted.serial = false; }
  }
  const port = new FakeSerialPort();

  class FakeSerial extends EventTarget {
    async requestPort(options) {
      note('serial', 'requestPort', { options: plain(options) });
      needGesture('requestPort');
      const filtered = !!(options && options.filters && options.filters.length);
      const matches = !filtered || options.filters.some((f) => f.usbVendorId === VENDOR);
      if (config.chooser === 'cancel' || !state.plugged || !matches || (config.chooser === 'needs-all' && filtered)) throw nothingChosen('requestPort');
      state.granted.serial = true;
      return port;
    }
    async getPorts() {
      note('serial', 'getPorts');
      return state.granted.serial && state.plugged ? [port] : [];
    }
  }
  const serial = new FakeSerial();

  // ---- WebUSB ------------------------------------------------------------------------------------------
  // A Teensy 4 as USB_SERIAL, high speed: interface 0 = CDC control, interface 1 = CDC data.
  const EP_INT_IN = 2, EP_OUT = 3, EP_IN = 4, PACKET = 512;
  const alt = (cls, sub, proto, endpoints) => ({ alternateSetting: 0, interfaceClass: cls, interfaceSubclass: sub, interfaceProtocol: proto, interfaceName: null, endpoints });
  const control = { interfaceNumber: 0, claimed: false, alternates: [alt(2, 2, 1, [{ endpointNumber: EP_INT_IN, direction: 'in', type: 'interrupt', packetSize: 16 }])] };
  const data = {
    interfaceNumber: 1, claimed: false,
    alternates: [alt(10, 0, 0, [{ endpointNumber: EP_OUT, direction: 'out', type: 'bulk', packetSize: PACKET }, { endpointNumber: EP_IN, direction: 'in', type: 'bulk', packetSize: PACKET }])]
  };
  control.alternate = control.alternates[0];
  data.alternate = data.alternates[0];
  const configuration = { configurationValue: 1, configurationName: null, interfaces: [control, data] };

  const usbState = { reading: 0 };
  const device = {
    usbVersionMajor: 2, usbVersionMinor: 0, usbVersionSubminor: 0,
    deviceClass: 2, deviceSubclass: 0, deviceProtocol: 0,
    vendorId: VENDOR, productId: PRODUCT,
    deviceVersionMajor: 2, deviceVersionMinor: 8, deviceVersionSubminor: 0,
    manufacturerName: 'Teensyduino', productName: 'USB Serial', serialNumber: '1234560',
    configuration: config.usbUnconfigured ? null : configuration,
    configurations: [configuration],
    opened: false,
    async open() {
      note('usb', 'open');
      if (!state.plugged) throw new DOMException('The device was disconnected.', 'NotFoundError');
      if (config.openFails) throw new DOMException('Access denied.', 'SecurityError');
      device.opened = true;
      await host('open', 'usb');
    },
    async close() {
      note('usb', 'close', { controlClaimed: control.claimed, dataClaimed: data.claimed });
      device.opened = false;
      control.claimed = false;
      data.claimed = false;
      state.epoch++;                               // a transfer still waiting is cancelled
      wakeAll();
      if (state.plugged) await host('close', 'usb');
    },
    async forget() { state.granted.usb = false; },
    async reset() { note('usb', 'reset'); },
    async selectConfiguration(value) {
      note('usb', 'selectConfiguration', { value });
      device._need();
      if (value !== 1) throw new DOMException('The configuration value provided is not supported by the device.', 'NotFoundError');
      device.configuration = configuration;
    },
    _need() {
      if (!state.plugged) throw new DOMException('The device was disconnected.', 'NotFoundError');
      if (!device.opened) throw new DOMException('The device must be opened first.', 'InvalidStateError');
    },
    _iface(number) {
      const it = configuration.interfaces.find((x) => x.interfaceNumber === number);
      if (!it || !device.configuration) throw new DOMException('The interface number provided is not supported by the device in its current configuration.', 'NotFoundError');
      return it;
    },
    async claimInterface(number) {
      note('usb', 'claimInterface', { number, controlClaimed: control.claimed });
      device._need();
      const it = device._iface(number);
      // The phone's own serial driver has the port until the CONTROL interface is claimed (Chrome 140+ detaches
      // it then). Claim the data interface first and this is what comes back.
      if (it === data && !control.claimed) {
        note('rig', 'data-claimed-before-control');
        throw new DOMException('Unable to claim interface.', 'NetworkError');
      }
      it.claimed = true;
    },
    async releaseInterface(number) {
      note('usb', 'releaseInterface', { number });
      device._need();
      device._iface(number).claimed = false;
    },
    async selectAlternateInterface(number, setting) {
      note('usb', 'selectAlternateInterface', { number, setting });
      device._need();
      if (!device._iface(number).claimed) throw new DOMException('The specified interface has not been claimed.', 'InvalidStateError');
    },
    async controlTransferOut(setup, payload) {
      const bytes = payload ? Array.from(new Uint8Array(payload.buffer || payload, payload.byteOffset || 0, payload.byteLength)) : [];
      note('usb', 'controlTransferOut', { setup: plain(setup), bytes });
      device._need();
      if (setup.recipient === 'interface' && !device._iface(setup.index & 0xFF).claimed) {
        note('rig', 'control-transfer-to-unclaimed-interface');
        throw new DOMException('The specified interface has not been claimed.', 'InvalidStateError');
      }
      return { status: 'ok', bytesWritten: bytes.length };
    },
    async controlTransferIn(setup, length) {
      note('usb', 'controlTransferIn', { setup: plain(setup), length });
      device._need();
      return { status: 'ok', data: new DataView(new ArrayBuffer(0)) };
    },
    async clearHalt(direction, endpointNumber) { note('usb', 'clearHalt', { direction, endpointNumber }); },
    async transferIn(endpointNumber, length) {
      if (!usbState.reading++) note('usb', 'transferIn', { endpointNumber, length, first: true });
      device._need();
      if (endpointNumber !== EP_IN) { note('rig', 'transferIn-wrong-endpoint', { endpointNumber }); throw new DOMException('The specified endpoint is not part of a claimed and selected alternate interface.', 'NotFoundError'); }
      if (!data.claimed) { note('rig', 'transferIn-unclaimed'); throw new DOMException('The specified endpoint is not part of a claimed and selected alternate interface.', 'NotFoundError'); }
      if (length % PACKET !== 0) note('rig', 'transferIn-length-not-whole-packets', { length });
      let piece;
      try {
        piece = await read(length, null);
      } catch (e) {
        throw new DOMException(state.plugged ? 'The transfer was cancelled.' : 'The device was disconnected.', state.plugged ? 'AbortError' : 'NotFoundError');
      }
      return { status: 'ok', data: new DataView(piece.buffer, piece.byteOffset, piece.byteLength) };
    },
    async transferOut(endpointNumber, payload) {
      const bytes = Array.from(new Uint8Array(payload.buffer || payload, payload.byteOffset || 0, payload.byteLength));
      note('usb', 'transferOut', { endpointNumber, bytes });
      device._need();
      if (endpointNumber !== EP_OUT || !data.claimed) { note('rig', 'transferOut-wrong-endpoint', { endpointNumber }); throw new DOMException('The specified endpoint is not part of a claimed and selected alternate interface.', 'NotFoundError'); }
      await host('tx', bytes);
      return { status: 'ok', bytesWritten: bytes.length };
    }
  };

  class FakeUsb extends EventTarget {
    async requestDevice(options) {
      note('usb', 'requestDevice', { options: plain(options) });
      needGesture('requestDevice');
      if (!options || !Array.isArray(options.filters)) throw new TypeError('Failed to execute \'requestDevice\' on \'USB\': required member filters is undefined.');
      const filtered = options.filters.length > 0;
      const matches = !filtered || options.filters.some((f) => f.vendorId === VENDOR);
      if (config.chooser === 'cancel' || !state.plugged || !matches || (config.chooser === 'needs-all' && filtered)) throw nothingChosen('requestDevice');
      state.granted.usb = true;
      return device;
    }
    async getDevices() {
      note('usb', 'getDevices');
      return state.granted.usb && state.plugged ? [device] : [];
    }
  }
  const usb = new FakeUsb();

  const define = (name, value) => Object.defineProperty(Navigator.prototype, name, { configurable: true, enumerable: true, get: () => value });
  if (config.serial !== false) define('serial', serial); else delete Navigator.prototype.serial;
  if (config.usb !== false) define('usb', usb); else delete Navigator.prototype.usb;
  if (config.userAgent) define('userAgent', config.userAgent);

  // Web Share, when a test wants it: records what was shared instead of opening a share sheet.
  if (config.share) {
    define('canShare', (what) => !!(what && what.files && what.files.every((f) => f.type === 'text/plain' || f.type === 'text/csv')));
    define('share', async (what) => {
      const files = [];
      for (const f of (what.files || [])) files.push({ name: f.name, type: f.type, size: f.size, head: (await f.text()).slice(0, 40) });
      note('share', 'share', { title: what.title || null, files });
    });
  }

  window.__bbx = {
    log, state, config,
    // bytes from the gauge, base64 (called from Node)
    rx(b64) {
      const bin = atob(b64), bytes = new Uint8Array(bin.length);
      for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
      push(bytes);
      return state.end - state.start;
    },
    // the cable comes out
    unplug() {
      state.plugged = false;
      state.epoch++;
      state.start = state.end = 0;
      wakeAll();
      const wasOpen = port._open;
      port._open = false;
      if (port._reading) port._reading.cancelled = true;
      device.opened = false;
      control.claimed = false;
      data.claimed = false;
      setTimeout(() => {
        if (wasOpen || state.granted.serial) { port.dispatchEvent(new Event('disconnect')); serial.dispatchEvent(new Event('disconnect')); }
        if (state.granted.usb) { const ev = new Event('disconnect'); ev.device = device; usb.dispatchEvent(ev); }
      }, 0);
    },
    // ...and goes back in
    plug() {
      state.plugged = true;
      setTimeout(() => {
        if (state.granted.serial) serial.dispatchEvent(new Event('connect'));
        if (state.granted.usb) { const ev = new Event('connect'); ev.device = device; usb.dispatchEvent(ev); }
      }, 0);
    }
  };
};
