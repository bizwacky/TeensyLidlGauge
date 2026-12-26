# ---------------------------------------------------------------------------
# Rally CAN Gauge - test bench: a gauge on a serial port, without a gauge
# ---------------------------------------------------------------------------
# The virtual gauge (tools/sim) speaks on stdin/stdout. A host tool wants a
# serial port. Bench puts the two together: it opens a pseudo-terminal, hands
# out the slave end's path as "the port", and carries bytes between the
# master end and the simulator - through a wire() hook, where a test can
# drop, damage, delay or cut what passes. It also keeps a record of every
# byte the host sent and when, which is how the tests check that a tool
# never sends a key it must not, and never two keys too close together.
#
# FakeGauge can stand in for the simulator where a canned conversation is
# wanted instead: the previous firmware's, replayed from a capture.
# ---------------------------------------------------------------------------

import os
import pty
import select
import subprocess
import threading
import time
import tty

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
SIM = os.path.join(REPO, "tools", "sim", "build", "sim")
SIM_SOURCES = [os.path.join(REPO, "tools", "sim", "sim_main.cpp"),
               os.path.join(REPO, "tools", "sim", "build.sh")]
FIXTURES = os.path.join(HERE, "fixtures")


def build_sim():
    """Build the virtual gauge if it is missing or older than its sources.
    Returns None when it is ready, else the reason it is not."""
    sources = list(SIM_SOURCES)
    for folder in (os.path.join(REPO, "src"), os.path.join(REPO, "tools", "sim", "fake"),
                   os.path.join(REPO, "tools", "sim", "fake", "imx_rt1060")):
        sources += [os.path.join(folder, name) for name in os.listdir(folder)
                    if name.endswith((".cpp", ".h"))]
    newest = max(os.path.getmtime(path) for path in sources)
    if os.path.exists(SIM) and os.path.getmtime(SIM) >= newest:
        return None
    # Build beside the old one and swap: something may be running it.
    fresh = SIM + ".new"
    done = subprocess.run([os.path.join(REPO, "tools", "sim", "build.sh"), fresh],
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if done.returncode != 0:
        return "the virtual gauge does not build here:\n" + done.stdout.decode("utf-8", "replace")
    os.replace(fresh, SIM)
    return None


def sim(*steps, image=None, save=None, debug=False, boot_fail=None, boot_flip=None, boot_short=None, boot_down=None):
    """One power cycle of the virtual gauge. Returns (what the host received, the sim's notes).
    boot_fail "SKIP:N": at power-up, N transfers on the chip's bus fail after the first SKIP
    ("SKIP:N:hang": they never end, and the firmware has to time out). A list of them: each
    further stretch counts its SKIP from the end of the one before.
    boot_flip N: the Nth read at power-up arrives with one bit flipped.
    boot_short "SKIP:N": N reads at power-up come one byte short with no error, after the first SKIP.
    boot_down "SKIP:MS": the bus is dead for MS ms of gauge time at power-up, from the transfer after the first SKIP."""
    cmd = [SIM]
    if image:
        cmd += ["--image", image]
    if save:
        cmd += ["--save", save]
    for stretch in ([boot_fail] if isinstance(boot_fail, str) else boot_fail or []):
        cmd += ["--boot-fail", stretch]
    if boot_flip:
        cmd += ["--boot-flip", str(boot_flip)]
    if boot_short:
        cmd += ["--boot-short", boot_short]
    if boot_down:
        cmd += ["--boot-down", boot_down]
    if not debug:
        cmd.append("--no-debug")
    done = subprocess.run(cmd + list(steps), stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=120)
    if done.returncode != 0:
        raise RuntimeError("sim failed: " + done.stderr.decode("utf-8", "replace"))
    return done.stdout, done.stderr.decode("utf-8", "replace")


class FakeGauge:
    """A canned gauge: answers each key with fixed bytes. Same shape as a sim process
    as far as Bench cares (a stdin to write to, a stdout to read from)."""

    def __init__(self, answers, chatter=b"", every=1.0):
        self.answers, self.chatter, self.every = answers, chatter, every
        self._in_r, self.stdin_fd = os.pipe()
        self.stdout_fd, self._out_w = os.pipe()
        self._stop = False
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        next_chatter = time.monotonic() + self.every
        while not self._stop:
            ready = select.select([self._in_r], [], [], 0.02)[0]
            if ready:
                data = os.read(self._in_r, 256)
                if not data:
                    break
                for byte in data:
                    answer = self.answers.get(bytes([byte]))
                    if answer:
                        os.write(self._out_w, answer)
            if self.chatter and time.monotonic() >= next_chatter:
                next_chatter += self.every
                os.write(self._out_w, self.chatter)
        os.close(self._out_w)

    def stop(self):
        self._stop = True
        try:
            os.close(self.stdin_fd)
        except OSError:
            pass
        self._thread.join(2)
        return ""


class SimGauge:
    """The virtual gauge in serve mode."""

    def __init__(self, sim_args):
        self.proc = subprocess.Popen([SIM] + list(sim_args), stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
        self.stdin_fd, self.stdout_fd = self.proc.stdin.fileno(), self.proc.stdout.fileno()

    def stop(self):
        try:
            self.proc.stdin.close()         # the host went away: the sim saves its image and ends
        except OSError:
            pass
        try:
            self.proc.wait(10)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()
        notes = self.proc.stderr.read().decode("utf-8", "replace")
        self.proc.stdout.close()
        self.proc.stderr.close()
        return notes


class Bench:
    """with Bench(gauge) as bench:  bench.path is a serial port with that gauge on it."""

    def __init__(self, gauge, wire=None, raw=True):
        self.gauge = gauge
        self.wire = wire                # wire(to_host, data, bench) -> data to pass on (or b"")
        self.master, self.slave = pty.openpty()
        if raw:
            # As a real port looks once a well-behaved program has set it up.
            # raw=False leaves the tty as Linux hands it out: cooked, ECHO on.
            tty.setraw(self.slave)
        self.path = os.ttyname(self.slave)
        self.sent = []                  # (seconds since start, bytes) the host sent
        self.to_host = 0                # bytes passed on to the host so far
        self.cut = False                # True: the cable is out
        self.notes = ""
        self._t0 = time.monotonic()
        self._stop = False
        self._thread = threading.Thread(target=self._run, daemon=True)

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self.close()

    def unplug(self):
        """Pull the cable: the host's port goes dead."""
        if not self.cut:
            self.cut = True
            for fd in (self.master, self.slave):
                try:
                    os.close(fd)
                except OSError:
                    pass

    def _run(self):
        os.set_blocking(self.master, False)
        backlog = b""                   # gauge bytes the pty would not take yet
        while not self._stop and not self.cut:
            watch = [self.master] + ([self.gauge.stdout_fd] if not backlog else [])
            try:
                ready = select.select(watch, [self.master] if backlog else [], [], 0.02)
            except (OSError, ValueError):
                break
            if self.gauge.stdout_fd in ready[0]:
                try:
                    data = os.read(self.gauge.stdout_fd, 4096)
                except OSError:
                    data = b""
                if data and self.wire:
                    data = self.wire(True, data, self)
                backlog += data or b""
            if backlog and not self.cut:
                try:
                    n = os.write(self.master, backlog)
                    self.to_host += n
                    backlog = backlog[n:]
                except BlockingIOError:
                    pass
                except OSError:
                    break
            if not self.cut and self.master in ready[0]:
                try:
                    data = os.read(self.master, 4096)
                except OSError:
                    data = b""
                if data:
                    self.sent.append((time.monotonic() - self._t0, data))
                    if self.wire:
                        data = self.wire(False, data, self)
                    if data:
                        try:
                            os.write(self.gauge.stdin_fd, data)
                        except OSError:
                            break

    def close(self):
        self._stop = True
        self._thread.join(5)
        self.notes = self.gauge.stop()
        self.unplug()

    # -- what the host did ---------------------------------------------------------------

    def keys(self):
        """Every byte the host sent that was not a line end, as (time, byte)."""
        out = []
        for when, data in self.sent:
            out += [(when, bytes([b])) for b in data if b not in (10, 13)]
        return out

    def closest_keys(self):
        """The smallest gap between two keys the host sent, in seconds (None if under two)."""
        times = [when for when, _key in self.keys()]
        gaps = [b - a for a, b in zip(times, times[1:])]
        return min(gaps) if gaps else None
