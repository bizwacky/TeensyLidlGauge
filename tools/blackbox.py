#!/usr/bin/env python3
# ---------------------------------------------------------------------------
# Rally CAN Gauge - blackbox.py: pull, check and read the FRAM black box
# ---------------------------------------------------------------------------
# The gauge keeps a ring of 2210 one-second snapshots in an FM24V10 F-RAM
# (docs/FRAM_BLACKBOX.md). Its USB serial console prints them on request.
# This is the laptop end of that conversation:
#
#   blackbox.py grab            find the gauge, take the CSV and the chip
#                               image, check both, save them, summarise
#   blackbox.py show FILE       summarise a .csv, a .txt capture or a .bin image
#   blackbox.py decode IMG.bin  chip image -> CSV, including the records the
#                               gauge's own dump cannot reach
#   blackbox.py parse CAP.txt   a terminal's session log -> .csv and .bin
#   blackbox.py ports           list candidate serial ports
#   blackbox.py serve           serve the web page (docs/blackbox) on localhost
#
# Standard library only, Python 3.8 or later, macOS and Linux (it talks to the
# port through termios; on Windows use the web page).
#
# The record layout below is a second copy of the one in src/fram_log.cpp and
# of the alarm and PDM tables in src/alarms.cpp and src/config.h. A change to
# any of those bumps FRAM_LAYOUT_VERSION there and must be made here as well;
# tools/tests checks the tables against the firmware source and the decoder
# against the firmware's own CSV, so a copy that has drifted fails the tests.
# The layout before the current one is kept: files taken from a gauge that
# ran it are still read.
# ---------------------------------------------------------------------------

import argparse
import copy
import errno
import functools
import glob
import os
import re
import select
import shlex
import struct
import sys
import time
import zlib

TOOL = "blackbox.py/1"

# --- the chip (src/fram_log.cpp, src/config.h) --------------------------------------

CHIP_SIZE   = 131072
ADDR_HEADER = 0x0000            # 32 B
ADDR_FUEL   = 0x0020            # 16 x 32 B, slot = seq % 16
ADDR_LOGPTR = 0x0220            # 2 x 16 B, slot = seq % 2
ADDR_LOG    = 0x0400            # the ring
ADDR_EVENTS = 0x18000           # layout 5: the impact captures, 8 x 4096 B, to the end of the chip
FUEL_SLOTS  = 16
MAGIC       = 0x47303345        # on the chip: the bytes "E30G"

HEADER_FMT = "<IHHII14sH"       # magic, version, logRecSize, logCapacity, formatCount, pad, crc
FUEL_FMT   = "<IddB9sH"         # seq, remainingGal, burnedTotalGal, flags, pad, crc
PTR_FMT    = "<IIB5sH"          # nextSeq, nextIdx, session, pad, crc
assert struct.calcsize(HEADER_FMT) == 32 and struct.calcsize(FUEL_FMT) == 32
assert struct.calcsize(PTR_FMT) == 16

RAW_LINE_BYTES = 32
RAW_LINES      = CHIP_SIZE // RAW_LINE_BYTES            # 4096

CSV_COMMON = ("seq,session,time,ecu_err,rpm,oil_psi,oil_C,clt_C,map_kPa,tps,"
              "lambda,lambda_tgt,batt_V,inj_duty,fuel_sender,fuel_calc,"
              "pack_A,cell_min_V,batt_C,pdme_C,pdml_C,pdme_A,pdml_A,"
              "pdm_event,event_A,roof_sw,")


class Layout:
    """One version of what the gauge writes into the ring, and how its dump prints it."""

    def __init__(self, version, rec_fmt, ring_end, csv_header):
        self.version, self.rec_fmt, self.csv_header = version, rec_fmt, csv_header
        self.rec_size = struct.calcsize(rec_fmt)
        self.capacity = (ring_end - ADDR_LOG) // self.rec_size

    @property
    def geometry(self):                         # as the chip's header states it
        return (self.version, self.rec_size, self.capacity)


# Layout 4: 40-byte records in a ring that runs to the end of the chip. Layout 5 (Nov
# 2026, the IMU): four more bytes in each record - average g fore-aft and sideways, the
# hardest hit, the latest impact capture's number - and the top 32 KB of the chip given
# to the impact captures.
LAYOUT_4 = Layout(4, "<IBBBBHH11Bb2B2B2B3B5sH", CHIP_SIZE, CSV_COMMON + "alarm_hex,alarms")
LAYOUT_5 = Layout(5, "<IBBBBHH11Bb2B2B2B3B5sbbBBH", ADDR_EVENTS,
                  CSV_COMMON + "g_lon,g_lat,g_peak,impact,alarm_hex,alarms")
LAYOUTS = (LAYOUT_5, LAYOUT_4)                  # the current one first
assert LAYOUT_4.geometry == (4, 40, 3251) and LAYOUT_5.geometry == (5, 44, 2210)

# Where no chip and no file says which layout: the current firmware's.
LAYOUT, REC_SIZE, CAPACITY = LAYOUT_5.geometry
CSV_HEADER = LAYOUT_5.csv_header
CSV_FIELDS = CSV_HEADER.split(",")
G_NONE = -128                                   # g_lon, g_lat: the IMU sent nothing in the interval


def _f32(x):
    return struct.unpack("<f", struct.pack("<f", x))[0]


# The hardest hit is one byte, square-root companded over 320 g (src/imu_codec.h,
# imuExpandU): g = 320 x (byte / 255) squared, worked out in single precision as the
# gauge does it and printed with one decimal.
G_PEAK = ["%.1f" % _f32(_f32(_f32(code / 255.0) * _f32(code / 255.0)) * 320.0) for code in range(256)]

# The alarm catalogue, in AlarmId order: (name as the dump prints it, colour).
# The PDM rows have no fixed text; the dump prints their class in brackets.
ALARMS = [
    ("OIL LOW", "red"), ("CLT HOT", "red"), ("AFR LEAN", "red"), ("OIL HOT", "red"),
    ("(ENGINE)", "red"), ("PDME ERR", "red"), ("PDME HOT", "red"), ("VOLT LOW", "red"),
    ("CELL LOW", "red"), ("BATT HOT", "red"), ("NO GAS", "red"),
    ("OIL LOW", "yellow"), ("(ENGINE)", "yellow"), ("VOLT LOW", "yellow"),
    ("CLT HOT", "yellow"), ("OIL HOT", "yellow"), ("(FAN)", "yellow"),
    ("(PDM)HOT", "yellow"), ("VLT HIGH", "yellow"), ("(VISION)", "yellow"),
    ("PDML ERR", "yellow"), ("NO CAN", "yellow"), ("(PDM)CAN", "yellow"),
    ("AFR LEAN", "yellow"), ("CELL BAL", "yellow"), ("BATT HOT", "yellow"),
    ("OIL HIGH", "yellow"), ("FUEL LOW", "yellow"), ("(BODY)", "yellow"),
    ("BATT CAN", "yellow"), ("DIALFAIL", "yellow"),
    ("BATTCOLD", "blue"), ("CRANKING", "green"), ("AFR RICH", "blue"),
    ("CLT COLD", "blue"), ("OIL COLD", "blue"),
]
ALARM_RANK = {"red": 0, "yellow": 1, "blue": 2, "green": 3}

PDM_NAMES = ["PDME", "PDML"]
PDM_TAGS = [
    ["FAN1", "FAN2", "STRT", "STRT", "PUMP", "COIL", "MAIN", "YLLO", "YLHI", "WIDE",
     "BRAK", "HORN", "SPR1", "SPR2"],
    ["LOBM", "HIBM", "SPOT", "TRNL", "TRNR", "TAIL", "REVS", "WIPR", "WIPH", "WASH",
     "DFRS", "SEAT", "SHRD", "SHRC"],
]
PDM_VERDICTS = {1: "TRP", 2: "OPN", 3: "FLT"}

ENGINE_RUNNING_RPM = 400        # config.h: above this the engine counts as running


class Problem(Exception):
    """Something the user has to hear about, in plain words."""


# --- checksums ----------------------------------------------------------------------

def crc16(data):
    """CRC-16/CCITT-FALSE, as framCrc16() in src/fram.cpp. crc16(b'123456789') == 0x29B1."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def crc32(data):
    return zlib.crc32(data) & 0xFFFFFFFF


# --- reading what the gauge says ---------------------------------------------------
# One parser for everything: bytes straight off the port, a capture this tool
# saved, or the log file of some terminal program. It is fed chunks, cuts them
# into lines and sorts the lines into blocks. Nothing here trusts a block; the
# verdict() of each block is where a capture is believed or thrown away.

MARKER = b"#BBX "
# A CSV row, wherever it starts in the line: some terminals put a timestamp in
# front of every line they log. seq,session,time, and the rest; the time cell
# is hh:mm:ss, empty (clock not set) or, from older firmware, --:--:--.
ROW_RE    = re.compile(rb"(\d+,\d+,(?:\d{2,3}:\d{2,3}:\d{2,3}|--:--:--)?,[^\r\n]*)$")
HEADER_RE = re.compile(rb"(seq,session,time,[^\r\n]*)$")
RAWLINE_RE = re.compile(rb"([0-9A-Fa-f]{5}):([0-9A-Fa-f]{64}):([0-9A-Fa-f]{4})")
LEGACY_COUNT_RE = re.compile(rb"log: (\d+) readable records")


def _keyvals(tokens):
    out = {}
    for tok in tokens:
        key, sep, val = tok.partition(b"=")
        if sep:
            out[key.decode("ascii", "replace")] = val.decode("ascii", "replace")
    return out


def _int(text, base=10):
    try:
        return int(text, base)
    except (TypeError, ValueError):
        return None


class CsvBlock:
    """One CSV dump as it arrived: the header, the rows, and what closed it."""

    def __init__(self, announced, legacy=False):
        self.legacy    = legacy     # from firmware without #BBX lines: nothing to check it against
        self.announced = announced  # rows the gauge said were coming
        self.header    = None
        self.rows      = []         # bytes, no line ending
        self.foreign   = 0          # lines inside the block that were not payload
        self.end       = None       # the END line's fields
        self.closed    = False

    def payload(self):
        lines = ([self.header] if self.header is not None else []) + self.rows
        return b"".join(line + b"\n" for line in lines)

    def verdict(self):
        """(good, why). For a legacy block 'good' only means nothing looks wrong."""
        if not self.closed or self.end is None:
            return False, "the dump never finished"
        status = self.end.get("status", "?")
        if status != "ok":
            return False, "the gauge ended it with status '%s'" % status
        if self.header is None:
            return False, "the header line is missing"
        if self.legacy:
            if self.announced is not None and len(self.rows) != self.announced:
                return False, "%d rows arrived, %d were announced" % (len(self.rows), self.announced)
            seqs = [_int(row.split(b",", 1)[0]) for row in self.rows]
            if any(a is None or b is None or b != a + 1 for a, b in zip(seqs, seqs[1:])):
                return False, "the record numbers have a gap"
            return True, "old firmware: no checksum to check it against"
        rows = _int(self.end.get("rows"))
        if rows != len(self.rows) or (self.announced is not None and rows != self.announced):
            return False, "%d rows arrived, the gauge sent %s (announced %s)" % (
                len(self.rows), self.end.get("rows"), self.announced)
        want = _int(self.end.get("crc32"), 16)
        if want is None or crc32(self.payload()) != want:
            return False, "the checksum does not match"
        return True, "checksum ok"


class RawBlock:
    """One raw chip dump as it arrived. Each line vouches for itself."""

    def __init__(self, size, line_bytes, headless=False):
        self.size       = size
        self.line_bytes = line_bytes
        self.headless   = headless  # its BEGIN line never arrived
        self.last       = -1        # address of the newest good line
        self.lines      = {}        # address -> bytes, only lines whose own CRC passed
        self.bad        = 0         # lines that looked like payload and failed their CRC
        self.end        = None
        self.closed     = False

    def sound(self, addr, data, crc):
        return crc16(addr.to_bytes(3, "big") + data) == crc and len(data) == self.line_bytes

    def add(self, addr, data, crc):
        if not self.sound(addr, data, crc):
            self.bad += 1
            return
        self.last = addr
        self.lines[addr] = data

    def verdict(self):
        if not self.closed or self.end is None:
            return False, "the dump never finished"
        status = self.end.get("status", "?")
        if status != "ok":
            return False, "the gauge ended it with status '%s'" % status
        if self.headless or self.size <= 0 or self.line_bytes <= 0 or self.size % self.line_bytes:
            return False, "its BEGIN line is missing"
        image = assemble(self.lines, self.size, self.line_bytes)
        if image is None:
            return False, "%d of %d lines are missing or damaged" % (
                self.size // self.line_bytes - len(self.lines), self.size // self.line_bytes)
        if _int(self.end.get("lines")) != self.size // self.line_bytes:
            return False, "the gauge sent %s lines" % self.end.get("lines")
        want = _int(self.end.get("crc32"), 16)
        if want is None or crc32(image) != want:
            return False, "the image checksum does not match"
        return True, "checksum ok"


def assemble(lines, size=CHIP_SIZE, line_bytes=RAW_LINE_BYTES):
    """The image from a set of good lines, or None if any line is missing."""
    if size <= 0 or line_bytes <= 0 or size % line_bytes:
        return None
    try:
        return b"".join(lines[addr] for addr in range(0, size, line_bytes))
    except KeyError:
        return None


class CaptureParser:
    def __init__(self):
        self._buf = bytearray()
        self.info = None            # the last #BBX INFO line, as a dict
        self.host = {}              # '#HOST key=value' lines a tool wrote above the transcript
        self.hosts = []             # every group of such lines, as [dumps begun before it, dict]
        self.infos = []             # every #BBX INFO line, as (dumps begun before it, dict)
        self._host_open = False
        self.saw_help = False       # the console's help text: firmware that knows no 'i'
        self.saw_unavailable = False
        self.refusals = 0           # "FRAM: not available": the answer to a key that needs the chip
        self.chip_words = None      # the gauge's last line about a chip it is not using, as it said it
        self.info_stale = False     # the gauge was switched on again after its last status line: that line is
                                    # of the power-up before, and says nothing of the chip as it is now
        self.csv_blocks = []
        self.raw_blocks = []
        self.acks = 0               # "log: scanning ring" / "log: empty": the answer to 'l', at once
        self.opened = 0             # dumps begun so far, of either kind: a block's place in the capture
        self.image_block = None     # the dump best_image() last took its word from
        self._csv = None            # the block now open, if any
        self._raw = None
        self._legacy_announced = None

    # -- feeding ----------------------------------------------------------------------

    def feed(self, data):
        self._buf += data
        while True:
            nl = self._buf.find(b"\n")
            if nl < 0:
                break
            line = bytes(self._buf[:nl]).rstrip(b"\r")
            del self._buf[:nl + 1]
            self._line(line)
        if len(self._buf) > 1 << 20:    # a megabyte with no line end is not a capture
            del self._buf[:]

    def finish(self):
        """End of input: a last line without a line ending still counts."""
        if self._buf:
            line = bytes(self._buf).rstrip(b"\r")
            del self._buf[:]
            self._line(line)
        self._close_open()

    def _close_open(self):
        for blk in (self._csv, self._raw):
            if blk is not None:
                blk.closed = True   # with end == None: it never finished
        self._csv = self._raw = None

    def _open(self, blk):
        blk.order = self.opened
        self.opened += 1
        (self.raw_blocks if isinstance(blk, RawBlock) else self.csv_blocks).append(blk)
        return blk

    # -- one line ---------------------------------------------------------------------

    def _line(self, line):
        if len(line) > 2000:            # no line of a dump is a tenth of that; do not let a
            line = line[-2000:]         # megabyte of digits be searched for a row
        hosted = line.startswith(b"#HOST ") and self._raw is None
        if hosted:                      # lines that follow one another are one group: one grab's facts
            if not self._host_open:
                self.hosts.append([self.opened, {}])
            self.hosts[-1][1].update(_keyvals(line.split()[1:]))
            self.host = self.hosts[-1][1]
        if line.strip():
            self._host_open = hosted
        if hosted:
            return
        at = line.find(MARKER)
        if at >= 0:
            self._marker(line[at:].split())
            return

        if self._raw is not None:
            m = RAWLINE_RE.search(line)
            if m:
                addr, data = int(m.group(1), 16), bytes.fromhex(m.group(2).decode("ascii"))
                crc = int(m.group(3), 16)
                if addr <= self._raw.last and self._raw.sound(addr, data, crc):
                    # The addresses start again: another dump, whose BEGIN line did not
                    # arrive. Its lines are of the chip as it was THEN - not this dump's.
                    self._close_open()
                    self._raw = self._open(RawBlock(CHIP_SIZE, RAW_LINE_BYTES, headless=True))
                self._raw.add(addr, data, crc)
            return
        if self._csv is not None:
            self._csv_line(line)
            return

        if b"=== Rally CAN Gauge ===" in line:
            # The gauge was switched on (again). What it said of its chip before - in words, or in a status line -
            # is of the power-up before this one; a chip left alone or given up on then is tried anew now.
            self.chip_words = None
            self.info_stale = self.info is not None
        if b"log: scanning ring" in line or b"log: empty" in line:
            self.acks += 1
        # Outside any block: only the signs of older firmware matter.
        if b"FRAM console:" in line:
            self.saw_help = True
        elif b"FRAM: not available" in line:
            self.saw_unavailable = True
            self.refusals += 1
        # (A warning about the impact captures alone is not about the chip: the black box records as usual then.)
        at = line.find(b"FRAM: ")
        said = line[at:].decode("ascii", "replace").strip() if at >= 0 else ""
        if (said.startswith(("FRAM: not available - ", "FRAM: FORMAT FAILED", "FRAM: no response"))
                or said.endswith("giving up on the chip")
                or (said.startswith("FRAM: WARNING ") and "impact capture slot" not in said)):
            self.chip_words = said
        elif said == "FRAM: not available" and self.chip_words is None:
            self.chip_words = said          # (no reason given: whatever the gauge said before it says more)
        m = LEGACY_COUNT_RE.search(line)
        if m:
            self._legacy_announced = int(m.group(1))
            return
        if b"log: empty" in line and self.info is None:
            # All the previous firmware says when there is nothing to dump (the
            # current one goes on to send an empty CSV block like any other).
            blk = self._open(CsvBlock(0, legacy=True))
            blk.header, blk.end, blk.closed = CSV_HEADER.encode("ascii"), {"status": "ok"}, True
            return
        if self._legacy_announced is not None:
            m = HEADER_RE.search(line)
            if m:   # header with no BEGIN marker in front of it: an old dump begins
                self._csv = self._open(CsvBlock(self._legacy_announced, legacy=True))
                self._csv.header = m.group(1)
                self._legacy_announced = None

    def _csv_line(self, line):
        blk = self._csv
        if blk.legacy:
            if b"log: dump " in line:
                blk.end = {"status": "ok" if b"log: dump done" in line else "aborted"}
                blk.closed = True
                self._csv = None
                return
            m = LEGACY_COUNT_RE.search(line)
            if m:   # a second dump began before the first one ended
                blk.closed = True
                self._csv = None
                self._legacy_announced = int(m.group(1))
                return
        if blk.header is None:
            m = HEADER_RE.search(line)
            if m:
                blk.header = m.group(1)
                return
        m = ROW_RE.search(line)
        if m and (not blk.legacy or (blk.header is not None
                                     and m.group(1).count(b",") == blk.header.count(b","))):
            blk.rows.append(m.group(1))
        elif line.strip():
            blk.foreign += 1

    def _chip_in_use(self):
        """A dump begins: the gauge reads its chip. What it said of the chip before - in words, or in a status
        line - was then of an earlier power-up, whether or not this file has the line of the one since."""
        self.chip_words = None
        if chip_trouble(self.info or {}):
            self.info_stale = True

    def _marker(self, tok):
        kind = tok[1] if len(tok) > 1 else b""
        edge = tok[2] if len(tok) > 2 else b""
        kv = _keyvals(tok[2:])
        if kind == b"INFO":
            self.info = kv
            self.infos.append((self.opened, kv))
            self.info_stale = False
            if kv.get("present") == "1" and kv.get("mounted") == "1":
                self.chip_words = None      # the newer word: whatever it said of its chip before, it uses it now
        elif kind == b"CSV" and edge == b"BEGIN":
            self._chip_in_use()
            self._close_open()
            self._legacy_announced = None
            self._csv = self._open(CsvBlock(_int(kv.get("rows"))))
        elif kind == b"RAW" and edge == b"BEGIN":
            self._chip_in_use()
            self.acks += 1
            self._close_open()
            size, per = _int(kv.get("size")) or 0, _int(kv.get("line")) or 0
            self._raw = self._open(RawBlock(size, per))
        elif kind == b"CSV" and edge == b"END":
            # An END with no BEGIN before it (a dump that was aborted before it
            # sent a row, or whose BEGIN was lost) is still an answer: record it.
            if self._csv is None or self._csv.legacy:
                self._close_open()
                self._csv = self._open(CsvBlock(None))
            self._csv.end, self._csv.closed = kv, True
            self._csv = None
        elif kind == b"RAW" and edge == b"END":
            if self._raw is None:
                self._close_open()
                self._raw = self._open(RawBlock(0, 0))
            self._raw.end, self._raw.closed = kv, True
            self._raw = None

    # -- what came of it --------------------------------------------------------------

    def facts_of(self, blk):
        """Make host and info those of the capture this dump is from: the nearest '#HOST'
        group and status line above it. One file can hold more than one capture - a
        terminal's log file used twice, two captures joined - and the first or the last
        lines in it then speak for another day."""
        at = blk.order if blk is not None else self.opened
        groups = [g for begun, g in self.hosts if begun <= at]
        self.host = groups[-1] if groups else {}
        infos = [kv for begun, kv in self.infos if begun <= at]
        self.info = infos[-1] if infos else (self.infos[0][1] if self.infos else None)

    def info_before(self, blk):
        """The status line that stands above this dump, or None. Only that one can say that
        the gauge holds more than the dump shows: one from after it counts what was written
        since."""
        if blk is None:
            return None
        infos = [kv for begun, kv in self.infos if begun <= blk.order]
        return infos[-1] if infos else None

    def best_csv(self):
        """The newest good new-style block, else the newest plausible legacy one, else None."""
        for want_legacy in (False, True):
            for blk in reversed(self.csv_blocks):
                if blk.legacy == want_legacy and blk.verdict()[0]:
                    return blk
        return None

    def best_image(self):
        """(image, how), or (None, None).
        'verified'  one dump, clean from BEGIN to END.
        'merged'    no single dump was, but the good lines of one, with its holes filled
                    from the others, make an image whose CRC-32 is the one the gauge gave
                    for that dump: it is the chip as that dump saw it, and proven so.
        'unchecked' one dump delivered every line, each passing its own CRC-16, but its
                    END line - the gauge's word on the whole - is missing or cut short.
                    (A dump whose END line arrived whole and disagrees is not unchecked:
                    it is wrong, and no image.)
        Lines that pass their own check are not enough to mix dumps: the gauge records
        between two dumps when an alarm is up, and lines from before and after a write
        add up to a chip that never was."""
        self.image_block = None
        for blk in reversed(self.raw_blocks):
            if blk.verdict()[0]:
                self.image_block = blk
                return assemble(blk.lines, blk.size, blk.line_bytes), "verified"
        usable = [b for b in self.raw_blocks if b.size == CHIP_SIZE and b.line_bytes == RAW_LINE_BYTES]
        for anchor in reversed(usable):
            end = anchor.end or {}
            want = _int(end.get("crc32"), 16)
            if (end.get("status") != "ok" or _int(end.get("lines")) != RAW_LINES or want is None
                    or anchor.headless):
                continue
            merged = {}
            for blk in usable:
                if blk is not anchor:
                    merged.update(blk.lines)
            merged.update(anchor.lines)
            image = assemble(merged)
            if image is not None and crc32(image) == want:
                self.image_block = anchor
                return image, "merged"
        for blk in reversed(usable):
            image = assemble(blk.lines)
            end = blk.end or {}
            refuted = end.get("status") == "ok" and _int(end.get("crc32"), 16) is not None
            if image is not None and not refuted and not blk.headless:
                self.image_block = blk
                return image, "unchecked"
        return None, None

    def image_in_pieces(self):
        """Every line of the chip arrived in one dump or another, and still there is no
        image: the pieces are of different chip states."""
        merged = {}
        for blk in self.raw_blocks:
            if blk.size == CHIP_SIZE and blk.line_bytes == RAW_LINE_BYTES:
                merged.update(blk.lines)
        return self.best_image()[0] is None and assemble(merged) is not None


IMAGE_HOW = {
    "verified": "checksum ok",
    "merged": "put together from the good lines of several dumps; the whole matches the gauge's checksum",
    "unchecked": "every line passed its own checksum, but the dump's END line is missing or cut "
                 "short - nothing vouches for the whole",
}


# --- the log as rows ---------------------------------------------------------------

def modernise(header, rows):
    """Rows from older firmware, rewritten the way the current firmware prints them."""
    names = header.split(",")
    try:
        i_time, i_roof, i_hex = names.index("time"), names.index("roof_sw"), names.index("alarm_hex")
    except ValueError:
        return rows
    out = []
    for row in rows:
        cells = row.split(",")
        if len(cells) == len(names):
            if cells[i_time] == "--:--:--":
                cells[i_time] = ""
            if not cells[i_hex].startswith("0x"):
                roof = _int(cells[i_roof], 16)
                cells[i_roof] = str(roof) if roof is not None else cells[i_roof]
                cells[i_hex] = "0x" + cells[i_hex].upper()
        out.append(",".join(cells))
    return out


def csv_text(blk):
    """A block's CSV as text: verbatim if it carried a checksum, modernised if it is legacy."""
    if not blk.legacy:
        return blk.payload().decode("ascii", "replace")
    header = blk.header.decode("ascii", "replace")
    rows = modernise(header, [r.decode("ascii", "replace") for r in blk.rows])
    return "".join(line + "\n" for line in [header] + rows)


class Row:
    """One CSV row with the cells turned into numbers. Empty cell = None, never 0."""
    __slots__ = ("seq", "session", "time", "secs", "odd_time", "cells", "alarms", "bits", "brk")

    def __init__(self, names, cells):
        self.brk = False            # an empty line stood before this row: another log starts here
        self.cells = dict(zip(names, cells))
        self.seq = _int(self.cells.get("seq"))
        self.session = _int(self.cells.get("session"))
        self.time = self.cells.get("time") or ""
        m = re.match(r"^\s*([0-9]{1,2}):([0-9][0-9]):([0-9][0-9])\s*$", self.time)   # (9:05:00 too: a spreadsheet's way)
        if m and not (int(m.group(1)) < 24 and int(m.group(2)) < 60 and int(m.group(3)) < 60):
            m = None
        self.secs = int(m.group(1)) * 3600 + int(m.group(2)) * 60 + int(m.group(3)) if m else None
        # a cell that is neither empty nor a time - something has rewritten it. That is not "the
        # clock was not set", and nothing is concluded from it.
        self.odd_time = m is None and self.time.strip() not in ("", "--:--:--")
        hexmask = self.cells.get("alarm_hex", "")
        self.bits = _int(hexmask, 16) if hexmask else None
        names_cell = self.cells.get("alarms", "")
        self.alarms = [n for n in names_cell.split("+") if n]

    def num(self, name):
        text = self.cells.get(name, "")
        if text == "":
            return None
        try:
            return float(text)
        except ValueError:
            return None

    def active(self):
        """The alarms up in this record, as (rank, label). The names are the gauge's own
        (older firmware printed the PDM rows' text of the moment); the colour comes from
        the bit mask when mask and names line up one to one, as they do unless the
        firmware's alarm table has moved on from this tool's."""
        if self.bits is not None and self.bits >> len(ALARMS) == 0:
            by_bit = [i for i in range(len(ALARMS)) if self.bits >> i & 1]
            if len(by_bit) == len(self.alarms):
                return [(ALARM_RANK[ALARMS[i][1]], "%s (%s)" % (name, ALARMS[i][1]))
                        for i, name in zip(by_bit, self.alarms)]
        return [(1, name) for name in self.alarms]


def load_rows(text):
    # An empty line between rows is a break: 'decode --leftovers' puts one between the
    # old logs it writes out, whose numbers can run straight on from one into the next.
    lines, breaks, blank = [], set(), False
    for ln in text.replace("\r", "").split("\n"):
        if not ln:
            blank = True
            continue
        if blank and len(lines) > 1:
            breaks.add(len(lines) - 1)          # counted in rows, the header line apart
        blank = False
        lines.append(ln)
    if not lines or not lines[0].startswith("seq,"):
        raise Problem("that is not a black-box CSV (the first line should start with 'seq,')")
    names = lines[0].split(",")
    body = lines[1:]
    first = next((ln.split(",") for ln in body if ln.count(",") == len(names) - 1), None)
    if first is not None and "alarm_hex" in names and not first[names.index("alarm_hex")].startswith("0x"):
        body = modernise(lines[0], body)   # a CSV pasted out of an old dump
    rows, brk = [], False
    for n, line in enumerate(body):
        brk = brk or n in breaks
        cells = line.split(",")
        if len(cells) != len(names) or _int(cells[0]) is None:
            continue
        rows.append(Row(names, cells))
        rows[-1].brk, brk = brk, False
    return rows


TIGHT_S = 5         # records of one run are 1 or 2 s apart: this close is "the very next one"


def _follows(a, b):
    """How well b fits as the record the gauge wrote straight after a, going by what the
    two carry: 2 = the same power-up and seconds apart; 1 = nothing against it; 0 = it
    cannot be - the session number steps the wrong way, or the clock runs backwards
    within one power-up. (A session number only ever stays or goes up by one, wrapping
    at 255; the gauge cannot set its own clock.) For Records and for Rows."""
    if a.session is None or b.session is None:
        return 1
    if b.session == a.session:
        if a.secs is None or b.secs is None:
            return 1
        gap = (b.secs - a.secs) % 86400
        return 2 if gap <= TIGHT_S else 1 if gap <= 43200 else 0
    return 1 if b.session == (a.session + 1) & 0xFF else 0


# --- decoding a chip image ---------------------------------------------------------

class Record:
    __slots__ = ("idx", "seq", "session", "raw", "f", "lay")

    def __init__(self, idx, raw, lay=LAYOUT_5):
        self.idx, self.raw, self.lay = idx, raw, lay
        self.f = struct.unpack(lay.rec_fmt, raw)
        self.seq, self.session = self.f[0], self.f[1]

    @property
    def secs(self):
        """Seconds into the day by the gauge's clock; None if it was not set."""
        hh, mm, ss = self.f[2:5]
        return hh * 3600 + mm * 60 + ss if hh < 24 and mm < 60 and ss < 60 else None

    def csv(self):
        """This record as the firmware's formatCsvRow() prints it, character for character."""
        (seq, session, hh, mm, ss, ecu_err, rpm, oil_psi, oil_c40, clt_c40, map_kpa, tps,
         lam, lam_tgt, batt10, inj, fuel_send, fuel_calc, pack_a, cell100, batt_c40,
         pdm_te, pdm_tl, pdm_ae, pdm_al, event, event_a, roof, alarm_bytes) = self.f[:29]
        imu = ()
        if self.lay.version >= 5:
            # Average g over the record's interval and the hardest hit in it: all three
            # empty when the IMU sent nothing. The latest impact capture's number (its
            # low byte): empty while there is none.
            g_lon, g_lat, g_peak, impact = self.f[29:33]
            fiftieths = lambda v: "%s%d.%02d" % ("-" if v < 0 else "", abs(v) * 2 // 100, abs(v) * 2 % 100)
            imu = ((fiftieths(g_lon), fiftieths(g_lat), G_PEAK[g_peak]) if g_lon != G_NONE else ("", "", "")
                   ) + (str(impact) if impact else "",)
        clock = "" if hh == 0xFF else "%02u:%02u:%02u" % (hh, mm, ss)
        pdm_t, pdm_a = ["", ""], ["", ""]
        for box, (t, a) in enumerate(((pdm_te, pdm_ae), (pdm_tl, pdm_al))):
            if t:   # 0 = that box was not reporting: both cells stay empty
                pdm_t[box], pdm_a[box] = str(t - 40), str(a)
        ev, ev_a = "", ""
        if event & 0x03:
            box, out = (event >> 6) & 1, (event >> 2) & 0x0F
            tag = PDM_TAGS[box][out] if out < len(PDM_TAGS[box]) else "????"
            ev, ev_a = "%s:%s:%s" % (PDM_NAMES[box], tag, PDM_VERDICTS[event & 0x03]), str(event_a)
        bits = int.from_bytes(alarm_bytes, "little")
        names = "+".join(ALARMS[i][0] for i in range(len(ALARMS)) if bits >> i & 1)
        hundredths = lambda v: "%d.%02d" % (v // 100, v % 100)     # exactly what %.2f gives
        return ",".join(str(c) for c in (
            seq, session, clock, ecu_err, rpm, oil_psi, oil_c40 - 40, clt_c40 - 40, map_kpa, tps,
            hundredths(lam), hundredths(lam_tgt), "%d.%d" % (batt10 // 10, batt10 % 10),
            inj, fuel_send, fuel_calc, pack_a, hundredths(100 + cell100), batt_c40 - 40,
            pdm_t[0], pdm_t[1], pdm_a[0], pdm_a[1], ev, ev_a, roof) + imu + (
            "0x%010X" % bits, names))


class Image:
    """A chip image taken apart the way the firmware would, and then further. layout: read
    the records of that layout, whatever the chip was last formatted for."""

    def __init__(self, data, layout=None):
        if len(data) != CHIP_SIZE:
            raise Problem("a chip image is %d bytes; this file has %d" % (CHIP_SIZE, len(data)))
        self.data = data
        self.notes = []

        raw = data[ADDR_HEADER:ADDR_HEADER + 32]
        magic, version, rec_size, capacity, self.format_count, _pad, crc = struct.unpack(HEADER_FMT, raw)
        self.header_ok = crc16(raw[:-2]) == crc and magic == MAGIC
        self.version = version if self.header_ok else None
        # Which layout the records are in: the header says. A header this tool does
        # not know (firmware with another record layout formatted the chip), or none
        # that can be read, leaves the records themselves to go by - the layout in
        # which more slots of the ring pass their own check. With a header that
        # belongs to another layout, the pointers and the new records mean nothing
        # here; but a format does not wipe the ring, so records of a layout this tool
        # reads that have not been written over yet are still there. The same goes for
        # a chip formatted for one of the two layouts this tool reads, over a log of the
        # other - if asked for by its number.
        named = next((lay for lay in LAYOUTS if self.header_ok
                      and lay.geometry == (version, rec_size, capacity)), None)
        self.lay = named if layout is None else next(lay for lay in LAYOUTS if lay.version == layout)
        self.other_layout = self.header_ok and (self.lay is None or self.lay is not named)
        self.asked_for = layout is not None and self.other_layout   # not what the header says: no log, only leftovers
        pointed = None
        if self.lay is None and not self.header_ok:
            # The log pointer is written after every record: the layout in which it points straight
            # behind the record it should is the one the gauge was logging in. (By numbers alone an
            # old log of the other layout wins until the new one has caught up with it.)
            pointed = next((lay for lay in LAYOUTS if self._pointer_fits(lay)), None)
            self.lay = pointed
        if self.lay is None:
            self.lay = max(LAYOUTS, key=lambda lay: sum(1 for r in self._ring(lay) if r is not None))
        lay = self.lay
        if self.other_layout:
            self.notes.append("the chip was last formatted for record layout %d (%d-byte records, %d "
                              "slots)%s. A format does not wipe the "
                              "ring: below is what is left on it of layout %d"
                              % (version, rec_size, capacity,
                                 "" if named else ", which this tool does not read", lay.version))
            if named and named.version < 5 <= lay.version:
                self.notes.append("the ring of layout %d runs through the impact captures' part of the chip: "
                                  "if %d records or more have been logged since that format, captures listed "
                                  "below may hold samples that are not theirs"
                                  % (named.version, (ADDR_EVENTS - ADDR_LOG) // named.rec_size))
        elif not self.header_ok:
            self.notes.append("the chip's header is unreadable - reading the records as layout %d anyway"
                              % lay.version)

        # Every slot of the ring whose own CRC passes.
        self.slots = self._ring(lay)

        self.order_known = self.header_ok or pointed is not None    # which of two logs is the newer: see beneath

        # The head pointer: two slots, the newest valid one wins (as framLogInit()).
        self.pointers = []
        best = None
        for slot in range(2):
            raw = data[ADDR_LOGPTR + slot * 16:ADDR_LOGPTR + (slot + 1) * 16]
            next_seq, next_idx, session, _pad, crc = struct.unpack(PTR_FMT, raw)
            good = (crc16(raw[:-2]) == crc and next_idx < lay.capacity and next_seq != 0
                    and not self.other_layout)
            self.pointers.append((next_seq, next_idx, session) if good else None)
            if good and (best is None or next_seq > best[0]):
                best = (next_seq, next_idx, session)
        self.pointer_inferred = best is None and not self.other_layout
        self.end_unsure = None
        if self.other_layout:
            best = (1, 0, 0)                    # no log of this layout: every record is a leftover
        elif best is None:
            best = self._guess_head()
        # What the gauge itself would show of this chip. With its header or both
        # pointers gone it shows nothing: at the next power-up it formats, or
        # restarts the log, and the records below become leftovers.
        self.gauge_sees = self.header_ok and not self.other_layout and not self.pointer_inferred
        self.next_seq, self.next_idx, self.ptr_session = best
        self._sort()

        # The impact captures, in slot order. Each vouches for itself (magic, CRC), so they
        # are read whatever state the rest of the chip is in - but not from a chip of the
        # layout before them, whose ring ran through that part of the chip.
        self.captures = []
        if self.lay.version >= 5:
            self.captures = [c for c in (Capture.read(data, slot) for slot in range(EVENT_SLOTS))
                             if c is not None]

        self.fuel = None            # the newest valid fuel record: (seq, remaining, burned)
        for slot in range(FUEL_SLOTS):
            raw = data[ADDR_FUEL + slot * 32:ADDR_FUEL + (slot + 1) * 32]
            seq, remaining, burned, _flags, _pad, crc = struct.unpack(FUEL_FMT, raw)
            if (crc16(raw[:-2]) == crc and seq and not self.other_layout
                    and (self.fuel is None or seq > self.fuel[0])):
                self.fuel = (seq, remaining, burned)

    @functools.cached_property
    def beneath(self):
        """The other way round: records of the other layout, from before the chip was formatted for
        this one - (layout, how many), or None. Three in a row at the least: in thousands of slots
        one can pass a 16-bit check by chance, and a few old ones lie where nothing ever writes
        (between the ring and the captures, and behind the last byte of each capture)."""
        for other in LAYOUTS:
            if other is not self.lay and not self.other_layout:
                ring = [r is not None for r in self._ring(other)]
                if any(a and b and c for a, b, c in zip(ring, ring[1:], ring[2:])):
                    return other.version, sum(ring)
        return None

    def _pointer_fits(self, lay):
        """Does the newest log pointer that reads point straight behind the record it should - in this layout?"""
        best = None
        for slot in range(2):
            raw = self.data[ADDR_LOGPTR + slot * 16:ADDR_LOGPTR + (slot + 1) * 16]
            next_seq, next_idx, _session, _pad, crc = struct.unpack(PTR_FMT, raw)
            if crc16(raw[:-2]) == crc and next_seq and (best is None or next_seq > best[0]):
                best = (next_seq, next_idx)
        if best is None or best[0] < 2 or best[1] >= lay.capacity:
            return False
        last = self._ring(lay)[(best[1] - 1) % lay.capacity]
        return last is not None and last.seq == best[0] - 1

    def _ring(self, lay):
        """The ring read as one layout: a Record for every slot whose own CRC passes."""
        slots = []
        for idx in range(lay.capacity):
            raw = self.data[ADDR_LOG + idx * lay.rec_size:ADDR_LOG + (idx + 1) * lay.rec_size]
            good = crc16(raw[:-2]) == struct.unpack_from("<H", raw, lay.rec_size - 2)[0]
            slots.append(Record(idx, raw, lay) if good else None)
        return slots

    def _guess_head(self):
        """Both pointers are unreadable: where does the log end? Not at the highest
        number on the chip. A format starts the log again at slot 0, and what the
        new log has not yet overwritten lies beyond it carrying numbers that run
        straight on from it - an older log's. So: from the start of the ring, for
        as long as each slot holds the number it should and its record can follow
        the one before in session and clock. A damaged slot is stepped over: the
        numbers beyond it say whether the log goes on.

        That finds the end wherever the old log's record cannot follow. Where it
        can - same or next session number, a later time of day - nothing on the
        chip marks the seam, and the places it could be are named (end_unsure)."""
        self.end_unsure = None
        first = next((r for r in self.slots if r is not None), None)
        if first is None:
            return (1, 0, 0)
        base, last, soft = first.seq - first.idx, first, []
        for idx in range(first.idx + 1, self.lay.capacity):
            rec = self.slots[idx]
            if rec is None:
                continue
            gap = idx - last.idx                # 1, or more across damaged slots
            fit = _follows(last, rec)
            if not fit and gap > 1 and rec.session != last.session:
                fit = 1 if (rec.session - last.session) & 0xFF <= gap else 0
            if rec.seq != base + idx or not fit:
                break
            if fit == 1 and gap == 1:
                soft.append((last, rec))
            last = rec
        self.notes.append("both log pointers are unreadable%s - the log is taken to end at #%d, where "
                          "the records stop following one another from the start of the ring"
                          % (", and so are the first %d slot(s) of the ring" % first.idx if first.idx else "",
                             last.seq))
        if soft and (not self.header_ok or self.format_count != 1):
            places = "; ".join("after %s (next: %s)" % (_at(a), _at(b)) for a, b in soft[:4])
            self.end_unsure = (
                "%s, so an older log may lie behind the current one. If one does, the log ends "
                "earlier than #%d: at a place where a record does not come within seconds of the one "
                "before - %s%s - and what follows it is the older log's. Nothing on the chip says"
                % ("the chip has been formatted %d times" % self.format_count if self.header_ok
                   else "the chip's header is unreadable", last.seq, places,
                   " and %d more" % (len(soft) - 4) if len(soft) > 4 else ""))
            self.notes.append(self.end_unsure)
        return (last.seq + 1, (last.idx + 1) % self.lay.capacity, last.session)

    def _sort(self):
        cap, nseq, nidx = self.lay.capacity, self.next_seq, self.next_idx
        reach = min(cap, nseq - 1)              # how far back the numbering goes

        def at(step):                           # the slot 'step' records behind the head
            idx, want = (nidx + cap - 1 - step) % cap, nseq - 1 - step
            rec = self.slots[idx]
            return idx, want, rec if rec is not None and rec.seq == want else None

        # History: back from the head while the records are intact and numbered in
        # step - exactly the firmware's own walk, so exactly what its 'l' prints.
        self.history, step = [], 0
        while step < reach:
            rec = at(step)[2]
            if rec is None:
                break
            self.history.append(rec)
            step += 1
        self.history.reverse()

        # Beyond the break: the firmware stops there. The numbering does not, so
        # any slot further back that holds the record number it should is real.
        self.older, self.unreadable = [], []
        for step in range(step, reach):
            idx, want, rec = at(step)
            if rec is not None:
                self.older.append(rec)
            else:
                self.unreadable.append((idx, want))
        self.older.reverse()
        self.unreadable.reverse()

        mine = {r.idx for r in self.history + self.older}
        strays = [r for r in self.slots if r is not None and r.idx not in mine]

        self.tail, self.doubt = None, None
        verdict = self._next_slot(strays)
        if verdict == "tail":
            self.tail = self.slots[nidx]
        elif verdict == "doubt":
            self.doubt = self.slots[nidx]
        if self.tail is not None or self.doubt is not None:
            # On a full ring that slot held the oldest record. It is not damaged;
            # the newest one was written over it.
            self.unreadable = [(idx, want) for idx, want in self.unreadable if idx != nidx]

        # What is left belongs to no part of the current log. In the order it
        # lies in the ring, cut wherever one record does not follow the last:
        # two formats leave two old logs behind, and the numbers of one can run
        # straight on into the other.
        used = mine | {r.idx for r in (self.tail, self.doubt) if r is not None}
        runs = []
        for rec in strays:
            if rec.idx in used:
                continue
            last = runs[-1][-1] if runs else None
            if last is not None and rec.idx == last.idx + 1 and rec.seq == last.seq + 1 and _follows(last, rec):
                runs[-1].append(rec)
            else:
                runs.append([rec])
        if len(runs) > 1:                       # a run that goes round the end of the ring is one run
            first, last = runs[0][0], runs[-1][-1]
            if first.idx == 0 and last.idx == cap - 1 and first.seq == last.seq + 1 and _follows(last, first):
                runs[0] = runs.pop() + runs[0]
        self.leftover_runs = sorted(runs, key=lambda run: (run[0].seq, run[0].idx))
        self.leftovers = [rec for run in self.leftover_runs for rec in run]

    def _next_slot(self, strays):
        """The slot the next record would go to. If it already holds that very record,
        the record was written and the power went before its pointer was: 'tail'.
        After a format the same slot can hold something else with the same number -
        every log starts again at slot 0 with #1, so an old log's record of that
        number sits exactly there until it is overwritten. The number cannot tell
        the two apart; what the record carries sometimes can.

        'tail' is said only on evidence (tail_why): this log has been right round
        the ring, so nothing older is left on it; or the record comes seconds after
        the last one, in the same power-up, and does not run on into an old log
        behind it. A record that cannot have followed the last one, or that runs
        on into what lies behind, is a leftover. Anything else is 'doubt': it is
        shown, and kept out of the log. (A header that says "formatted once" does
        not rule an older log out: a chip whose header was lost is formatted anew
        with the count back at one.)"""
        cap, nseq, nidx, session = self.lay.capacity, self.next_seq, self.next_idx, self.ptr_session
        cand = self.slots[nidx]
        self.tail_why = self.doubt_how = None
        if (cand is None or cand.seq != nseq or not self.gauge_sees
                or cand.session not in (session, (session + 1) & 0xFF)):
            return None
        if nseq > cap:
            self.tail_why = "this log has been right round the ring, so no older record has that number"
            return "tail"
        prev = self.history[-1] if self.history else None
        back = _follows(prev, cand) if prev is not None else 1
        after = self.slots[(nidx + 1) % cap]
        runs_on = after is not None and after.seq == nseq + 1 and _follows(cand, after) == 2
        alone = not any(r is not cand for r in strays)      # nothing else here is from an earlier log
        if not back and not alone:
            return None                         # its clock is against it, and an old log lies around
        if back == 2 and not runs_on:
            self.tail_why = "it comes %d s after #%d, in the same power-up" % (
                (cand.secs - prev.secs) % 86400, prev.seq)
            return "tail"
        if back == 1 and runs_on:
            return None                         # it belongs with the old log behind it
        if prev is None:
            how = "this log has no record before it"
        elif cand.session != prev.session:
            how = "its session number is the one after #%d's" % prev.seq
        elif cand.secs is None or prev.secs is None:
            how = "it has #%d's session number, and there is no clock to go by" % prev.seq
        elif not back:
            how = "it has #%d's session number, but by its clock it was written %s BEFORE it - or more " \
                  "than half a day after" % (prev.seq, _gap((prev.secs - cand.secs) % 86400))
        else:
            how = "by its clock it was written %s after #%d, under the same session number" % (
                _gap((cand.secs - prev.secs) % 86400), prev.seq)
        if runs_on:
            how += ", and seconds before the old record that lies behind it"
        if alone:
            how += "; nothing else on the chip is from an earlier log"
        self.doubt_how = how
        return "doubt"

    def records(self, strict=False):
        """strict: what the gauge's own dump shows. Otherwise everything recoverable, in order."""
        if strict:
            return list(self.history) if self.gauge_sees else []
        return self.older + self.history + ([self.tail] if self.tail is not None else [])

    def csv(self, strict=False, records=None):
        records = self.records(strict) if records is None else records
        return "".join(line + "\n" for line in [self.lay.csv_header] + [r.csv() for r in records])

    def report(self):
        out = ["chip image: layout %s, formatted %s time(s)" % (
            self.version if self.header_ok else "?", self.format_count if self.header_ok else "?")]
        out += ["note: " + n for n in self.notes]
        if not self.other_layout:
            out.append("log pointer%s: the next record is #%d, into slot %d (last session to log: %d)"
                       % (" (worked out, see above)" if self.pointer_inferred else "",
                          self.next_seq, self.next_idx, self.ptr_session))
            out.append("history: %s" % _span(
                self.history, "what the gauge's own dump shows" if self.gauge_sees else
                "pieced together here - the gauge itself would show none of it: at its next "
                "power-up it starts the log afresh"))
        if self.older or self.unreadable:
            out.append("behind %d unreadable record(s): %s" % (
                len(self.unreadable), _span(self.older, "recovered; the gauge's dump stops short of these")))
            shown = ", ".join("#%d" % want for _idx, want in self.unreadable[:8])
            out.append("  unreadable: %s%s" % (shown, " ..." if len(self.unreadable) > 8 else ""))
        if self.tail is not None:
            out.append("written but never indexed: record #%d - the power went before the pointer "
                       "was updated, so the gauge would have overwritten it (taken for this log's "
                       "because %s)" % (self.tail.seq, self.tail_why))
        if self.doubt is not None:
            out.append("in the slot the next record goes to: a record #%d that fits both as the one "
                       "written when the power went and as one left over from before a format - "
                       "the chip does not say which (%s). It is not in the CSV. Its row:"
                       % (self.doubt.seq, self.doubt_how))
            out.append("  " + self.doubt.csv())
        if self.leftovers:
            spans = ", ".join("#%d to #%d%s" % (
                run[0].seq, run[-1].seq,
                " (%s to %s)" % (_clock(run[0].secs), _clock(run[-1].secs))
                if run[0].secs is not None and run[-1].secs is not None else "")
                for run in self.leftover_runs[:6])
            what = ("left over from before a format"
                    if self.format_count != 1 or not self.header_ok or self.other_layout else "outside the current numbering (in a slot a newer record never reached, "
                         "or left over from before a format)")
            out.append("%s: %d record(s) in %d run(s), %s%s in their old numbering (not in the CSV; "
                       "decode %s--leftovers FILE writes them out)"
                       % (what, len(self.leftovers), len(self.leftover_runs), spans,
                          " ..." if len(self.leftover_runs) > 6 else "",
                          "--layout %d " % self.lay.version if self.asked_for else ""))
        if self.beneath is not None and self.order_known:
            out.append("under this log: %d record(s) of record layout %d, from before the chip was formatted for "
                       "layout %d (new records and impact captures overwrite them; decode --layout %d --leftovers FILE "
                       "writes out what is left)" % (self.beneath[1], self.beneath[0], self.lay.version, self.beneath[0]))
        elif self.beneath is not None:
            out.append("the chip also holds %d record(s) of record layout %d. Its header would say which log is the "
                       "newer one, and does not read (decode --layout %d -o FILE reads those)"
                       % (self.beneath[1], self.beneath[0], self.beneath[0]))
        if self.fuel is not None:
            out.append("fuel record: %.3f gal remaining, %.3f gal burned in all (save #%d)"
                       % (self.fuel[1], self.fuel[2], self.fuel[0]))
        return out + self.impact_lines()

    def impact_lines(self):
        """The impact captures on the chip, each as the gauge's 'e' lists it."""
        if self.lay.version < 5:
            return []
        if not self.captures:
            return ["impact captures: none stored"]
        out = ["impact captures: %d of %d slots used" % (len(self.captures), EVENT_SLOTS)]
        for cap in self.captures:
            out += cap.summary("  ")
        return out

    def impacts_csv(self):
        return impacts_csv(self.captures)


# --- the impact captures (src/fram_events.cpp) -------------------------------------
# Eight slots of 4096 B at the top of the chip: two copies of a 64-byte header, then
# 100 blocks of 39 B - 12 frames of (lon, lat, vert) as one companded byte each, and the
# attitude at the block's end. What is printed below is what the gauge's own console
# prints for 'e' (the summaries) and 'E' (the waveforms), character for character.

EVENT_SLOTS, EVENT_SLOT_BYTES = 8, 4096
EVENT_MAGIC, EVENT_COMPLETE = 0xE30E, 2
EVENT_FMT = "<HBBII4B4BHBBBBHHHHhhhHHhhhH10sH"
EVENT_BLOCKS_AT, EVENT_BLOCK_BYTES = 128, 39
EVENT_FIELDS = ("magic state rev id log_seq session hh mm ss blocks_written blocks_total pre_blocks "
                "trigger_frame rate decim block_frames flags tps rpm full_scale trig100 peak100 "
                "peak_lon100 peak_lat100 peak_vert100 peak_frame over_ms dv_lon100 dv_lat100 "
                "dv_vert100 air_ms pad crc").split()
assert struct.calcsize(EVENT_FMT) == 64 and ADDR_EVENTS + EVENT_SLOTS * EVENT_SLOT_BYTES == CHIP_SIZE
IMPACT_HEADER = "impact_id,t_ms,lon_g,lat_g,vert_g,roll_deg,pitch_deg,yaw_dps"


def _expand(code, scale):
    """imuExpand() of src/imu_codec.h: g = full scale x (code / 127) squared, signed - in the
    gauge's single precision."""
    u = _f32(code / 127.0)
    square = _f32(u * u)
    return _f32((-square if code < 0 else square) * scale)


class Capture:
    """One impact capture off a chip image."""

    def __init__(self, slot, raw, data):
        self.slot, self.data = slot, data
        for name, value in zip(EVENT_FIELDS, struct.unpack(EVENT_FMT, raw)):
            setattr(self, name, value)

    @classmethod
    def read(cls, data, slot):
        """The slot's header as the firmware picks it (readHeader()): of the two copies,
        the newest whose magic and CRC are right. None: the slot holds no capture."""
        best = None
        for copy in range(2):
            at = ADDR_EVENTS + slot * EVENT_SLOT_BYTES + copy * 64
            raw = data[at:at + 64]
            magic, _state, rev, ident = struct.unpack_from("<HBBI", raw)
            if magic != EVENT_MAGIC or ident == 0 or crc16(raw[:-2]) != struct.unpack_from("<H", raw, 62)[0]:
                continue
            if best is None or ident > best.id or (ident == best.id and rev > best.rev):
                best = cls(slot, raw, data)
        return best

    @property
    def complete(self):
        return self.state == EVENT_COMPLETE

    def summary(self, lead=""):
        """printSummary(): three lines."""
        clock = "--:--:--" if self.hh == 0xFF else "%02u:%02u:%02u" % (self.hh, self.mm, self.ss)
        g = lambda hundredths: _f32(hundredths / 100.0)
        return [
            "%simpact %d (slot %d): %s, %d/%d blocks, session %d at %s, black-box seq %d" % (
                lead, self.id, self.slot,
                "complete" if self.complete else "INCOMPLETE (power lost while recording?)",
                self.blocks_written, self.blocks_total, self.session, clock, self.log_seq),
            "%s  peak %.2f g (lon %+.2f, lat %+.2f, vert %+.2f), dv lon %+.2f lat %+.2f vert %+.2f m/s, "
            "%d ms over %.1f g, air %d ms" % (
                lead, g(self.peak100), g(self.peak_lon100), g(self.peak_lat100), g(self.peak_vert100),
                g(self.dv_lon100), g(self.dv_lat100), g(self.dv_vert100), self.over_ms, g(self.trig100),
                self.air_ms),
            "%s  rpm %d, tps %d%%, flags:%s%s%s%s" % (
                lead, self.rpm, self.tps,
                " level-set" if self.flags & 0x01 else " NOT-level-set",
                "" if self.flags & 0x02 else " trim-unsettled",
                " SAMPLES-LOST" if self.flags & 0x04 else "",
                " SENSOR-CLIPPED" if self.flags & 0x08 else "")]

    def rows(self):
        """The waveform, one row per frame (framEventsDumpPump()): time zero is the trigger,
        and a block's attitude, taken at its end, stands on each of its rows. The gauge works
        in single precision; so does this."""
        frames = self.block_frames
        if frames == 0 or frames * 3 + 3 > EVENT_BLOCK_BYTES:
            return []
        frame_ms = _f32(_f32(1000.0 * self.decim) / (self.rate or 1))
        trigger = self.pre_blocks * frames + self.trigger_frame
        scale = float(self.full_scale)
        g = lambda code: _expand(code, scale)
        out = []
        room = (EVENT_SLOT_BYTES - EVENT_BLOCKS_AT) // EVENT_BLOCK_BYTES     # no further than the slot goes
        for block in range(min(self.blocks_written, room)):
            at = ADDR_EVENTS + self.slot * EVENT_SLOT_BYTES + EVENT_BLOCKS_AT + block * EVENT_BLOCK_BYTES
            blk = struct.unpack_from("%db" % (frames * 3 + 3), self.data, at)
            roll, pitch, yaw = blk[frames * 3] * 2, blk[frames * 3 + 1], blk[frames * 3 + 2] * 4
            for f in range(frames):
                n = block * frames + f
                out.append("%d,%.1f,%.2f,%.2f,%.2f,%d,%d,%d" % (
                    self.id, _f32((n - trigger) * frame_ms), g(blk[f * 3]), g(blk[f * 3 + 1]),
                    g(blk[f * 3 + 2]), roll, pitch, yaw))
        return out


def impacts_csv(captures):
    """The waveforms of all captures as the gauge's 'E' prints them: oldest first, each
    under its summary as three note lines that start with '# '."""
    lines = [IMPACT_HEADER]
    for cap in sorted(captures, key=lambda c: c.id):
        lines += cap.summary("# ") + cap.rows()
    return "".join(line + "\n" for line in lines)


def _at(rec):
    """'#12 at 10:00:12, session 3' - a record, for a note."""
    return "#%d%s, session %d" % (rec.seq, "" if rec.secs is None else " at " + _clock(rec.secs), rec.session)


def _span(records, what):
    if not records:
        return "no records"
    return "%d records, #%d to #%d (%s)" % (len(records), records[0].seq, records[-1].seq, what)


# --- the summary -------------------------------------------------------------------

def _clock(secs):
    return "%02d:%02d:%02d" % (secs // 3600, secs // 60 % 60, secs % 60)


def _duration(secs):
    if secs >= 3600:
        return "%d h %02d min" % (secs // 3600, secs // 60 % 60)
    return "%d min %02d s" % (secs // 60, secs % 60) if secs >= 60 else "%d s" % secs


def recorder_state(info):
    """What a gauge's status line says its recorder is doing, in a sentence - or None when it is at rest.

    With the engine not turning the firmware records for offmax seconds at most (LOG_ENGINE_OFF_MAX_S) and then
    stops until the engine turns: held=1 says that this is where it stands. Firmware from before that limit sends
    neither field, and keeps recording for as long as an alarm is up."""
    limit = _int(info.get("offmax"))
    words = None
    if limit:
        words = "%d minute%s" % (limit // 60, "" if limit == 60 else "s") if limit % 60 == 0 else "%d s" % limit
    recording = info.get("logging") == "1"
    used_up = bool(limit) and not recording and (_int(info.get("offrec")) or 0) >= limit
    if info.get("held") == "1" or used_up:
        return ("the gauge has stopped recording by itself: with the engine not turning it records %s at most, "
                "and that is used up. Nothing is recorded now, whatever alarm is up, until the engine turns or "
                "the gauge is powered up again" % (words or "for a limited time"))
    if not recording:
        return None
    if words:
        return ("the gauge is recording right now (the engine is turning, or an alarm is up or has just cleared). "
                "With the engine not turning it stops by itself after %s of recording" % words)
    return ("the gauge is recording right now (the engine is turning, or an alarm is up or has just cleared), and "
            "this firmware goes on for as long as an alarm stays up: once its memory is full, each record goes "
            "over the oldest one. Switch the gauge off when the files are saved")


def _gap(secs):
    """'3 s', '4 min 10 s', '7 h 0 min' - how far apart two records are."""
    h, m, sec = secs // 3600, secs // 60 % 60, secs % 60
    return "%d h %d min" % (h, m) if h else "%d min %d s" % (m, sec) if m else "%d s" % sec


def _fmt(value, pattern="%g"):
    return "-" if value is None else pattern % value


def split_sessions(rows):
    """Runs of rows from one power-up. A new one starts where the session number changes.
    Two records next to each other in the numbering with the same session number are one
    power-up, whatever the clock says: the gauge stores the number only when it writes
    a record, so the next power-up to record carries the next one - and it cannot set
    its own clock, so a step back in the time of day is the next day (the gauge stayed
    powered past midnight, or for hours without recording). Only across a hole in the
    numbering can one number name two power-ups - it wraps at 255, and starts again
    after a format - and there a clock that runs backwards splits them. (Rows from more
    than one log - 'decode --leftovers' - come with an empty line between the logs.)"""
    runs = []
    for row in rows:
        if not runs or not _carries_on(runs[-1][-1], row):
            runs.append([])
        runs[-1].append(row)
    return runs


def _carries_on(last, row):
    """row is of the same power-up as last, the row before it (the rule of split_sessions)."""
    return not (row.brk or last.session != row.session or (
        row.seq != last.seq + 1 and not _follows(last, row)))


def _cannot_follow(a, b):
    """b cannot have been written after a, if not straight after it, whatever the gauge
    was doing. From one power-up to the next the session number goes up by one; n numbers
    apart it can be up by as much as n, since every record between them may have been a
    power-up of its own - one whose record was never written still left its number
    behind, in the pointer. And by one more than that: a power-up can use up a session
    number and leave no record of its own even in the slot it wrote to - its write failed,
    and the slot held this log's own record of that number, put there by a power-up that
    lost power before the pointer was moved on. Within one power-up the clock is set or it
    is not (the gauge cannot set it: a power-up starts with the clock it has), and the
    gauge writes one record a second at most (its 1 s tick), so records n numbers apart
    are at least n - 1 s apart on the clock (whole seconds, and a tick can run late).
    A time cell that does not read as a time proves nothing.

    A clock that runs backwards is not on this list. The records carry no date, and a
    gauge left powered writes the next record of the same power-up most of a day later:
    that looks the same."""
    if a.session is None or b.session is None:
        return False
    n = b.seq - a.seq
    if a.session != b.session:
        return (b.session - a.session) & 0xFF > n + 1
    if a.odd_time or b.odd_time:
        return False
    if (a.secs is None) != (b.secs is None):
        return True
    return a.secs is not None and (b.secs - a.secs) % 86400 < n - 1


def _skips_a_session(a, b):
    """b's session number is one further on from a's than the numbers between them allow for
    - the one step more that _cannot_follow lets pass. A power-up that left no record at all
    does that, and it takes a power cut at the wrong millisecond and a failed write at the
    next power-up. An older log's record does it far more easily. So it is no proof of
    anything, and it does make the two records suspects."""
    return (a.session is not None and b.session is not None and a.session != b.session
            and (b.session - a.session) & 0xFF == b.seq - a.seq + 1)


def _can_follow(a, b):
    """Nothing in their session numbers and clocks is against b having been written after
    a: none of the proofs of _cannot_follow, and within one power-up the clock does not
    run backwards (_follows: less than half a day on counts as forwards). The second is
    how the records most likely lie, not a proof: it makes a record a suspect, and never
    more than that."""
    return not _cannot_follow(a, b) and (a.session != b.session or bool(_follows(a, b)))


def _in_step(a, b):
    """a and b, whichever comes first, keep step: the same session number, and as far apart
    on the clock as their numbers say for one stretch of recording - a record every second
    or every two, so n numbers on is n - 1 to 2 n + 2 s later (whole seconds, and a tick
    can run late). Two records of one stretch do. An older log's record does with a record
    of this one by chance only: its clock would have to be within seconds of this log's."""
    if b.seq < a.seq:
        a, b = b, a
    if a.session is None or a.session != b.session or a.secs is None or b.secs is None:
        return False
    n = b.seq - a.seq
    return n - 1 <= (b.secs - a.secs) % 86400 <= 2 * n + 2


# Records on either side of a knot of suspects that are settled with it. Three: one outage of the
# bus can cost four records in a row and no more - the eighth failed transfer in a row gives the
# chip up (FRAM_MAX_CONSEC_ERRS), and a record is two transfers. A bus that fails on and off can
# cost more, and then this rule reads the log the wrong way round: what it says is the likeliest
# reading, never a proof (STRAY_RUN old records in a row are what it takes).
STRAY_REACH = 3
STRAY_RUN = STRAY_REACH + 2
STRAY_NEAR_S = 900  # a clock alone shows a record out of place only this far from both the records it stands between
STRAY_KNOT = 12     # suspects standing together beyond which no attempt is made to tell them apart


def stray_report(rows):
    """The rows that do not fit where they stand, as (index, index of the record before,
    index of the record after, kind) - before and after being the nearest rows that stay
    (None where the log begins or ends first). A healthy log has none: the
    gauge numbers its records and its power-ups in step and cannot set its clock. A chip
    that has been formatted can have them: every log starts again at slot 0 with #1, so
    when the write of a record fails on the bus, its slot still holds an older log's
    record of the same number - and the gauge's own dump prints that one in its place.

    What gives one away: one to four records, in unbroken numbering, between two of the
    same power-up - with another session number, or a time that does not lie between
    theirs. (The two must be able to be one power-up's: see _can_follow.) And two records
    next to each other in the numbering of which the second cannot have been written
    after the first (_cannot_follow), or only after a power-up that left no record
    (_skips_a_session): one of the two is not this log's, or most likely not - that is
    all there is to go by where one power-up ends and the next begins, and at the last
    record of the log.

    Neither test says which record it is. An old record makes a pair with a good one a few
    numbers on - they share a session number - and the pair then accuses the good records
    between them; where one power-up ends and the next begins, the good record and the
    old one accuse each other. So each knot of suspects is settled together with the
    three records on either side of it (STRAY_REACH), by what the log can bear out: every
    way of leaving records out so that no fault is left among the rest is a reading of
    the log - one that needs a power-up that left no record only if no other does - and a
    reading that leaves out more than another one needs is no reading of its own. A
    fault is what cannot be, whatever the gauge was doing: a record that
    cannot have been written after the one before it, or one standing between two that
    keep step (_in_step) without coming between them. A clock that only runs backwards is
    no fault: the records carry no date, and a gauge left powered writes the next record
    of the same power-up most of a day later. A reading leaves out one stretch of
    records - one write that failed, or several in a row; that two stretches a few
    records apart failed is beyond this rule. Records that keep step are left out
    together or not at all, and none of them if they keep step with a record held for
    good: an old record keeps step with one of this log by chance only. If there is one
    reading, that is it. Otherwise the log does not say, and every record that some
    reading leaves out is named as a doubt. Nothing is decided by counting: one failed
    write is not so much likelier than two in a row that the fewer records could be
    called the old ones. 'kind' says how it came out:

      between   the records before and after are one power-up's, and it does not come
                between them
      fit       it cannot have been written after the record before it, or the record
                after it cannot have been written after it (_cannot_follow) - and those
                two fit together without it
      after     it stands where the log ends, and cannot have been written after the
                record before it ('before': where the log begins, the other way round)
      doubt     one of several records of which at least one is out of place, and the log
                does not show which
      maybe     it may not be this log's, and the log does not show it for certain either
                way: only its clock is against it, and not plainly (the two it stands
                between do not keep step, or its time is minutes from theirs), it goes
                with a record that cannot have been written where it stands, or nothing
                is left to hold it against

    Every kind but the last two takes a fault, or a clock plainly out of place: never a
    clock that only runs backwards, nor a session number that only skips one. Even so it
    is the likeliest reading and no proof - see STRAY_REACH. In a log of a handful, where
    every record is a suspect, nothing is left out; two records that cannot both be this
    log's, and stay, are for standing_faults() to name."""
    def one_power_up(a, c):                 # (without a session number there is nothing to tell by)
        return a.session is not None and a.session == c.session and _can_follow(a, c)

    def between(a, r, c):                   # (a and c: one power-up's)
        if r.session != a.session:
            return False
        if a.odd_time or r.odd_time or c.odd_time or (a.secs is None) != (c.secs is None):
            return True                         # (a time cell that is no time: no clock to go by)
        return (r.secs is None) == (a.secs is None) and (
            a.secs is None or (r.secs - a.secs) % 86400 <= (c.secs - a.secs) % 86400)

    def apart(x, y):                        # (on the clock, whichever way round is shorter)
        if x.secs is None or y.secs is None:
            return 0                            # (no clock to go by: nothing is plain)
        return min((x.secs - y.secs) % 86400, (y.secs - x.secs) % 86400)

    def nearest(i, step, skip, count):
        out = []
        while 0 <= i < len(rows) and len(out) < count:
            if rows[i + 1].brk if step < 0 else rows[i].brk:
                break                           # (an empty line: another log's from there on)
            if i not in skip:
                out.append(i)
            i += step
        return out

    def next_number(a, b):
        return b.seq == a.seq + 1 and not b.brk

    found = set()
    for i in range(len(rows) - 2):
        for g in range(2, STRAY_REACH + 3):
            if i + g >= len(rows) or not all(next_number(rows[k], rows[k + 1]) for k in range(i, i + g)):
                break
            a, c = rows[i], rows[i + g]
            if not one_power_up(a, c):
                continue
            odd = [k for k in range(i + 1, i + g) if not between(a, rows[k], c)]
            found.update(odd)
            if odd:                             # (two side by side, with later times, show only
                break                           #  against the record after the second)
    stand_between = set(found)

    # No pair stands around an old record where one power-up ends and the next begins, or
    # around the last record of the log. But of two records next to each other in the
    # numbering, one is not this log's if the session number steps by anything but nought
    # or one, or if it stays and only one of the two has a time. Both are suspects. (A
    # clock that runs backwards is no such proof: the records carry no date, and a gauge
    # left powered can write the next record of the same power-up most of a day later.)
    # (... and so are two of which the second is a session number further on than a power-up
    # between them accounts for: that takes a power-up that left no record - see
    # _skips_a_session - and no fault is made of it.)
    for i in range(len(rows) - 1):
        if next_number(rows[i], rows[i + 1]) and (_cannot_follow(rows[i], rows[i + 1])
                                                  or _skips_a_session(rows[i], rows[i + 1])):
            found.update((i, i + 1))

    out, doubt, soft = set(), set(), set()
    for p in sorted(found):
        if p - 1 in found and not rows[p].brk:
            continue                            # p: the first of a knot of suspects, p..q
        q = p
        while q + 1 in found and not rows[q + 1].brk:
            q += 1
        left = nearest(p - 1, -1, out, STRAY_REACH + 1)     # the records the knot stands after, nearest first
        right = nearest(q + 1, 1, found, STRAY_REACH + 1)   # ... and those on its other side
        knot = list(range(p, q + 1))
        # (the three on either side are suspects too - an old record may have accused the
        # rest, and up to four writes can fail in a row. The fourth is what they are held
        # against. Where the log begins or ends before a fourth there is nothing to hold
        # them against, and nothing on that side is taken for good.)
        suspects = left[:STRAY_REACH] + knot + right[:STRAY_REACH]
        if len(suspects) > STRAY_KNOT:
            doubt.update(knot)
            out.update(knot)
            continue
        chain = left[::-1] + knot + right

        place = {k: n for n, k in enumerate(chain)}

        def faults(kept):
            """In how many places these records cannot all be this log's: one that cannot have
            been written after the one before it (_cannot_follow), and one that stands
            between two that keep step without coming between them. That is all that
            counts here - a clock that only runs backwards does not."""
            n = sum(1 for x, y in zip(kept, kept[1:]) if _cannot_follow(x, y))
            for j in range(1, len(kept) - 1):
                if any(_in_step(kept[i], kept[k]) and not between(kept[i], kept[j], kept[k])
                       for i in range(j) for k in range(j + 1, len(kept))):
                    n += 1
            return n

        def unlikely(kept):
            """In how many places these records can all be this log's only by something rare: a
            power-up that left no record at all (_skips_a_session)."""
            return sum(1 for x, y in zip(kept, kept[1:]) if _skips_a_session(x, y))

        def readings(units):
            """The ways of leaving whole units out that leave the fewest faults among the
            records left - and, of those, the fewest places that take something rare - each
            no more than it needs; and how many faults those leave. What is left out is one
            stretch of the records: one write that failed, or several in a row. (Two
            stretches a few records apart are beyond this rule.)"""
            ways = []
            for mask in range(1 << len(units)):
                drop = frozenset(k for n, unit in enumerate(units) if mask >> n & 1 for k in unit)
                if drop and max(place[k] for k in drop) - min(place[k] for k in drop) >= len(drop):
                    continue
                kept = [rows[k] for k in chain if k not in drop]
                ways.append(((faults(kept), unlikely(kept)), drop))
            least = min(score for score, _drop in ways)
            fits = [drop for score, drop in ways if score == least]
            return [d for d in fits if not any(e < d for e in fits)], least[0]

        # Records that keep step stand or fall together: an old record keeps step with a
        # record of this log by chance only. So what can be left out is a whole set of
        # records in step with one another - and none of a set that reaches a record held
        # for good.
        sets = {k: {k} for k in chain}
        for n, x in enumerate(chain):
            for y in chain[n + 1:]:
                if sets[x] is not sets[y] and _in_step(rows[x], rows[y]):
                    sets[x] |= sets[y]
                    for k in sets[y]:
                        sets[k] = sets[x]
        units = []
        for k in suspects:
            if sets[k] <= set(suspects) and sets[k] not in units:
                units.append(sets[k])
        ways, broken = readings(units)
        sure = len(ways) == 1
        if broken:
            # Leaving out whole sets does not clear the faults: the clocks themselves
            # mislead (two logs that agree to the second). Then record by record.
            ways, _broken = readings([{k} for k in suspects])
            sure = len(ways) == 1
        gone = set().union(*ways)
        if not sure:
            doubt.update(gone)
        out.update(gone)
    # What the first test found and the settling let stand - no fault to it, only a clock
    # that does not run on - is held once more against the two it now stands between. If
    # it still does not come between them it is named, and not for certain: a gauge left
    # powered for a day writes records like that.
    for k in sorted(found - out):
        a, c = nearest(k - 1, -1, out, 1), nearest(k + 1, 1, out | found - {k}, 1)
        if a and c and one_power_up(rows[a[0]], rows[c[0]]) and not between(rows[a[0]], rows[k], rows[c[0]]):
            out.add(k)
            soft.add(k)

    maybe = set()
    if len(out) == len(rows):
        # Every record a suspect: a log of a handful, with nothing to hold any of them
        # against. Then only what the first test pointed at is named, and none of it for
        # certain - and nothing at all if that, too, is every record there is. (Two
        # records of which the second cannot follow the first stay, both of them:
        # standing_faults() names them.)
        out = maybe = stand_between
        if len(out) == len(rows):
            return []
    report = []
    for k in sorted(out):
        a, c = (nearest(k - 1, -1, out, 1) or [None])[0], (nearest(k + 1, 1, out, 1) or [None])[0]
        r, ra, rc = rows[k], None if a is None else rows[a], None if c is None else rows[c]
        if k in maybe or k in soft or (ra is None and rc is None):
            kind = "maybe"
        elif k in doubt:
            kind = "doubt"
        elif rc is None:                        # (where the log ends: only the record before it to go by)
            kind = "after" if _cannot_follow(ra, r) else "maybe"
        elif ra is None:
            kind = "before" if _cannot_follow(r, rc) else "maybe"
        elif one_power_up(ra, rc) and not between(ra, r, rc):
            # A proof where one of the two cannot have been written next to it - or its clock
            # alone is against it, plainly: the two keep step, and its time is far from
            # both. (By minutes proves nothing: then the older log's clock ran close to this
            # one's, and a record of it can as well be one of the two - keeping step with
            # the other by chance.)
            plain = _cannot_follow(ra, r) or _cannot_follow(r, rc) or (
                _in_step(ra, rc) and min(apart(r, ra), apart(r, rc)) >= STRAY_NEAR_S)
            kind = "between" if plain else "maybe"
        elif not _cannot_follow(ra, rc) and (_cannot_follow(ra, r) or _cannot_follow(r, rc)):
            kind = "fit"
        else:                                   # (left out with others, and nothing against it alone)
            kind = "maybe"
        report.append((k, a, c, kind))
    return report


def strays_among(rows):
    """The rows stray_report() leaves out."""
    return [rows[k] for k, _before, _after, _kind in stray_report(rows)]


def _run_span(timed):
    """Seconds from the first to the last timed record of one power-up. Time only runs
    forward within one (see split_sessions), so a step back is the next day."""
    day, prev = 0, None
    for row in timed:
        if prev is not None and row.secs - prev < -60:
            day += 86400
        prev = row.secs
    return timed[-1].secs + day - timed[0].secs


def _turning(row):
    """The record's rpm is above zero. That is half of the firmware's own test for a
    turning engine; the other half is that the engine computer is on line - see
    stale_rows()."""
    return (row.num("rpm") or 0) > 0


# What the gauge has from the engine computer over CAN, as columns of the CSV.
ECU_CELLS = ("rpm", "oil_psi", "oil_C", "clt_C", "map_kPa", "tps", "lambda", "lambda_tgt",
             "batt_V", "inj_duty")


def _ecu(row):
    return tuple(row.cells.get(c) for c in ECU_CELLS)


def _next_in_line(a, b):
    """b is the record the gauge wrote straight after a, in the same power-up."""
    return a.seq is not None and b.seq == a.seq + 1 and _carries_on(a, b)


def _within(a, b, secs, count):
    """b lies at most 'secs' s after a by the clock - or, where one of them has no clock,
    'count' says whether it is near enough."""
    if a.secs is None or b.secs is None:
        return count
    return (b.secs - a.secs) % 86400 <= secs


# NO CAN comes up some 3.5 s after the engine computer's last message: 0.5 s until a message counts
# as missing, 3 s for the alarm. So a record written after that message and before the alarm lies
# less than 4 s before the first record that could have shown it - and records are written on a 1 s
# tick, so on the gauge's clock, which counts whole seconds, it is 3 s before it at most. Where the
# log has no clock, four records are taken for that (one a second is the most the gauge writes).
BLIND_S, BLIND_RECORDS = 3, 4


def stale_rows(rows):
    """id()s of the rows whose rpm is not live: the last one the gauge received, logged
    again. The firmware writes ecu.rpm as it stands, so when the engine computer stops
    talking (a cut harness, a dead feed, the key turned off with the gauge still powered)
    every record from then on repeats the last readings received, to the digit, for as
    long as the gauge records.

    The log has no flag for that. It has NO CAN - but that alarm says that ANY of the
    nine messages the gauge reads from the engine computer has been missing for 3 s
    (alarms.cpp: condNoCan is !ecuDataComplete()), not that the rpm message has. With only
    the target-AFR broadcast switched off, NO CAN is up on a healthy, running engine. So a
    record's rpm is taken for stale when

      - it carries NO CAN and repeats the record written straight before it in every
        engine reading: the computer is quiet. (rusEFI sends its own messages in one
        burst. Where any reading still moves they are arriving, the rpm with them: an rpm
        that holds for a few records while oil pressure, MAP or lambda move is an engine
        holding its speed.) A record under NO CAN with no record straight before it to
        compare with - the first of its power-up, or the first after a hole in the
        numbering - is taken for stale as well: the log cannot say;
      - it is one of the records just before NO CAN comes up that already repeat the
        readings the alarm then comes up over (see BLIND_S). The first record to show
        those readings is the last live one.

    A record under NO CAN with a reading that has moved is live: a stale value cannot
    change."""
    def blind(row):
        return "NO CAN" in row.alarms

    def same(k):
        """Row k repeats the row written straight before it. None: there is no such row."""
        if k < 1 or k >= len(rows) or not _next_in_line(rows[k - 1], rows[k]):
            return None
        return _ecu(rows[k]) == _ecu(rows[k - 1])

    if not rows or "rpm" not in rows[0].cells:
        return {id(r) for r in rows if blind(r)}    # no such column: NO CAN is all there is to go by
    stale = {id(rows[k]) for k in range(len(rows)) if blind(rows[k]) and same(k) is not False}
    for j in range(1, len(rows)):
        if not blind(rows[j]) or blind(rows[j - 1]) or not same(j):
            continue                            # j: where NO CAN comes up, over readings that stand still
        k = j - 1
        while same(k) and _within(rows[k], rows[j - 1], BLIND_S, j - k <= BLIND_RECORDS):
            stale.add(id(rows[k]))
            k -= 1
    return stale


def end_repeats(run):
    """How many records at the end of a power-up may be the engine computer's last readings
    logged again: each repeats the record written straight before it in every engine
    reading, and lies within BLIND_S of the power-up's last record. A power-up that ends
    like that with the rpm above zero may have lost the engine computer in its last
    seconds - NO CAN never got the chance to come up. (Earlier records that agree are
    live: with the computer quiet since then, the alarm would be up.)"""
    if any(c not in run[-1].cells for c in ECU_CELLS):
        return 0
    k = 0
    while (k + 1 < len(run) and _next_in_line(run[-2 - k], run[-1 - k])
           and _ecu(run[-1 - k]) == _ecu(run[-2 - k])
           and _within(run[-1 - k], run[-1], BLIND_S, k < BLIND_RECORDS)):
        k += 1
    return k


def _table(out, rows, stale=()):
    out.append("  %7s %-8s %5s %4s %5s %5s %6s %5s %5s  %s" % (
        "#", "time", "rpm", "oil", "oil C", "clt C", "lambda", "batt", "fuel%", "alarms"))
    for r in rows:
        repeat = id(r) in stale and "NO CAN" not in r.alarms and _turning(r)
        out.append("  %7d %-8s %5s %4s %5s %5s %6s %5s %5s  %s%s" % (
            r.seq, r.time or "-", r.cells.get("rpm", ""), r.cells.get("oil_psi", ""),
            r.cells.get("oil_C", ""), r.cells.get("clt_C", ""), r.cells.get("lambda", ""),
            r.cells.get("batt_V", ""), r.cells.get("fuel_sender", ""),
            r.cells.get("alarms", "") or "-",
            "   <- repeats the last rpm received (NO CAN follows)" if repeat else ""))


def standing_faults(rows, left_out=()):
    """Pairs (i, j) of rows that stay, next to each other once the rows of left_out are gone,
    of which the second cannot have been written after the first (_cannot_follow) - a fault
    that stray_report found no reading for: more writes failed in a row than it sees
    across, or the log is a handful of records with nothing to hold them against. One of
    the two is not this log's, and nothing says which. They are named, and kept."""
    out, last = [], None
    for k, row in enumerate(rows):
        if row.brk:
            last = None                         # (an empty line: another log's from there on)
        if k in left_out:
            continue
        if (last is not None and row.seq is not None and rows[last].seq is not None
                and row.seq > rows[last].seq and _cannot_follow(rows[last], row)):
            out.append((last, k))
        last = k
    return out


AFTER_STOP = 3      # records shown after the engine's last turn, to show how it stopped
NUMBER_WORDS = ("no", "one", "two", "three", "four", "five", "six", "seven", "eight")
STRAY_CAVEAT = ("(Which record is the old one is the likeliest reading, not a proven one: it is the other "
                "way round if %s or more writes failed in a row there, or if writes failed in two places a "
                "few records apart.)" % NUMBER_WORDS[STRAY_RUN])


def summarise(rows, last=12, out=None, session=None):
    """The log in words. 'session': show only the power-ups with that session number."""
    out = [] if out is None else out
    report = stray_report(rows)
    left_out = {k for k, _a, _c, _kind in report}
    faults = standing_faults(rows, left_out)
    every = rows = list(rows)
    carry = False
    for k, row in enumerate(rows):          # (an empty line before a row that is left out stands
        if k in left_out:                   #  before the next row that is not - on a copy: the
            carry = carry or row.brk        #  caller's rows stay as they are)
        elif carry:
            if not row.brk:
                every[k] = copy.copy(row)
                every[k].brk = True
            carry = False
    strays = [rows[k] for k in sorted(left_out)]
    kept = [k for k in range(len(rows)) if k not in left_out]
    rows = [rows[k] for k in kept]
    # (left out after the last row that is left, in the same log: then the log does not end
    # where that row does)
    newest = rows[-1] if rows else None
    ending = []
    for k in range(kept[-1] + 1 if kept else 0, len(every) if kept else 0):
        if every[k].brk:
            break
        ending.append(every[k])
    stale = stale_rows(rows)                # on the whole log: a picked session is not cut out first
    runs = split_sessions(rows)
    picked = session is not None
    if picked:
        # By power-up, not by number: the number wraps at 255, so one number can name
        # two power-ups hours apart.
        have = sorted({r.session for r in rows if r.session is not None})
        runs = [run for run in runs if run[0].session == session]
        if not runs:
            raise Problem("no session %d in this log%s" % (
                session, " (it has %s)" % ", ".join(str(n) for n in have) if have else " - it is empty"))
        rows = [row for run in runs for row in run]
    if not rows:
        out.append("The log is empty.")
        return out
    # (with sessions picked out, the records between them are not missing: only a jump
    # inside a session is a gap)
    pairs = [pair for run in runs for pair in zip(run, run[1:])] if picked else zip(rows, rows[1:])
    gaps = sum(1 for a, b in pairs if b.seq != a.seq + 1)
    turning = lambda r: _turning(r) and id(r) not in stale
    no_rpm = lambda some: all(r.num("rpm") is None for r in some)
    if strays:                              # (a record left out here is not a gap in the numbering)
        gone = {r.seq for r in strays}
        gaps = sum(1 for a, b in pairs
                   if b.seq != a.seq + 1 and not all(n in gone for n in range(a.seq + 1, b.seq)))
    if picked:                              # (of the whole log, every one is told)
        # (... and of a picked session: what lies inside it, and what was left out right
        # before its first record or right after its last)
        edge = lambda e: any((e[1] is not None and every[e[1]] is run[-1])
                             or (e[2] is not None and every[e[2]] is run[0]) for run in runs)
        report = [e for e in report if rows[0].seq < every[e[0]].seq < rows[-1].seq or edge(e)
                  or any(every[e[0]] is x for x in ending) and rows[-1] is newest]
        shown = {id(r) for r in rows}
        faults = [(i, j) for i, j in faults if id(every[i]) in shown or id(every[j]) in shown]
    unsure = any(kind in ("doubt", "maybe") for _k, _a, _c, kind in report)
    out.append("%d records, #%d to #%d, in %d session(s)%s%s" % (
        len(rows), rows[0].seq, rows[-1].seq, len(runs),
        " - with %d gap(s) in the numbering" % gaps if gaps else "",
        " - and %d more that %s (see the NOTE)" % (
            len(report), "may not belong to it" if unsure else
            "does not fit in it" if len(report) == 1 else "do not fit in it") if report else ""))
    say = lambda x: "%s%s" % ("no session number" if x.session is None else "session %s" % x.session,
                              ", " + x.time if x.time else "")
    old = "an older log's record of the same number, still in its slot because"
    rules = ("from one record to the next a session number stays or goes up by one (by two where a "
             "power-up left no record), within one power-up the clock is set or it is not, and the "
             "gauge writes one record a second at most")
    n = 0
    while n < len(report):
        k, a, c, kind = report[n]
        r, ra, rc = every[k], None if a is None else every[a], None if c is None else every[c]
        where = (", between #%d (%s) and #%d (%s)," % (ra.seq, say(ra), rc.seq, say(rc)) if ra and rc
                 else ", after #%d (%s), where the log ends," % (ra.seq, say(ra)) if ra
                 else ", before #%d (%s), where the log begins," % (rc.seq, say(rc)) if rc
                 else "")                   # (no record is left to hold it against)
        group = [r]
        while kind == "doubt" and n + 1 < len(report) and report[n + 1][1:] == (a, c, kind):
            n += 1
            group.append(every[report[n][0]])
        n += 1
        if kind == "between":
            out.append("NOTE: record #%d (%s) does not fit where it stands: #%d before it and "
                       "#%d after it are from one power-up (%s and %s), and it does not come between them. "
                       "It is most likely %s the write of the real #%d failed. It is left out of what "
                       "follows. Its row:"
                       % (r.seq, say(r), ra.seq, rc.seq, say(ra), rc.time or "the clock not set", old, r.seq))
        elif kind == "fit":
            out.append("NOTE: record #%d (%s) does not fit where it stands: %s. By that it "
                       "does not go between #%d (%s) and #%d (%s), which fit together without it. It is "
                       "most likely %s the write of the real #%d failed. It is left out of what follows. "
                       "Its row:" % (r.seq, say(r), rules, ra.seq, say(ra), rc.seq, say(rc), old, r.seq))
        elif kind in ("after", "before"):
            rn = ra if kind == "after" else rc
            out.append("NOTE: record #%d (%s) does not fit %s #%d (%s), the record %s it, "
                       "where the log %s: %s. It is most likely %s the write of the real #%d failed. It is "
                       "left out of what follows. Its row:"
                       % (r.seq, say(r), kind, rn.seq, say(rn), "before" if kind == "after" else "after",
                          "ends" if kind == "after" else "begins", rules, old, r.seq))
        elif len(group) == 1:               # ('maybe' - or one of a doubt, apart from the others)
            out.append("NOTE: record #%d (%s)%s may not be this log's - the log does not show it for "
                       "certain either way. It may be %s a write failed. It is left out of what follows. "
                       "Its row:" % (r.seq, say(r), where, old))
        else:
            names = ["#%d (%s)" % (x.seq, say(x)) for x in group]
            out.append("NOTE: records %s and %s do not all fit where they stand%s and the log does not "
                       "show which of them is out of place. At least one is most likely %s a write "
                       "failed. They are left out of what follows. Their rows:"
                       % (", ".join(names[:-1]), names[-1], where or ",", old))
        for x in group:
            out.append("  " + ",".join(x.cells.values()))
    if any(kind not in ("doubt", "maybe") for _k, _a, _c, kind in report):
        out.append(STRAY_CAVEAT)
    for i, j in faults:
        out.append("NOTE: records #%d (%s) and #%d (%s) cannot both be this log's as they stand: %s. The log "
                   "does not show which of them is out of place - most likely one is %s a write failed, and "
                   "so may others near it be. Both are kept in what follows: read it with that in mind."
                   % (every[i].seq, say(every[i]), every[j].seq, say(every[j]), rules, old))
    if all(r.secs is None for r in rows):
        out.append("The gauge's clock was not set: no times in this log.")

    for run in runs:
        timed = [r for r in run if r.secs is not None]
        when = "clock not set"
        if timed:
            when = "%s to %s (%s)" % (timed[0].time, timed[-1].time, _duration(_run_span(timed)))
        out.append("")
        out.append("Session %s: %d records, #%d to #%d, %s" % (
            run[0].session, len(run), run[0].seq, run[-1].seq, when))
        if no_rpm(run):
            out.append("  no readable engine speed (rpm) in these records")
        elif not any(turning(r) for r in run):
            out.append("  no record shows the engine turning: where the rpm is above zero it is not seen "
                       "to move, with NO CAN showing - the last rpm the gauge received, as far as the "
                       "log can tell"
                       if any(_turning(r) for r in run) else
                       "  the engine never turned: the gauge was powered with an alarm showing")
        moving = sum(1 for r in run if "NO CAN" in r.alarms and id(r) not in stale)
        if moving:
            out.append("  NO CAN with engine readings moving in %d record(s): the engine computer was "
                       "talking there - the alarm was up for some of its messages only, or had not "
                       "cleared yet (2 s). A reading that does not move in those may be the last one "
                       "received" % moving)

        def stat(name, pick, only=None):
            vals = [r.num(name) for r in run if only is None or only(r)]
            vals = [v for v in vals if v is not None]
            return pick(vals) if vals else None

        running = lambda r: (r.num("rpm") or 0) > ENGINE_RUNNING_RPM
        out.append("  rpm max %s | oil min %s psi (engine running) | coolant max %s C | oil max %s C"
                   % (_fmt(stat("rpm", max)), _fmt(stat("oil_psi", min, running)),
                      _fmt(stat("clt_C", max)), _fmt(stat("oil_C", max))))
        out.append("  battery min %s V | fuel %s%% -> %s%% (sender), %s%% -> %s%% (calculated)"
                   % (_fmt(stat("batt_V", min, lambda r: (r.num("batt_V") or 0) > 0), "%.1f"),
                      _fmt(run[0].num("fuel_sender")), _fmt(run[-1].num("fuel_sender")),
                      _fmt(run[0].num("fuel_calc")), _fmt(run[-1].num("fuel_calc"))))

        seen = {}                               # label -> [rank, first row, last row, count]
        for row in run:
            for rank, label in row.active():
                entry = seen.setdefault(label, [rank, row, row, 0])
                entry[2], entry[3] = row, entry[3] + 1
        if seen:
            out.append("  alarms:")
            for label, (rank, first, lastrow, count) in sorted(
                    seen.items(), key=lambda kv: (kv[1][0], kv[1][1].seq)):
                where = "#%d" % first.seq + (" %s" % first.time if first.time else "")
                until = "#%d" % lastrow.seq + (" %s" % lastrow.time if lastrow.time else "")
                out.append("    %-18s %4d record(s), first %s, last %s" % (label, count, where, until))
        else:
            out.append("  alarms: none")
        for row in run:
            if row.cells.get("pdm_event"):
                out.append("  PDM event at #%d%s: %s, %s A" % (
                    row.seq, " " + row.time if row.time else "", row.cells["pdm_event"],
                    row.cells.get("event_A") or "?"))

    if not last:
        return out
    # The moment that matters is where the engine last turned - not the end of
    # the log, which is often the gauge sitting powered with an alarm up: after
    # the car stopped, or switched on again to take this very dump.
    stop = max((i for i, r in enumerate(rows) if turning(r)), default=None)
    out.append("")
    if ending and rows[-1] is newest:
        out.append("Mind the NOTE: %s after #%d, at the end of this log, %s left out here. So the log does "
                   "not end where this says: the gauge wrote, or tried to write, after #%d." % (
                       "1 record" if len(ending) == 1 else "%d records" % len(ending), newest.seq,
                       "is" if len(ending) == 1 else "are", newest.seq))
    # What is named without being sure, close to the end of the log and not at it: the records
    # after it have nothing behind them to be held against either.
    close = []
    if rows[-1] is newest:
        edge_seq = rows[-min(len(rows), STRAY_KNOT)].seq
        close = sorted({every[k].seq for k, _a, _c, kind in report
                        if kind in ("doubt", "maybe") and edge_seq <= every[k].seq < newest.seq}
                       | {every[k].seq for i, j in faults if every[j].seq >= edge_seq for k in (i, j)})
    if close:
        out.append("Mind the NOTE about %s, close to the end of this log: if the records after %s are an "
                   "older log's as well, the log does not end where this says." % (
                       "#%d" % close[0] if len(close) == 1 else "#%d and #%d" % tuple(close) if len(close) == 2
                       else "#%d to #%d" % (close[0], close[-1]), "it" if len(close) == 1 else "them"))
    scope = "session %d" % session if picked else "this log"
    if stop is None:
        tail = rows[-last:]
        if no_rpm(rows):
            out.append("%s has no readable engine speed (rpm), so nothing here can tell where the engine "
                       "last turned. Its last %d record(s):" % (scope[0].upper() + scope[1:], len(tail)))
        else:
            out.append(("No record in %s shows the engine turning: where the rpm is above zero it is "
                        "not seen to move, with NO CAN showing - that is the last rpm the gauge "
                        "received, as far as the log can tell, not a turning engine. Its last %d "
                        "record(s):" if any(_turning(r) for r in rows)
                        else "The engine does not turn anywhere in %s. Its last %d record(s):")
                       % (scope, len(tail)))
        _table(out, tail, stale)
        return out
    here = rows[stop]
    lead = rows[max(0, stop + 1 - last):stop + 1]
    after = rows[stop + 1:]
    run = next(run for run in runs if any(r is here for r in run))
    upto = next(i for i, r in enumerate(run) if r is here)
    same = run[upto + 1:]                       # the rest of that power-up
    shown = same[:AFTER_STOP]
    at = lambda r: "#%d%s" % (r.seq, " at " + r.time if r.time else "")
    where = "%s, session %s" % (at(here), here.session)
    # 'gone': the records straight after it whose rpm is not live - the gauge was no longer
    # receiving it, and in those the log cannot say whether the engine turned. 'back':
    # the first record after them, in that power-up, whose rpm is live again.
    gone = same[:next((i for i, r in enumerate(same) if id(r) not in stale), len(same))]
    back = same[len(gone)] if gone and len(gone) < len(same) else None
    and_after = ", and the first %d after" % len(shown) if shown else ""
    # A power-up that ends with the engine turning, in records that repeat one another.
    doubt = ""
    reps = 0 if same else end_repeats(run[:upto + 1])
    if reps:
        first = run[upto - reps]
        doubt = (" But the last %d records of that power-up, from %s, carry the same engine readings "
                 "to the digit: either they really stood still, or the engine computer went quiet "
                 "there and the recording ended before NO CAN could come up (it takes 3 s). The "
                 "last record sure to show live readings is #%d." % (reps + 1, at(first), first.seq))
    if not after:
        out.append("%s with the engine turning (%s).%s The last %d record(s):" % (
            "The records of session %d stop" % session if picked else "The log stops",
            where, doubt, len(lead)))
    elif gone:
        blind = [r for r in gone if "NO CAN" in r.alarms]
        since = "" if blind[0] is gone[0] else " from #%d (the alarm takes 3 s to come up)" % blind[0].seq
        if all(r.cells.get("rpm") == here.cells.get("rpm") for r in gone):
            words = ("The last record that shows the engine turning is %s. After it the rpm does not "
                     "move: %d record(s), to %s, repeat it to the digit, with NO CAN showing%s. That "
                     "is what a silent engine computer looks like in this log - the gauge logs the "
                     "last rpm it received - so those records do not show a turning engine" % (
                         where, len(gone), at(gone[-1]), since))
        else:
            # Another rpm than the last live one: across a hole in the numbering. The record after the
            # hole has nothing to be held against, and under NO CAN it is not taken for live.
            loose = next((r for prev, r in zip([here] + gone, gone) if r.seq != prev.seq + 1), gone[0])
            words = ("The last record that shows the engine turning is %s. After it the log cannot show "
                     "a live rpm: %d record(s), to %s, with NO CAN showing%s, and no record straight "
                     "before #%d to hold it against (a gap in the numbering). Under NO CAN the gauge may "
                     "be logging the last rpm it received, so those records do not show a turning engine" % (
                         where, len(gone), at(gone[-1]), since, loose.seq))
        if back is None:
            words += ", and the log does not say when the engine stopped."
        else:
            words += (". In %s the rpm is live again and %s: the engine stopped somewhere in "
                      "between, and the log does not say when." % (
                          at(back), "reads 0" if back.num("rpm") == 0 else "is not above zero"))
        out.append("%s The %d record(s) up to there%s:" % (words, len(lead), and_after))
    else:
        out.append("The engine last turns in %s.%s The %d record(s) up to there%s:" % (
            where, doubt, len(lead), and_after))
    _table(out, lead + shown, stale)
    rest = after[len(shown):]
    if rest:
        later = split_sessions([r for r in rest if all(r is not x for x in same)])
        parts = []
        stay = [r for r in rest if any(r is x for x in same)]
        if stay:
            parts.append("%d in the same session%s" % (
                len(stay), ", to " + stay[-1].time if stay[-1].time else ""))
        # ("engine stopped" only of records that read 0 rpm: an rpm above zero that is not live says nothing)
        halted = lambda some: all(r.num("rpm") == 0 for r in some)
        if later:
            parts.append("%d in %d later session(s)%s" % (
                sum(len(run) for run in later), len(later),
                " - power-ups with an alarm showing and the engine stopped, such as one to take a dump"
                if halted([r for run in later for r in run]) else ""))
        out.append("  ... then %d more record(s)%s: %s." % (
            len(rest), "" if gone or not halted(rest) else " with the engine stopped", "; ".join(parts)))
    return out


# --- the serial port (POSIX) --------------------------------------------------------

class Port:
    """The gauge's USB serial port, raw, non-blocking, held exclusively."""

    def __init__(self, path):
        import fcntl
        import termios
        self.path = path
        try:
            self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as e:
            hint = " - is another program (a serial monitor?) holding it?" if e.errno == errno.EBUSY else ""
            raise Problem("cannot open %s: %s%s" % (path, e.strerror, hint))
        try:
            try:    # the lock pyserial takes (pio device monitor, miniterm): do not talk over them
                fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError as e:
                if e.errno in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EACCES):
                    raise Problem("%s is in use by another program (a serial monitor?) - close it first"
                                  % path)
            try:
                fcntl.ioctl(self.fd, termios.TIOCEXCL)
            except OSError:
                pass
            # Raw, at once. A Linux tty opens with ECHO on, and until this
            # call lands the kernel sends the gauge its own output back.
            attrs = termios.tcgetattr(self.fd)
            attrs[0] = 0                                    # iflag: no translation, no flow control
            attrs[1] = 0                                    # oflag: no post-processing
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0                                    # lflag: no echo, no line editing
            # The Teensy ignores the speed - except 134 baud, which it takes as
            # "reboot into the bootloader". Anything else will do.
            attrs[4] = attrs[5] = termios.B115200
            attrs[6][termios.VMIN], attrs[6][termios.VTIME] = 0, 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        except Problem:
            os.close(self.fd)
            raise
        except Exception as e:          # termios.error and friends
            os.close(self.fd)
            raise Problem("cannot set up %s as a serial port: %s" % (path, e))

    def read(self, timeout):
        """Whatever arrives within 'timeout' seconds; b'' if nothing does."""
        try:
            ready = select.select([self.fd], [], [], max(0.0, timeout))[0]
            if not ready:
                return b""
            data = os.read(self.fd, 65536)
        except OSError as e:
            if e.errno in (errno.EAGAIN, errno.EINTR):
                return b""
            raise Problem("the gauge went away (%s) - was it unplugged or powered off?" % e.strerror)
        if not data:
            raise Problem("the gauge went away - was it unplugged or powered off?")
        return data

    def write(self, data):
        try:
            os.write(self.fd, data)
        except OSError as e:
            raise Problem("cannot send to the gauge (%s)" % e.strerror)

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass


# Which port is the gauge? A Teensy says so in its USB id, and asking the
# operating system is better than sending a byte to every serial device in
# sight to see what answers: the other one may be the ECU.
TEENSY_VENDOR = 0x16C0


def _usb_id_linux(path):
    """(vendor, product) of the USB device behind a tty, from sysfs, or None."""
    node = os.path.realpath(os.path.join("/sys/class/tty", os.path.basename(path), "device"))
    for _ in range(4):                  # the tty hangs off an interface; the ids are on its device
        try:
            with open(os.path.join(node, "idVendor")) as v, open(os.path.join(node, "idProduct")) as pr:
                return int(v.read().strip(), 16), int(pr.read().strip(), 16)
        except (OSError, ValueError):
            node = os.path.dirname(node)
    return None


def usb_ids_in_registry(tree):
    """{callout device: (vendor, product)} from 'ioreg -a' output already parsed: every
    serial port node, labelled with the ids of the USB device it sits under."""
    found = {}

    def walk(node, usb):
        if isinstance(node, dict):
            if isinstance(node.get("idVendor"), int) and isinstance(node.get("idProduct"), int):
                usb = (node["idVendor"], node["idProduct"])
            device = node.get("IOCalloutDevice")
            if isinstance(device, str) and usb is not None:
                found[device] = usb
            for value in node.values():
                if isinstance(value, (dict, list)):
                    walk(value, usb)
        elif isinstance(node, list):
            for item in node:
                walk(item, usb)

    walk(tree, None)
    return found


def _usb_ids_macos():
    import plistlib
    import subprocess
    try:
        out = subprocess.run(["ioreg", "-a", "-r", "-c", "IOUSBHostDevice", "-l"],
                             stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=10).stdout
        return usb_ids_in_registry(plistlib.loads(out)) if out.strip() else {}
    except Exception:                   # no ioreg, odd output: then the ids are simply not known
        return {}


def candidate_ports():
    """[(path, (vendor, product) or None)] for the USB serial ports in sight."""
    if sys.platform == "darwin":
        ids = _usb_ids_macos()
        return [(path, ids.get(path)) for path in sorted(glob.glob("/dev/cu.usbmodem*"))]
    return [(path, _usb_id_linux(path)) for path in sorted(glob.glob("/dev/ttyACM*"))]


def find_port():
    ports = candidate_ports()
    if not ports:
        raise Problem("no gauge found. Is it powered (it needs 12 V - USB alone does not run it) "
                      "and plugged in? Name the port with -p if it has an unusual name.")
    teensys = [path for path, usb in ports if usb is not None and usb[0] == TEENSY_VENDOR]
    unknown = [path for path, usb in ports if usb is None]
    if len(teensys) == 1:
        return teensys[0]
    if not teensys and len(unknown) == 1:
        return unknown[0]
    if not teensys and not unknown:
        raise Problem("none of the serial ports here is a Teensy (%s). Is the gauge powered - it needs "
                      "12 V, USB alone does not run it?" % ", ".join(path for path, _usb in ports))
    raise Problem("more than one port could be the gauge: %s. Name the right one with -p."
                  % ", ".join(teensys or unknown))


# --- talking to the gauge -----------------------------------------------------------

class Gauge:
    """One conversation with the console: every byte goes into the transcript and the parser."""

    # The console only takes a key that comes alone - nothing 50 ms either
    # side of it - so that a tty echoing the gauge's own text back at it
    # cannot type commands. Keys from here go out well apart.
    KEY_GAP = 0.2

    def __init__(self, port, say):
        self.port, self.say = port, say
        self.parser = CaptureParser()
        self.transcript = bytearray()
        self.info_at = None             # host time when the INFO line arrived
        self.dialect = None             # 'new' | 'legacy', once hello() has heard which
        self._last_key = 0.0

    def pump(self, timeout=0.25):
        data = self.port.read(timeout)
        if data:
            self.transcript += data
            self.parser.feed(data)
        return len(data)

    def key(self, byte):
        while True:
            wait = self._last_key + self.KEY_GAP - time.monotonic()
            if wait <= 0:
                break
            self.pump(wait)
        self.port.write(byte)
        self._last_key = time.monotonic()

    def settle(self, quiet=0.3, limit=3.0, keep=True):
        """Read until the line has been quiet for 'quiet' seconds (or 'limit' is up)."""
        end, last = time.monotonic() + limit, time.monotonic()
        while time.monotonic() < end and time.monotonic() - last < quiet:
            got = self.pump(0.05) if keep else len(self.port.read(0.05))
            if got:
                last = time.monotonic()

    def hello(self):
        """'new' if the gauge answers 'i' with a status line, 'legacy' if with the old help
        text, None if with nothing."""
        # What a freshly opened port delivers first is old news: up to 8 KB that
        # sat in the Teensy's transmit buffers, starting mid-line. Let it go by.
        self.settle(keep=False)
        for _attempt in range(3):
            self.parser.info, self.parser.saw_help = None, False
            self.key(b"i")
            end = time.monotonic() + 1.5
            while time.monotonic() < end:
                self.pump(0.1)
                if self.parser.info is not None:
                    self.info_at = time.time()
                    self.dialect = "new"
                    return "new"
                if self.parser.saw_help or self.parser.saw_unavailable:
                    self.settle(quiet=0.2, limit=1.0)
                    self.dialect = "legacy"
                    return "legacy"
        return None

    def status(self):
        """The status line once more, for the middle of a grab. Returns it, or None if none came."""
        had = len(self.parser.infos)
        self.key(b"i")
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            self.pump(0.1)
            if len(self.parser.infos) > had:
                self.info_at = time.time()      # (the clock in it is read against this)
                return self.parser.infos[-1][1]
        return None

    FIRST_S = 30.0      # 'l' walks the whole ring in silence before its first line
    ACK_S   = 4.0       # ...but current firmware says at once that it has started
    IDLE_S  = 8.0       # mid-dump: the gauge itself gives up on a silent reader after 5 s
    TOTAL_S = 300.0

    def dump(self, key, blocks, what, total=None):
        """Send 'key' and follow the dump it starts into a new entry of 'blocks'.
        Returns that block (closed or not), or None if nothing came."""
        before, acks, refusals = len(blocks), self.parser.acks, self.parser.refusals
        self.key(key)
        start = moved = time.monotonic()
        shown, was = -1, -1
        while True:
            self.pump(0.25)
            now = time.monotonic()
            blk = blocks[-1] if len(blocks) > before else None
            if blk is not None and blk.closed:
                break
            if blk is None and self.parser.refusals > refusals:
                break                           # "FRAM: not available": no dump is coming (see converse())
            # What counts as life is the dump's own lines, not bytes: when a key
            # is lost or a dump dies the gauge's once-a-second status text
            # carries on, and a timer fed by bytes would wait on it for ever.
            done = -1 if blk is None else len(blk.rows) if hasattr(blk, "rows") else len(blk.lines) + blk.bad
            if done != was:
                was, moved = done, now
            if blk is not None and done != shown and done % 64 == 0:
                shown = done
                self.say("\r  %s: %d%s" % (what, done, " of %d" % total if total else ""), end="")
            if blk is None:
                started = self.parser.acks > acks or self.dialect != "new"
                if now - start > (self.FIRST_S if started else self.ACK_S):
                    break                       # the key never arrived, or the gauge is not answering
            elif now - moved > self.IDLE_S or now - start > self.TOTAL_S:
                break
            elif getattr(blk, "announced", None) is not None and len(blk.rows) > blk.announced:
                break                           # more rows than it said: this is not coming right
        self.say("\r" + " " * 60 + "\r", end="")
        return blocks[-1] if len(blocks) > before else None

    def hush(self):
        """After a dump that went wrong: stop it if it is still running, let the line go quiet."""
        self.key(b"q")
        self.settle(quiet=0.7, limit=6.0)


def me():
    """This tool as it was started, for hints that can be pasted back into a shell."""
    return "python3 " + shlex.quote(sys.argv[0])


def image_came_first(parser, csv_blk):
    """Was the chip image in use dumped before the log dump in use? (best_image() first.)"""
    return (csv_blk is not None and parser.image_block is not None
            and parser.image_block.order < csv_blk.order)


def fullest(csv_blk, image, image_path="IMAGE.bin", image_first=False):
    """The log to show and to save, from what a capture brought: (csv text, Image, remarks).
    That is the gauge's own CSV plus whatever only the chip image holds: records behind
    a damaged one, the one written as the power went, ones logged after the CSV was
    dumped. Each record in the image vouches for itself with its own CRC, so a decoded
    row is as good as a dumped one. Either input may be None. image_first: the image
    was dumped before the log, not after it as a grab does."""
    remarks, img = [], None
    mine = csv_text(csv_blk) if csv_blk is not None else None
    if image is not None:
        try:
            img = Image(image)
        except Problem as e:
            remarks.append("The chip image could not be decoded here: %s" % e)
    if img is None:
        return mine, None, remarks

    older, fresh, tail = list(img.older), [], [img.tail] if img.tail is not None else []
    if mine is None:
        text = img.csv()
        remarks.append("No intact CSV dump: the log is decoded from the chip image.")
    else:
        # The image may be merged into the log dump only if it is the same log, seen
        # earlier or later. One capture can hold dumps of two: a format in between,
        # another gauge, a terminal's log file used twice.
        text, apart, lost, rows = mine, None, None, {}
        for line in mine.split("\n")[1:]:
            if line:
                rows[_int(line.split(",", 1)[0])] = line
        held = {r.seq: r for r in img.older + img.history}
        clash = sorted(seq for seq in held if seq in rows and rows[seq] != held[seq].csv())
        older, tail = [], []
        if csv_blk.legacy:
            apart = ""                          # another dialect: nothing to compare row by row
        elif None in rows:
            apart = "a row of the log dump does not begin with a record number"
        elif clash:
            apart = "they disagree about %d record(s), #%d the first" % (len(clash), clash[0])
        elif image_first:
            if held and max(held) not in rows:
                apart = "record #%d, the newest in the image, is not in the log dump" % max(held)
            else:
                older = [held[seq] for seq in sorted(held) if seq not in rows]
                if img.tail is not None and img.tail.seq in rows:
                    lost = img.tail             # the gauge has written its next record over it
                elif img.tail is not None:
                    tail = [img.tail]
        else:
            last = max(rows) if rows else None
            fresh = [r for r in img.history if r.seq not in rows]
            if rows and last not in held:
                apart = "record #%d, the last of the log dump, is not in the image" % last
            elif rows and any(r.seq < last for r in fresh):
                apart = "the image has records in the middle of the log that the log dump lacks"
            else:
                older = [r for r in img.older if r.seq not in rows]
                tail = [img.tail] if img.tail is not None and img.tail.seq not in rows else []
        if apart is not None:
            if apart:
                remarks.append(
                    "Note: the chip image in this file is not the same log as the log dump (%s). It "
                    "was dumped %s the log: the chip was formatted or went on recording over it in "
                    "between, or it is another chip's. They are kept apart - the log here is the log "
                    "dump as the gauge sent it. Read the image by itself with:  %s decode %s"
                    % (apart, "before" if image_first else "after", me(), shlex.quote(image_path)))
            return text, img, remarks
        for r in older + fresh + tail:
            rows[r.seq] = r.csv()
        text = "".join(line + "\n" for line in [img.lay.csv_header] + [rows[seq] for seq in sorted(rows)])
        if lost is not None:
            remarks.append("The chip image in this file was dumped before the log. It holds a record "
                           "the log does not: #%d, written as the power went (taken for the log's "
                           "because %s). The gauge has since written its next record over it. Its "
                           "row:\n  %s" % (lost.seq, img.tail_why, lost.csv()))
        elif not (older or fresh or tail):
            remarks.append("Cross-check: the chip image decodes to exactly the gauge's CSV."
                           if img.csv(strict=True) == mine else
                           "Cross-check: the chip image agrees with the CSV on every record "
                           "it still holds.")
    if older:
        remarks.append("From the chip image: %d record(s), #%d to #%d, that the %s." % (
            len(older), older[0].seq, older[-1].seq,
            "gauge's own dump cannot reach - they lie behind %d damaged one(s)" % len(img.unreadable)
            if img.unreadable else "log dump no longer holds - the gauge has overwritten them since"))
    if fresh:
        remarks.append("From the chip image: %d record(s), #%d to #%d, logged after the CSV dump "
                       "was taken." % (len(fresh), fresh[0].seq, fresh[-1].seq))
    if tail:
        remarks.append("From the chip image: record #%d, written as the power went. Its pointer "
                       "never was, so the gauge does not count it - and writes its next record "
                       "over it. (Taken for this log's because %s.)" % (tail[0].seq, img.tail_why))
    if img.doubt is not None:
        remarks.append("The chip image has one more record, #%d, in the slot the next one goes to. "
                       "It fits both as the record written when the power went and as one left "
                       "over from before a format; the chip does not say which (%s), so it is "
                       "not in the log. Its row:\n  %s" % (img.doubt.seq, img.doubt_how, img.doubt.csv()))
    if not img.gauge_sees and not img.other_layout:
        remarks.append("Note: this chip's %s unreadable. The gauge would show none of the log and "
                       "start it afresh at its next power-up; what is here was pieced together "
                       "from the records themselves."
                       % ("header is" if not img.header_ok else "log pointers are both"))
    if img.end_unsure:
        remarks.append("Note: " + img.end_unsure[0].upper() + img.end_unsure[1:] + ".")
    if img.other_layout:
        remarks.append("Note: " + img.notes[0] + ".")
    if img.leftovers:
        remarks.append("The chip also holds %d record(s) that are not part of this log (left over "
                       "from before a format, as a rule). Get them with:  "
                       "%s decode --leftovers old.csv %s" % (
                           len(img.leftovers), me(), shlex.quote(image_path)))
    if img.beneath is not None and img.order_known:
        remarks.append("The chip also holds %d record(s) of a log in record layout %d, from before it was formatted "
                       "for layout %d. They last until new records and impact captures overwrite them. Get them with:  "
                       "%s decode --layout %d --leftovers old%d.csv %s" % (
                           img.beneath[1], img.beneath[0], img.lay.version, me(), img.beneath[0], img.beneath[0],
                           shlex.quote(image_path)))
    elif img.beneath is not None:
        remarks.append("The chip also holds %d record(s) of a log in record layout %d. Its header would say which log "
                       "is the newer one, and does not read. Get them with:  %s decode --layout %d -o layout%d.csv %s" % (
                           img.beneath[1], img.beneath[0], me(), img.beneath[0], img.beneath[0],
                           shlex.quote(image_path)))
    return text, img, remarks


def clock_words(gauge, host, diff):
    """'Gauge clock A, <whose> B: the gauge is N ahead.' diff = gauge minus host, seconds."""
    return "%s, %s: the gauge is %s" % (
        gauge, host, "in step" if abs(diff) < 2 else
        "%s %s" % (_duration(abs(diff)), "ahead" if diff > 0 else "behind"))


def not_the_last(blocks, chosen, what):
    """A capture can hold several dumps. If the one in use is not the last, say so: the
    last is the newest state of the chip, and it did not come through."""
    if chosen is None or not blocks or blocks[-1] is chosen:
        return []
    return ["NOTE: the last %s in this file did not come through (%s). What is used here is "
            "dump %d of %d, taken before it - the chip may have moved on since."
            % (what, blocks[-1].verdict()[1], blocks.index(chosen) + 1, len(blocks))]


def clock_offset(info, at):
    """(gauge clock, host clock, gauge minus host in seconds) or None if the gauge's is unset."""
    m = re.match(r"^(\d\d):(\d\d):(\d\d)$", info.get("rtc", ""))
    if not m or at is None:
        return None
    gauge = int(m.group(1)) * 3600 + int(m.group(2)) * 60 + int(m.group(3))
    lt = time.localtime(at)
    host = lt.tm_hour * 3600 + lt.tm_min * 60 + lt.tm_sec
    diff = (gauge - host + 43200) % 86400 - 43200
    return _clock(gauge), _clock(host), diff


def fresh_name(directory, stem):
    """A file stem no earlier grab is using."""
    name, n = stem, 1
    while any(os.path.exists(os.path.join(directory, name + ext))
              for ext in (".txt", ".csv", ".bin", "-impacts.csv")):
        n += 1
        name = "%s-%d" % (stem, n)
    return os.path.join(directory, name)


def write_file(path, data):
    try:
        folder = os.path.dirname(path)
        if folder:
            os.makedirs(folder, exist_ok=True)
        with open(path, "wb") as f:
            f.write(data)
    except OSError as e:
        raise Problem("cannot write %s: %s" % (path, e.strerror))
    return path


NO_CHIP = ("the gauge says its FRAM is not available - there is no log to read. If this gauge has a memory chip, switch "
           "the gauge off and on, then grab again")


def chip_trouble(info):
    """What a status line says of a memory chip the gauge is not using: a sentence with what to do, or None if
    the chip is in use (or the line does not say). The gauge leaves such a chip alone until its next power-up."""
    present, mounted, why = info.get("present"), info.get("mounted"), info.get("standdown")
    if present is None or mounted is None or (present == "1" and mounted == "1"):
        return None
    # A read failed at power-up, or a format did not complete: the status line says which (standdown=). A format
    # mostly fails because the chip stops answering, and then the gauge has given up on it as well (present=0):
    # still a failed format.
    if mounted != "1" and why == "format":
        return ("a format of the gauge's memory chip (FRAM) did not complete - writes did not read back - "
                "and the gauge leaves the chip alone until it is switched off and on again%s: there is no "
                "log to read now. Switch the gauge off and on: it then formats the chip again by itself. If "
                "it does not - the old log is back - format again (X, then Y, on its console)"
                % ("" if present == "1" else ", and the chip has stopped answering since"))
    if present == "1":
        if why == "read":
            return ("the gauge could not read its memory chip (FRAM) when it was switched on, and has left the "
                    "chip as it is: nothing on it was changed. Switch the gauge off and on, then grab again. "
                    "(While it runs like this nothing is recorded, and the fuel figure on the chip is not kept "
                    "up: after the next power-up the gauge's calculated fuel is the one from before this one, "
                    "until the tank is next set full)")
        # (only the firmware of a few commits, 63d1ebc to 829b1ce, sends this line without the field)
        return ("the gauge has left its memory chip (FRAM) alone since it was switched on: a read of it failed "
                "then, or a format did not complete - this firmware does not say which. Switch the gauge off "
                "and on, then grab again")
    if mounted == "1":
        # In use at power-up, and given up on since: eight transfers in a row failed. Not a gauge without a chip -
        # the log is on it, and the next power-up tries it again.
        return ("the gauge's memory chip (FRAM) has stopped answering, and the gauge has given up on it until it "
                "is switched off and on again: nothing can be read from it now. Switch the gauge off and on, then grab "
                "again: if the chip answers then, what was recorded before is still on it. (Until then nothing is "
                "recorded, and the fuel figure on the chip is not kept up: after the next power-up the gauge's "
                "calculated fuel is the one from when the chip went quiet, until the tank is next set full)")
    return NO_CHIP


def converse(gauge, args, say):
    """The exchange with the gauge; what it brought is in gauge.parser. Returns the dialect."""
    dialect = gauge.hello()
    if dialect is None:
        raise Problem("%s does not answer. Is the gauge running (12 V on, screens lit)? "
                      "Is another program holding the port?" % gauge.port.path)
    info = gauge.parser.info or {}
    if dialect == "legacy":
        if gauge.parser.saw_unavailable:
            raise Problem(NO_CHIP)
        say("older firmware: it has no checksums and no chip-image dump. Taking the CSV as it comes.")
    else:
        say("firmware speaks dump format %s, record layout %s: %s of %s records, clock %s" % (
            info.get("proto"), info.get("layout"), info.get("records"), info.get("capacity"),
            info.get("rtc")))
        trouble = chip_trouble(info)
        if trouble:
            raise Problem(trouble)
        if info.get("present") != "1" or info.get("mounted") != "1":    # (a status line without the fields)
            raise Problem(NO_CHIP)
        state = recorder_state(info)
        if state:
            say(state)

    def failed(what, attempt, blk, why, refusals):
        # Says so, and lets the line go quiet for the next try - unless the gauge has given its chip up in the
        # meantime (eight failed transfers in a row): until its next power-up no try can bring anything then. It
        # shows in the answer to the key ("FRAM: not available"), or in a dump that ended because a read failed.
        refused = gauge.parser.refusals > refusals
        if not refused:
            say("%s: attempt %d failed - %s" % (what, attempt, why))
            gauge.hush()
        if refused or (blk is not None and blk.end and blk.end.get("status") == "read-error"):
            trouble = chip_trouble((gauge.status() if dialect == "new" else None) or {})
            if trouble or refused:
                raise Problem(trouble or NO_CHIP)

    if args.csv:
        total = _int(info.get("records"))
        for attempt in range(1, args.attempts + 1):
            refusals = gauge.parser.refusals
            blk = gauge.dump(b"l", gauge.parser.csv_blocks, "log", total)
            good, why = blk.verdict() if blk is not None else (False, "the gauge sent nothing")
            if good:
                say("log: %d rows, %s" % (len(blk.rows), why))
                break
            failed("log", attempt, blk, why, refusals)

    if args.raw and dialect == "new":
        for attempt in range(1, args.attempts + 1):
            refusals = gauge.parser.refusals
            blk = gauge.dump(b"r", gauge.parser.raw_blocks, "chip image, lines", RAW_LINES)
            good, why = blk.verdict() if blk is not None else (False, "the gauge sent nothing")
            if good:
                say("chip image: %d bytes, %s" % (blk.size, why))
                break
            failed("chip image", attempt, blk, why, refusals)
            if gauge.parser.best_image()[1] == "merged":
                say("chip image: complete all the same - put together from the good lines of "
                    "%d attempts, and the whole matches the gauge's checksum" % attempt)
                break
    if args.fuel and dialect == "new":
        gauge.key(b"f")                     # the fuel slots, for the record
        gauge.settle(quiet=0.4, limit=2.0)
    return dialect


def cmd_grab(args):
    def say(text="", end="\n"):
        if not args.quiet or end == "\n":
            sys.stderr.write(text + end)
            sys.stderr.flush()

    # Can the files be written? Found out now, not after the gauge has been read.
    place = os.path.abspath(args.out)
    while not os.path.exists(place) and os.path.dirname(place) != place:
        place = os.path.dirname(place)          # the folder may not exist yet: then its nearest parent
    if not os.path.isdir(place) or not os.access(place, os.W_OK | os.X_OK):
        raise Problem("cannot write files into %s" % args.out)
    path = args.port or find_port()
    port = Port(path)
    gauge = Gauge(port, say if sys.stderr.isatty() and not args.quiet else (lambda *a, **k: None))
    started = time.time()
    dialect, failure = None, None
    say("gauge on %s" % path)
    try:
        dialect = converse(gauge, args, say)
    except Problem as e:                    # what was received so far is still worth keeping
        failure = str(e)
    except KeyboardInterrupt:
        failure = "stopped"
        try:
            gauge.key(b"q")                 # a key like any other: alone, or the gauge drops it
            gauge.settle(quiet=0.3, limit=1.0)
        except (Problem, KeyboardInterrupt):
            pass
    finally:
        port.close()

    parser = gauge.parser
    info = parser.info or {}
    csv_blk = parser.best_csv() if args.csv else None
    image, image_how = parser.best_image() if args.raw else (None, None)
    if not gauge.transcript:
        raise Problem(failure or "the gauge sent nothing")

    # -- save --------------------------------------------------------------------------
    stem = fresh_name(args.out, args.name or time.strftime("blackbox-%Y%m%d-%H%M%S", time.localtime(started)))
    head = ["#HOST tool=%s grabbed=%s port=%s" % (
        TOOL, time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime(started)), path)]
    off = clock_offset(info, gauge.info_at)
    if off:
        head.append("#HOST gauge_clock=%s host_clock=%s gauge_minus_host_s=%+d" % off)
    saved = [write_file(stem + ".txt", ("\n".join(head) + "\n").encode("ascii") + bytes(gauge.transcript))]
    known = info.get("layout", str(LAYOUT)) in [str(lay.version) for lay in LAYOUTS]
    rows_text, img, remarks = fullest(csv_blk, image if known else None, stem + ".bin",
                                      image_came_first(parser, csv_blk))
    if rows_text is not None:
        saved.append(write_file(stem + ".csv", rows_text.encode("ascii", "replace")))
    if image is not None:
        saved.append(write_file(stem + ".bin", image))
    if img is not None and img.captures:        # the impact captures' waveforms, out of the image
        saved.append(write_file(stem + "-impacts.csv", img.impacts_csv().encode("ascii")))
        remarks = remarks + img.impact_lines()

    # -- report ------------------------------------------------------------------------
    if failure:
        print("blackbox: %s" % failure, file=sys.stderr)
    print("Saved: " + "  ".join(saved))
    if csv_blk is not None and csv_blk.legacy:
        print("NOT VERIFIED: this firmware sends no checksum. The rows are complete and in order "
              "as far as can be told.")
    if image_how == "merged":
        print("The chip image is put together from several attempts: no single dump of it came "
              "through clean. The whole matches the checksum the gauge gave for it.")
    elif image_how == "unchecked":
        print("The chip image is NOT VERIFIED: %s." % IMAGE_HOW["unchecked"])
    for note in not_the_last(parser.raw_blocks, parser.image_block, "chip image dump") if image is not None else []:
        print(note)
    if image is None and args.raw and parser.image_in_pieces():
        print("No chip image: every line of it arrived in one attempt or another, but the gauge "
              "wrote to the chip in between (it records while an alarm is up), so the pieces "
              "are of different chips. Try again.")
    today = time.strftime("%Y-%m-%d", time.localtime(started))
    if off:
        print("Gauge clock %s." % clock_words(off[0], "this computer " + off[1], off[2]))
        print("Records carry a time of day and no date. Today is %s." % today)
    elif dialect == "new":
        print("The gauge's clock is not set: this log has no times. Today is %s." % today)

    for remark in remarks:
        print(remark)
    if image is not None and not known:
        print("This tool does not know record layout %s; the image is saved undecoded." % info.get("layout"))
    # (the status line from before the dump: one asked for later in the grab counts what was written since)
    for remark in short_dump(parser.info_before(csv_blk), csv_blk, img):
        print(remark)
    if rows_text is not None:
        print()
        print("\n".join(summarise(load_rows(rows_text), args.last)))

    wanted = (1 if args.csv else 0) + (1 if args.raw and dialect != "legacy" else 0)
    got = (1 if csv_blk is not None else 0) + (1 if image is not None else 0)
    # (a chip the gauge is not using stays that way until its next power-up: "try again" alone would not do)
    resting = parser.refusals or chip_trouble(info)
    if got == 0:
        print("\nNothing usable came out. What the gauge sent is saved; %s." % (
            "switch the gauge off and on before you try again" if resting else "try again"), file=sys.stderr)
        return 1
    if got < wanted or failure:
        print("\nOnly part of it came out intact (see above). %s for the rest." % (
            "Switch the gauge off and on, then try again" if resting else "Try again"), file=sys.stderr)
        return 2
    return 0


# --- files -------------------------------------------------------------------------

def read_file(path):
    try:
        with open(path, "rb") as f:
            return f.read()
    except OSError as e:
        raise Problem("cannot read %s: %s" % (path, e.strerror))


def parse_capture(data):
    parser = CaptureParser()
    parser.feed(data)
    parser.finish()
    return parser


def looks_like_image(data):
    """A chip image is 131072 bytes of binary. A capture can happen to be exactly that long."""
    if len(data) != CHIP_SIZE:
        return False
    head = data[:4096]
    return (data[:4] == struct.pack("<I", MAGIC)
            or sum(1 for byte in head if byte < 9 or 13 < byte < 32 or byte > 126) > len(head) // 20)


def clock_note(parser):
    """What a capture knows about the gauge's clock, in a line - or nothing."""
    diff = _int(parser.host.get("gauge_minus_host_s"))
    if "gauge_clock" in parser.host and "host_clock" in parser.host and diff is not None:
        return ["gauge clock %s (records carry a time of day and no date)" % clock_words(
            parser.host["gauge_clock"], "the device that took the capture " + parser.host["host_clock"], diff)]
    if parser.info is not None and parser.info.get("rtc"):
        return ["gauge clock at its status line: %s - compare it with the time the capture was "
                "taken; records carry a time of day and no date" % parser.info["rtc"]]
    return []


def short_dump(info, blk, img):
    """The gauge counts more records than its own dump shows: a line that says so and why,
    or nothing. info is the status line from before that dump."""
    shown = _int(info.get("records")) if info else None
    if blk is None or shown is None or shown <= len(blk.rows):
        return []
    if (img is not None and img.tail is not None and shown == _int(info.get("capacity"))
            and shown - len(blk.rows) == 1):
        # A full ring: the next record goes into the slot of the oldest one. Written but
        # never counted, it sits there with a number the gauge's walk back does not expect.
        return ["The gauge counts %d records and its own dump shows %d: nothing is damaged. Its "
                "memory was full, so the record written as the power went (#%d) took the slot of "
                "the oldest one, which is gone." % (shown, len(blk.rows), img.tail.seq)]
    return ["The gauge holds %d records but its own dump reached only %d: the history is broken "
            "by a damaged record.%s" % (shown, len(blk.rows), "" if img is not None
                                        else " A chip image would have the rest.")]


def capture_notes(parser, blk, how):
    """What a capture says about itself, before the log: when, whose clock, which dumps."""
    notes = []
    if "grabbed" in parser.host:
        notes.append("captured %s" % parser.host["grabbed"])
    notes += clock_note(parser)
    if blk is not None:
        notes.append("log dump: %d rows, %s" % (len(blk.rows), blk.verdict()[1]))
    notes += not_the_last(parser.csv_blocks, blk, "log dump")
    if how is not None:
        notes.append("chip image: %s" % IMAGE_HOW[how])
        notes += not_the_last(parser.raw_blocks, parser.image_block, "chip image dump")
    elif parser.image_in_pieces():
        notes.append("chip image: none - the dumps in this file deliver every line between them, "
                     "but of different chip states (the gauge recorded in between)")
    elif parser.raw_blocks:
        notes.append("chip image: none came through (%s). The image is the only place a record "
                     "written as the power went can be read from: without it the log below is the "
                     "gauge's own dump and no more"
                     % "; ".join("dump %d: %s" % (n, b.verdict()[1])
                                 for n, b in enumerate(parser.raw_blocks, 1)))
    return notes


def rows_from_file(path):
    """(csv text, lines of commentary) from a .bin image, a .csv or a capture."""
    data = read_file(path)
    if looks_like_image(data):
        img = Image(data)
        return img.csv(), img.report()
    text = data.decode("utf-8", "replace").lstrip("\ufeff")
    if text.lstrip().startswith("seq,"):
        return text, []
    parser = parse_capture(data)
    blk = parser.best_csv()
    parser.facts_of(blk)
    image, how = parser.best_image()
    notes = capture_notes(parser, blk, how)
    text, img, remarks = fullest(blk, image, "IMAGE.bin", image_came_first(parser, blk))
    if text is None:
        raise Problem("no intact log in %s%s" % (path, _why_not(parser)))
    if blk is not None and not blk.legacy:
        remarks = remarks + short_dump(parser.info_before(blk), blk, img)
    return text, notes + remarks + (img.impact_lines() if img is not None and img.captures else [])


def _why_not(parser):
    reasons = ["log dump: " + b.verdict()[1] for b in parser.csv_blocks]
    reasons += ["chip image dump: " + b.verdict()[1] for b in parser.raw_blocks]
    # What the gauge said of its chip: its status line (as a grab judges it - unless the gauge was switched on
    # again after that line), and its own words.
    trouble = None if parser.info_stale else chip_trouble(parser.info or {})
    said = ". By the gauge's status line in it: " + trouble if trouble else ""
    if parser.chip_words:
        said += ". The gauge's own words in it: \"%s\"" % parser.chip_words
    return (": " + "; ".join(reasons) if reasons else " - nothing in it looks like a dump") + said


def cmd_show(args):
    text, notes = rows_from_file(args.file)
    print("\n".join(notes + ([""] if notes else [])
                    + summarise(load_rows(text), args.last, session=args.session)))
    return 0


def cmd_decode(args):
    img = Image(read_file(args.image), args.layout)
    out = args.out or os.path.splitext(args.image)[0] + ".csv"
    text = img.csv(strict=args.strict).encode("ascii")
    # (each run after an empty line: the numbers of one old log can run on into the next)
    old = (img.lay.csv_header + "\n" + "\n".join("".join(r.csv() + "\n" for r in run)
                                         for run in img.leftover_runs)).encode("ascii")

    def taken(path, data):                      # there already, with something else in it
        return os.path.exists(path) and read_file(path) != data

    same = lambda a, b: os.path.normcase(os.path.realpath(a)) == os.path.normcase(os.path.realpath(b))
    if args.leftovers and same(args.leftovers, out):
        raise Problem("--leftovers names the file the log itself goes to (%s) - give it a name of "
                      "its own" % out)
    # The impact captures' waveforms go to a file of their own, beside the log.
    hits = img.impacts_csv().encode("ascii") if img.captures else None
    hits_to = args.impacts or os.path.splitext(out)[0] + "-impacts.csv"
    if args.impacts and (same(args.impacts, out) or (args.leftovers and same(args.impacts, args.leftovers))):
        raise Problem("--impacts names a file another part of this goes to (%s) - give it a name of "
                      "its own" % args.impacts)
    for path, flag in ((args.out, "-o"), (args.leftovers, "--leftovers"), (args.impacts, "--impacts")):
        if path and same(path, args.image):
            raise Problem("%s names the chip image itself (%s) - give it another name" % (flag, path))
    # A recovery is not to be lost to a second run with the same file names.
    for path, data, flag in ((args.out, text, "-o"), (args.leftovers, old, "--leftovers"),
                             (args.impacts if hits is not None else None, hits, "--impacts")):
        if path and taken(path, data):
            raise Problem("%s is already there and holds something else - give %s another name, or "
                          "move that file away first" % (path, flag))
    none = img.asked_for and not args.out       # --layout N, and the chip's own log is of the other: there is no log to write
    skip = not args.out and not none and taken(out, text)
    if skip and not args.leftovers:
        raise Problem("%s is already there and holds something else - name the file to write "
                      "with -o" % out)
    print("\n".join(img.report()))
    if none:
        print("The chip's current log is not of layout %d: no CSV of it is written (decode without --layout does that)%s"
              % (img.lay.version, "" if args.leftovers or not img.leftovers else
                 ". Add --leftovers FILE for the records above"))
    elif skip:
        print("%s is already there and holds something else: left alone (-o names another file)" % out)
    else:
        write_file(out, text)
        print("Wrote %d record(s) to %s%s" % (
            len(img.records(args.strict)), out,
            " (strict: only what the gauge's own dump shows)" if args.strict else ""))
    if args.leftovers:
        write_file(args.leftovers, old)
        print("Wrote %d leftover record(s) to %s, in the order of their old numbers"
              % (len(img.leftovers), args.leftovers))
    if hits is None:
        if args.impacts:
            print("%s: %s is not written" % ("No impact captures on this chip" if img.lay.version >= 5 else
                                             "Record layout %d has no impact captures" % img.lay.version, args.impacts))
    elif taken(hits_to, hits):
        print("%s is already there and holds something else: left alone (--impacts names another "
              "file for the impact captures)" % hits_to)
    else:
        write_file(hits_to, hits)
        print("Wrote the waveform(s) of %d impact capture(s) to %s" % (len(img.captures), hits_to))
    return 0


def cmd_parse(args):
    data = read_file(args.capture)
    parser = parse_capture(data)
    stem = os.path.join(args.out or os.path.dirname(os.path.abspath(args.capture)),
                        os.path.splitext(os.path.basename(args.capture))[0])
    wrote = 0
    for n, blk in enumerate(parser.csv_blocks, 1):
        print("log dump %d: %d rows - %s" % (n, len(blk.rows), blk.verdict()[1]))
    for n, raw in enumerate(parser.raw_blocks, 1):
        print("chip image dump %d: %d good lines, %d damaged - %s" % (
            n, len(raw.lines), raw.bad, raw.verdict()[1]))
    blk = parser.best_csv()
    parser.facts_of(blk)
    image, how = parser.best_image()
    text, img, remarks = fullest(blk, image, stem + ".bin", image_came_first(parser, blk))
    hits = img.impacts_csv().encode("ascii") if img is not None and img.captures else None
    # Nothing is written over a file that holds something else - and nothing at all
    # is written if one of them would be.
    files = [(stem + ".csv", text.encode("ascii", "replace") if text is not None else None),
             (stem + ".bin", image), (stem + "-impacts.csv", hits)]
    for path, data in files:
        if data is not None and os.path.exists(path) and read_file(path) != data:
            raise Problem("%s is already there and holds something else - move that file away "
                          "first, or name another folder with -o" % path)
    if text is not None:
        print("  -> %s%s" % (write_file(*files[0]),
                             "   NOT VERIFIED (old firmware, no checksum)"
                             if blk is not None and blk.legacy else ""))
        wrote += 1
    if image is not None:
        print("  -> %s%s" % (write_file(*files[1]),
                             "" if how == "verified" else "   " + IMAGE_HOW[how]))
        wrote += 1
    if hits is not None:
        print("  -> %s   the impact captures' waveforms, read from the chip image"
              % write_file(*files[2]))
    for remark in (clock_note(parser) + not_the_last(parser.csv_blocks, blk, "log dump")
                   + (not_the_last(parser.raw_blocks, parser.image_block, "chip image dump")
                      if image is not None else [])
                   + remarks
                   + (short_dump(parser.info_before(blk), blk, img) if blk is not None and not blk.legacy else [])
                   + (img.impact_lines() if hits is not None else [])):
        print(remark)
    if image is None and parser.image_in_pieces():
        print("No chip image: the dumps in this file deliver every line between them, but of "
              "different chip states (the gauge recorded in between).")
    if not wrote:
        raise Problem("nothing intact in %s%s" % (args.capture, _why_not(parser)))
    return 0


def cmd_ports(args):
    ports = candidate_ports()
    if not ports:
        print("no USB serial ports here (is the gauge powered and plugged in?)")
    for path, usb in ports:
        what = "USB id unknown" if usb is None else "%04X:%04X%s" % (
            usb[0], usb[1], "  Teensy - the gauge, most likely" if usb[0] == TEENSY_VENDOR else "")
        print("%-28s %s" % (path, what))
    return 0


def cmd_serve(args):
    import functools
    import http.server
    root = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "docs", "blackbox")
    if not os.path.isfile(os.path.join(root, "index.html")):
        raise Problem("the web page is not where it should be (%s)" % root)
    handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=root)
    try:
        server = http.server.ThreadingHTTPServer(("127.0.0.1", args.port), handler)
    except OSError as e:
        raise Problem("cannot listen on port %d: %s" % (args.port, e.strerror))
    print("Open http://localhost:%d/ in Chrome or Edge. Ctrl-C stops this." % args.port)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


def _count(least):
    def check(text):
        value = int(text)
        if value < least:
            raise argparse.ArgumentTypeError("must be %d or more" % least)
        return value
    return check


def _port(text):
    try:
        value = int(text)
    except ValueError:
        value = 0
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError("a port is a number from 1 to 65535")
    return value


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):     # a stray byte in a file must not end in a traceback
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(errors="replace")
    ap = argparse.ArgumentParser(
        description="Pull, check and read the gauge's FRAM black box (docs/FRAM_BLACKBOX.md).")
    sub = ap.add_subparsers(dest="cmd", metavar="command")

    p = sub.add_parser("grab", help="take the log and the chip image from the gauge")
    p.add_argument("-p", "--port", help="serial port (default: find it)")
    p.add_argument("-o", "--out", default=".", help="directory for the files (default: here)")
    p.add_argument("--name", help="file name stem (default: blackbox-DATE-TIME)")
    p.add_argument("--no-csv", dest="csv", action="store_false", help="skip the CSV dump")
    p.add_argument("--no-raw", dest="raw", action="store_false", help="skip the chip image")
    p.add_argument("--no-fuel", dest="fuel", action="store_false", help="do not ask for the fuel slots")
    p.add_argument("--attempts", type=_count(1), default=3, help="tries per dump (default 3)")
    p.add_argument("--last", type=_count(0), default=12, help="records in the 'last moments' table")
    p.add_argument("-q", "--quiet", action="store_true", help="no progress display")
    p.set_defaults(fn=cmd_grab)

    p = sub.add_parser("show", help="summarise a .csv, a .txt capture or a .bin image")
    p.add_argument("file")
    p.add_argument("--last", type=_count(0), default=12, help="records in the 'last moments' table")
    p.add_argument("--session", type=int, help="only this session")
    p.set_defaults(fn=cmd_show)

    p = sub.add_parser("decode", help="chip image -> CSV, with everything recoverable")
    p.add_argument("image")
    p.add_argument("-o", "--out", help="CSV to write (default: next to the image)")
    p.add_argument("--strict", action="store_true", help="only what the gauge's own dump shows")
    p.add_argument("--leftovers", metavar="FILE", help="also write pre-format leftovers to FILE")
    p.add_argument("--layout", type=int, choices=sorted(lay.version for lay in LAYOUTS), metavar="N",
                   help="read the records of layout N (%s), whatever the chip was last formatted for: with "
                        "--leftovers, a log that firmware of the other layout has formatted away"
                        % " or ".join(str(v) for v in sorted(lay.version for lay in LAYOUTS)))
    p.add_argument("--impacts", metavar="FILE",
                   help="where the impact captures' waveforms go (default: the CSV's name with -impacts)")
    p.set_defaults(fn=cmd_decode)

    p = sub.add_parser("parse", help="a terminal's session log -> .csv and .bin")
    p.add_argument("capture")
    p.add_argument("-o", "--out", help="directory for the files (default: next to the capture)")
    p.set_defaults(fn=cmd_parse)

    p = sub.add_parser("ports", help="list candidate serial ports")
    p.set_defaults(fn=cmd_ports)

    p = sub.add_parser("serve", help="serve the web page on http://localhost")
    p.add_argument("--port", type=_port, default=8000)
    p.set_defaults(fn=cmd_serve)

    args = ap.parse_args(argv)
    if not args.cmd:
        ap.print_help()
        return 1
    try:
        code = args.fn(args)
        if sys.stdout is not None:              # (None: started with its output closed)
            sys.stdout.flush()                  # a full disk shows here, not as a traceback at exit
        return code
    except Problem as e:
        print("blackbox: %s" % e, file=sys.stderr)
        return 1
    except BrokenPipeError:
        return 0
    except OSError as e:
        if e.errno not in (errno.ENOSPC, errno.EIO, getattr(errno, "EDQUOT", -1), errno.EFBIG):
            raise
        try:
            sys.stdout = open(os.devnull, "w")  # nothing more can be written there
        except OSError:
            pass
        print("blackbox: cannot write the output: %s" % e.strerror, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
