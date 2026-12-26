# ---------------------------------------------------------------------------
# Rally CAN Gauge - tests for the black-box dump: firmware console, decoder,
# capture parser and the grab tool, all against the virtual gauge
# ---------------------------------------------------------------------------
# Nothing here needs a gauge. tools/sim is the firmware's own logger and
# console built for this machine; these tests make chip images with it, ask
# it for dumps, damage what it holds or what it sends, and check that
# tools/blackbox.py tells the truth about the result every time.
#
#   python3 tools/tests/run_tests.py          everything
#   python3 -m unittest -v tools/tests/test_blackbox.py -k grab
# ---------------------------------------------------------------------------

import gzip
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))

import bench                                    # noqa: E402
import blackbox                                 # noqa: E402

REPO = bench.REPO
TOOL = os.path.join(REPO, "tools", "blackbox.py")
LEGACY_CAPTURE = os.path.join(bench.FIXTURES, "legacy_capture.txt")
LEGACY_IMAGE = os.path.join(bench.FIXTURES, "legacy_image.bin")
# the sim step that lets the next record land whole and loses its pointer update (see sim_main.cpp)
WHOLE = "tear:%d" % blackbox.REC_SIZE
# What a gauge with the firmware before the IMU (record layout 4) printed for i, l and r: the virtual gauge
# built from that firmware, two power-ups, a few seconds of recording between the log dump and the image.
V4_CAPTURE = os.path.join(bench.FIXTURES, "v4_capture.txt.gz")

DUMP_BOTH = ["key:i", "pump:300", "key:l", "pump:8000", "key:r", "pump:20000"]
WHY_NO_SIM = None


def setUpModule():
    global WHY_NO_SIM
    WHY_NO_SIM = bench.build_sim()


def source(name):
    with open(os.path.join(REPO, "src", name), encoding="utf-8") as f:
        return f.read()


def read(path):
    with open(path, "rb") as f:
        return f.read()


def firmware_csv(transcript):
    """The CSV payload out of what a gauge printed, checked against the gauge's own
    CRC here, by hand - the yardstick must not depend on the parser under test."""
    lines = transcript.split(b"\n")
    begin = max(i for i, line in enumerate(lines) if line.startswith(b"#BBX CSV BEGIN"))
    end = max(i for i, line in enumerate(lines) if line.startswith(b"#BBX CSV END"))
    payload = b"".join(line + b"\n" for line in lines[begin + 1:end])
    fields = dict(tok.split(b"=") for tok in lines[end].split()[3:])
    assert fields[b"status"] == b"ok", lines[end]
    assert int(fields[b"crc32"], 16) == zlib.crc32(payload) & 0xFFFFFFFF, "sim CSV CRC"
    assert int(fields[b"rows"]) == payload.count(b"\n") - 1
    return payload.decode("ascii")


def info(transcript):
    line = [ln for ln in transcript.split(b"\n") if ln.startswith(b"#BBX INFO")][-1]
    return {k.decode(): v.decode() for k, v in (tok.split(b"=") for tok in line.split()[2:])}


class SimCase(unittest.TestCase):
    def setUp(self):
        if WHY_NO_SIM:
            self.skipTest(WHY_NO_SIM)
        self.dir = tempfile.mkdtemp(prefix="bbx-test-")
        self.addCleanup(shutil.rmtree, self.dir, True)

    def path(self, *names):
        return os.path.join(self.dir, *names)

    def make(self, name, *steps, image=None):
        """One power cycle; returns the path of the chip image it leaves."""
        out = self.path(name)
        bench.sim(*steps, image=image, save=out)
        return out

    def car(self):
        """A chip with two outings on it: alarms, a PDM trip, a clock."""
        a = self.make("car1.bin", "clock:14:20:00", "drive:120", "alarm:15", "event:0:4:1:23", "drive:30",
                      "event:1:2:3:9", "drive:10")
        return self.make("car.bin", "clock:15:02:10", "drive:40", "alarm:6", image=a)

    def dump(self, image, *steps, debug=False):
        """What the gauge prints when asked for both dumps."""
        return bench.sim(*(list(steps) + DUMP_BOTH), image=image, debug=debug)[0]

    def tool(self, *args, expect=0):
        done = subprocess.run([sys.executable, TOOL] + list(args), stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, timeout=180)
        out, err = done.stdout.decode(), done.stderr.decode()
        self.assertEqual(done.returncode, expect, "blackbox.py %s\n%s\n%s" % (" ".join(args), out, err))
        return out, err


# --- the copies of firmware tables in blackbox.py ------------------------------------

class Tables(unittest.TestCase):
    def test_crc16_is_ccitt_false(self):
        self.assertEqual(blackbox.crc16(b"123456789"), 0x29B1)

    def test_csv_header(self):
        m = re.search(r'static const char CSV_HEADER\[\] =((?:\s*"[^"]*")+);', source("fram_log.cpp"))
        header = "".join(re.findall(r'"([^"]*)"', m.group(1))).replace("\\n", "")
        self.assertEqual(blackbox.CSV_HEADER, header)

    def test_alarm_catalogue(self):
        rows = re.findall(r'^\s*\{ "(.{8})", ALARM_(RED|YELLOW|BLUE|GREEN),', source("alarms.cpp"), re.M)
        self.assertEqual([(name.rstrip(), colour.lower()) for name, colour in rows], blackbox.ALARMS)
        self.assertLessEqual(len(blackbox.ALARMS), 40)

    def test_pdm_tags(self):
        tags = re.findall(r'\{ "([A-Z0-9]{4})", LOAD_', source("config.h"))
        self.assertEqual([tags[:14], tags[14:]], blackbox.PDM_TAGS)
        names = re.search(r'names\[PDM_COUNT\] = \{ "(\w+)", "(\w+)" \}', source("vehicle_data.cpp"))
        self.assertEqual(list(names.groups()), blackbox.PDM_NAMES)

    def test_memory_map(self):
        config, log = source("config.h"), source("fram_log.cpp")

        def const(text, name):
            return int(re.search(r"\b%s\s*=\s*(0x[0-9A-Fa-f]+|\d+)" % name, text).group(1), 0)

        self.assertEqual(const(config, "FRAM_SIZE_BYTES"), blackbox.CHIP_SIZE)
        self.assertEqual(const(config, "FRAM_ADDR_HEADER"), blackbox.ADDR_HEADER)
        self.assertEqual(const(config, "FRAM_ADDR_FUEL"), blackbox.ADDR_FUEL)
        self.assertEqual(const(config, "FRAM_FUEL_SLOTS"), blackbox.FUEL_SLOTS)
        self.assertEqual(const(config, "FRAM_ADDR_LOGPTR"), blackbox.ADDR_LOGPTR)
        self.assertEqual(const(config, "FRAM_ADDR_LOG"), blackbox.ADDR_LOG)
        self.assertEqual(const(config, "ENGINE_RUNNING_RPM"), blackbox.ENGINE_RUNNING_RPM)
        self.assertEqual(const(log, "FRAM_LAYOUT_VERSION"), blackbox.LAYOUT)
        self.assertEqual(const(log, "RAW_LINE_BYTES"), blackbox.RAW_LINE_BYTES)
        # the ring ends where the impact captures begin: 8 slots of 4096 B at the top of the chip
        slots, each = const(config, "FRAM_EVENT_SLOTS"), const(config, "FRAM_EVENT_SLOT_BYTES")
        self.assertEqual(blackbox.CHIP_SIZE - slots * each, blackbox.ADDR_EVENTS)
        self.assertIn("LOG_CAPACITY = (FRAM_ADDR_EVENTS - FRAM_ADDR_LOG) / sizeof(LogRecord);", log)
        self.assertIn("static_assert(sizeof(LogRecord) == %d," % blackbox.REC_SIZE, log)
        self.assertEqual((blackbox.LAYOUT, blackbox.REC_SIZE, blackbox.CAPACITY), (5, 44, 2210))
        self.assertEqual(blackbox.LAYOUT_5.csv_header + "\n",
                         "".join(re.findall(r'^    "([^"]*)"', log.split("static const char CSV_HEADER[] =")[1]
                                            .split(";")[0], re.M)).replace("\\n", "\n"))
        # the layout before, which the tool still reads
        self.assertEqual(blackbox.LAYOUT_4.geometry, (4, 40, 3251))

    def test_g_cells_print_as_the_firmware_prints_them(self):
        # Every value the three g bytes of a record can hold, through the firmware's own arithmetic
        # (src/imu_codec.h, and the two snprintf lines of formatCsvRow) - against the tool's decoding.
        log = source("fram_log.cpp")
        self.assertIn("LOG_PEAK_FULL_SCALE_G = 320.0f;", log)
        self.assertIn('snprintf(gLon,  sizeof(gLon),  "%.2f", r.gLon50 / 50.0f);', log)
        self.assertIn('snprintf(gPeak, sizeof(gPeak), "%.1f", imuExpandU(r.gPeak, LOG_PEAK_FULL_SCALE_G));', log)
        cxx = shutil.which(os.environ.get("CXX", "c++"))
        if cxx is None:
            self.skipTest("no C++ compiler here")
        tmp = tempfile.mkdtemp(prefix="bbx-test-")
        self.addCleanup(shutil.rmtree, tmp, True)
        with open(os.path.join(tmp, "g.cpp"), "w") as f:
            f.write('#include <stdio.h>\n#include "imu_codec.h"\nint main()\n    {\n'
                    '    for (int code = 0; code < 256; code++) printf("%.1f\\n", imuExpandU((uint8_t)code, 320.0f));\n'
                    '    for (int v = -128; v < 128; v++) printf("%.2f\\n", (int8_t)v / 50.0f);\n'
                    # an impact capture's frames: every code at three full scales, and the time of every frame
                    '    for (int fs = 0; fs < 3; fs++) for (int v = -128; v < 128; v++)\n'
                    '        printf("%.2f\\n", imuExpand((int8_t)v, fs == 0 ? 320.0f : fs == 1 ? 100.0f : 16.0f));\n'
                    '    const float frameMs = 1000.0f * 4 / 960;\n'
                    '    for (int n = 0; n < 1200; n++) printf("%.1f\\n", (n - 250) * frameMs);\n'
                    '    return 0;\n    }\n')
        subprocess.run([cxx, "-O1", "-I", os.path.join(REPO, "src"), os.path.join(tmp, "g.cpp"),
                        "-o", os.path.join(tmp, "g")], check=True)
        lines = subprocess.run([os.path.join(tmp, "g")], stdout=subprocess.PIPE, check=True).stdout.decode().split()
        peaks, means, frames, times = lines[:256], lines[256:512], lines[512:1280], lines[1280:]
        self.assertEqual((len(peaks), len(means), peaks[0], peaks[255], means[0], means[128]),
                         (256, 256, "0.0", "320.0", "-2.56", "0.00"))
        self.assertEqual((len(frames), len(times), frames[0], frames[128], frames[255], times[0], times[250]),
                         (768, 1200, "-325.06", "0.00", "320.00", "-1041.7", "0.0"))
        self.assertEqual(["%.2f" % blackbox._expand(v, scale) for scale in (320.0, 100.0, 16.0) for v in range(-128, 128)],
                         frames)
        frame_ms = blackbox._f32(blackbox._f32(1000.0 * 4) / 960)
        self.assertEqual(["%.1f" % blackbox._f32((n - 250) * frame_ms) for n in range(1200)], times)
        self.assertEqual(blackbox.G_PEAK, peaks)

        def cells(g_lon, g_lat, g_peak, impact):
            raw = bytearray(blackbox.REC_SIZE)
            struct.pack_into("<I", raw, 0, 7)
            struct.pack_into("<bbBB", raw, 38, g_lon, g_lat, g_peak, impact)
            struct.pack_into("<H", raw, 42, blackbox.crc16(bytes(raw[:42])))
            row = blackbox.Record(0, bytes(raw)).csv().split(",")
            at = blackbox.CSV_FIELDS.index("g_lon")
            self.assertEqual((len(row), row[0]), (len(blackbox.CSV_FIELDS), "7"))
            return row[at:at + 4]

        for v in range(-127, 128):
            self.assertEqual(cells(v, -v, 0, 0), [means[v + 128], means[-v + 128], "0.0", ""], v)
        for code in range(256):
            self.assertEqual(cells(0, 0, code, code), ["0.00", "0.00", peaks[code], str(code) if code else ""], code)
        # -128 in the first of them: the IMU sent nothing, and all three cells stay empty
        self.assertEqual(cells(-128, 25, 200, 3), ["", "", "", "3"])
        self.assertEqual(cells(25, -128, 0, 0), ["0.50", "-2.56", "0.0", ""])

    def test_usb_ids_from_the_macos_registry(self):
        tree = [{"IORegistryEntryName": "USB Serial", "idVendor": 0x16C0, "idProduct": 0x0483,
                 "IORegistryEntryChildren": [{"IORegistryEntryChildren": [
                     {"IOCalloutDevice": "/dev/cu.usbmodem1", "IODialinDevice": "/dev/tty.usbmodem1"}]}]},
                {"idVendor": 0x0483, "idProduct": 0x5740,
                 "IORegistryEntryChildren": [{"IOCalloutDevice": "/dev/cu.usbmodem2"}]},
                {"IOCalloutDevice": "/dev/cu.Bluetooth-Incoming-Port"}]
        self.assertEqual(blackbox.usb_ids_in_registry(tree),
                         {"/dev/cu.usbmodem1": (0x16C0, 0x0483), "/dev/cu.usbmodem2": (0x0483, 0x5740)})


# --- the firmware's console, through the virtual gauge ---------------------------------

class Console(SimCase):
    def test_dumps_are_framed_checked_and_leave_the_chip_alone(self):
        car = self.car()
        after = self.path("after.bin")
        out = bench.sim(*DUMP_BOTH, image=car, save=after, debug=True)[0]
        csv = firmware_csv(out)                                 # asserts the CSV CRC by hand
        self.assertEqual(int(info(out)["records"]), csv.count("\n") - 1)
        self.assertEqual(read(car), read(after))                # reading changes nothing
        lines = [ln for ln in out.split(b"\n") if re.match(rb"^[0-9A-F]{5}:", ln)]
        self.assertEqual(len(lines), 4096)
        image = bytearray()
        for n, line in enumerate(lines):
            addr, data, crc = line.split(b":")
            self.assertEqual(int(addr, 16), n * 32)
            chunk = bytes.fromhex(data.decode())
            self.assertEqual(blackbox.crc16(int(addr, 16).to_bytes(3, "big") + chunk), int(crc, 16))
            image += chunk
        self.assertEqual(bytes(image), read(car))
        end = [ln for ln in out.split(b"\n") if ln.startswith(b"#BBX RAW END")][0]
        self.assertIn(b"lines=4096 crc32=%08X status=ok" % (zlib.crc32(bytes(image)) & 0xFFFFFFFF), end)

    def test_nothing_lands_between_the_rows(self):
        out = self.dump(self.car(), "host:40", debug=True)      # a slow reader, debug text on
        lines = out.split(b"\n")
        begin = max(i for i, line in enumerate(lines) if line.startswith(b"#BBX CSV BEGIN"))
        end = max(i for i, line in enumerate(lines) if line.startswith(b"#BBX CSV END"))
        for line in lines[begin + 2:end]:
            self.assertRegex(line, rb"^\d+,\d+,")

    def test_a_key_counts_only_when_it_comes_alone(self):
        car = self.car()
        quiet = bench.sim("pump:400", image=car)[0]

        def said(*steps):
            return bench.sim(*(list(steps) + ["pump:400"]), image=car)[0][len(quiet):]

        self.assertIn(b"#BBX INFO", said("key:i"))
        self.assertIn(b"#BBX INFO", said("key:i\r\n"))          # a terminal that sends whole lines
        self.assertEqual(said("key:ii"), b"")                   # two at once: a burst
        self.assertEqual(said("key:i", "pump:20", "key:i"), b"")
        self.assertEqual(said("key:FRAM console:  l = dump black box as CSV"), b"")
        self.assertEqual(said("key:l", "pump:10", "key:q"), b"")
        # ...and a key a moment after a burst is a key again
        self.assertIn(b"#BBX INFO", said("key:xyz", "pump:100", "key:i"))

    def test_a_slow_pass_cannot_turn_noise_into_a_key(self):
        # The console only knows when it READ a byte. When the superloop is held
        # up, bytes that arrived together are read far apart; that must cost a
        # key at worst, never make one.
        car = self.car()
        quiet = bench.sim("pump:400", image=car)[0]

        def said(*steps):
            return bench.sim(*(list(steps) + ["pump:400"]), image=car)[0][len(quiet):]

        # one key, read, and then the loop stalls: it is still that one key
        self.assertIn(b"#BBX INFO", said("key:i", "pump:1", "stall:200"))
        # a second byte turns up while the first is still waiting: both go
        self.assertEqual(said("key:i", "pump:1", "stall:200", "key:l"), b"")
        # a burst longer than one pass reads, its last byte read 200 ms later
        self.assertEqual(said("key:" + "x" * 64 + "i", "pump:1", "stall:200"), b"")
        self.assertEqual(said("key:" + "x" * 128 + "l", "pump:1", "stall:200", "pump:1", "stall:200"), b"")

    def test_format_takes_x_then_y_and_nothing_else(self):
        car = self.car()
        before = read(car)

        def after(*steps):
            out = self.path("fmt.bin")
            said = bench.sim(*steps, image=car, save=out)[0]
            return read(out), said

        for steps in (["key:XY", "pump:500"],                               # together
                      ["key:X", "pump:20", "key:Y", "pump:500"],            # too close
                      ["key:X then Y = FORMAT (erases fuel record + log)", "pump:500"],
                      ["key:X", "pump:300", "key:FORMAT ARMED: send 'Y' within 5 s to erase the FRAM",
                       "pump:500"],                                         # its own prompt, echoed
                      ["key:X", "pump:300", "key:i", "pump:300", "key:Y", "pump:500"],  # a key between
                      ["key:X", "pump:300", "key:ab", "pump:300", "key:Y", "pump:500"], # noise between
                      ["key:X", "pump:300", "key:" + "x" * 65, "pump:1", "stall:300", "key:Y", "pump:500"],
                      ["key:X", "pump:5200", "key:Y", "pump:500"],          # too late
                      ["key:Y", "pump:500"]):
            image, said = after(*steps)
            self.assertEqual(image, before, steps)
            self.assertNotIn(b"format complete", said, steps)

        image, said = after("key:X", "pump:300", "key:Y", "pump:500")
        self.assertIn(b"FORMAT ARMED", said)
        self.assertIn(b"FRAM: format complete", said)
        self.assertNotEqual(image, before)
        self.assertEqual(blackbox.Image(image).history, [])

    def test_a_reader_that_stops_ends_the_dump_and_is_told(self):
        out = bench.sim("txbuf:8192", "key:r", "pump:300", "host:0", "pump:7000", "host:", "pump:500",
                        "key:i", "pump:300", image=self.car())[0]
        self.assertRegex(out, rb"#BBX RAW END lines=\d+ crc32=[0-9A-F]{8} status=stalled")
        self.assertIn(b"#BBX INFO", out.split(b"status=stalled")[1])

    def test_a_key_aborts_and_a_dead_chip_is_reported(self):
        car = self.car()
        out = bench.sim("key:r", "pump:300", "key:q", "pump:300", image=car)[0]
        self.assertRegex(out, rb"#BBX RAW END lines=\d+ crc32=[0-9A-F]{8} status=aborted")
        out = bench.sim("key:l", "pump:5", "fail:3", "pump:1000", image=car)[0]
        self.assertIn(b"status=read-error", out)


# --- chip image -> CSV ---------------------------------------------------------------------

class Decoder(SimCase):
    def assert_strict_matches_firmware(self, image, *steps):
        out = self.dump(image, *steps)
        csv = firmware_csv(out)
        img = blackbox.Image(read(image))
        self.assertEqual(img.csv(strict=True), csv)
        return img, csv, info(out)

    def test_decodes_exactly_what_the_firmware_prints(self):
        self.assert_strict_matches_firmware(self.car())

    def test_the_g_columns_and_an_impact(self):
        # The IMU's part of a record: the average g fore-aft and sideways, the hardest hit, and the
        # number of the latest impact capture - none of it while the IMU is silent.
        image = self.make("imu.bin", "clock:10:00:00", "drive:4", "imu:0.5,-0.25", "drive:8", "hit:12.3",
                          "drive:8", "imu:-1.4,2.2,0.3", "alarm:6", "imu:off", "drive:6")
        img, csv, _inf = self.assert_strict_matches_firmware(image)
        rows = [dict(zip(blackbox.CSV_FIELDS, r.split(","))) for r in csv.splitlines()[1:]]
        g = [(r["g_lon"], r["g_lat"], r["g_peak"], r["impact"]) for r in rows]
        self.assertEqual(g[0], ("", "", "", ""))                       # before the IMU came alive
        self.assertIn(("0.50", "-0.24", "1.1", ""), g)                 # cruising: 1.1 g is gravity and the rest
        hit = max(range(len(g)), key=lambda i: float(g[i][2] or 0))
        self.assertGreater(float(g[hit][2]), 12.0)
        self.assertEqual({x[3] for x in g[:hit]}, {""})                # no capture before the hit...
        self.assertEqual({x[3] for x in g[hit:]}, {"1"})               # ...and its number from then on
        self.assertIn(("-1.40", "2.20"), [x[:2] for x in g])
        self.assertEqual(g[-1], ("", "", "", "1"))                     # the IMU gone quiet again
        # the tool's own summary reads the same file
        out, _ = self.tool("decode", image)
        self.assertIn("%d records" % len(rows), out)

    def hits(self):
        """A chip with three impact captures: a hit from below, one from above while the car is braking
        and turning, and one that the power going cut short."""
        return self.make("hits.bin", "clock:10:00:00", "imu:0.3,-0.1", "drive:4", "hit:12.3", "drive:8",
                         "imu:-0.6,0.9", "hit:-30:4", "alarm:8", "hit:55:20", "drive:2")

    def gauge_impacts(self, image):
        """What the gauge itself prints for e and for E: (the listing's lines, the waveform CSV)."""
        said = bench.sim("key:e", "pump:600", "key:E", "pump:3000", image=image)[0].decode()
        said = said.replace("\r\n", "\n").split("\n")
        first = next(i for i, ln in enumerate(said) if ln.startswith("impact "))
        count = next(i for i, ln in enumerate(said) if ln.startswith("impacts: ") and "slots used" in ln)
        head, done = said.index(blackbox.IMPACT_HEADER), said.index("impacts: dump done")
        self.assertLess(first, count)
        self.assertLess(count, head)
        return said[first:count], "".join(ln + "\n" for ln in said[head:done]), said[count]

    def test_impact_captures_come_out_as_the_gauge_prints_them(self):
        image = self.hits()
        listing, waves, count = self.gauge_impacts(image)
        self.assertEqual(count, "impacts: 3 of 8 slots used. 'E' dumps the waveforms as CSV.")
        img = blackbox.Image(read(image))
        self.assertEqual([c.id for c in img.captures], [1, 2, 3])
        self.assertEqual([ln for c in img.captures for ln in c.summary()], listing)
        self.assertEqual(img.impacts_csv(), waves)
        # what is in them: two whole captures of 100 blocks of 12 frames, and the one the power cut short
        self.assertEqual([(c.complete, c.blocks_written) for c in img.captures[:2]], [(True, 100), (True, 100)])
        self.assertFalse(img.captures[2].complete)
        self.assertIn("INCOMPLETE (power lost while recording?)", listing[6])
        self.assertTrue(0 < img.captures[2].blocks_written < 100, listing[6])
        rows = [ln.split(",") for ln in waves.split("\n") if ln and ln[0].isdigit()]
        self.assertEqual(len(rows), (200 + img.captures[2].blocks_written) * 12)
        vert = {cap: [float(r[4]) for r in rows if r[0] == cap] for cap in "123"}
        self.assertGreater(max(vert["1"]), 12.0)
        self.assertLess(min(vert["2"]), -25.0)                         # the hit from above: negative g
        self.assertGreater(max(vert["3"]), 50.0)
        self.assertIn("0.0", [r[1] for r in rows if r[0] == "1"])       # time zero is the trigger
        two = [r for r in rows if r[0] == "2"]                         # the second: braking and turning by then,
        self.assertGreater(float(two[0][2]), 0)                         # still speeding up a second before it,
        at = next(r for r in two if r[1] == "0.0")
        self.assertTrue(float(at[2]) < 0 < float(at[3]) and float(at[4]) < -25, at)
        self.assertEqual((two[0][1], two[-1][1]), ("-1041.7", "3954.2"))   # a second before to four after
        # the tool's own commands
        out, _ = self.tool("decode", image, "-o", self.path("d", "log.csv"))
        self.assertIn("impact captures: 3 of 8 slots used", out)
        for line in listing:
            self.assertIn("  " + line, out)
        self.assertIn("Wrote the waveform(s) of 3 impact capture(s) to " + self.path("d", "log-impacts.csv"), out)
        self.assertEqual(read(self.path("d", "log-impacts.csv")).decode(), waves)
        out, _ = self.tool("decode", image, "-o", self.path("d", "log.csv"), "--impacts", self.path("d", "w.csv"))
        self.assertEqual(read(self.path("d", "w.csv")).decode(), waves)
        with open(self.path("d", "w.csv"), "w") as f:
            f.write("something else\n")
        _out, err = self.tool("decode", image, "-o", self.path("d", "log.csv"), "--impacts", self.path("d", "w.csv"),
                              expect=1)
        self.assertIn("is already there and holds something else", err)
        out, _ = self.tool("show", image)
        self.assertIn("impact captures: 3 of 8 slots used", out)
        # a capture file: parse writes the waveforms beside the log and the image, show lists the captures
        with open(self.path("cap.txt"), "wb") as f:
            f.write(self.dump(image))
        out, _ = self.tool("parse", self.path("cap.txt"), "-o", self.path("p"))
        self.assertIn(self.path("p", "cap-impacts.csv") + "   the impact captures' waveforms, read from the chip image",
                      out)
        self.assertEqual(read(self.path("p", "cap-impacts.csv")).decode(), waves)
        self.assertIn("  " + listing[0], out)
        out, _ = self.tool("show", self.path("cap.txt"))
        self.assertIn("impact captures: 3 of 8 slots used", out)
        self.assertIn("  " + listing[3], out)

    def test_no_impact_captures(self):
        out, _ = self.tool("decode", self.car(), "-o", self.path("log.csv"))
        self.assertIn("impact captures: none stored", out)
        self.assertFalse(os.path.exists(self.path("log-impacts.csv")))
        out, _ = self.tool("decode", self.car(), "-o", self.path("log.csv"), "--impacts", self.path("w.csv"))
        self.assertIn("No impact captures on this chip: %s is not written" % self.path("w.csv"), out)
        self.assertFalse(os.path.exists(self.path("w.csv")))
        # a chip of the layout before the captures: nothing is looked for where its ring ran
        old = blackbox.Image(read(LEGACY_IMAGE))
        self.assertEqual((old.captures, old.impact_lines()), ([], []))

    def test_a_capture_slot_with_one_header_copy_damaged(self):
        # two copies of the header: the newest whose check passes counts, as on the gauge
        image = self.hits()
        data = bytearray(read(image))
        at = blackbox.ADDR_EVENTS                                       # slot 0, copy A
        newest = max(range(2), key=lambda copy: data[at + copy * 64 + 3])
        data[at + newest * 64 + 20] ^= 0x01
        with open(self.path("one.bin"), "wb") as f:
            f.write(data)
        listing, waves, _count = self.gauge_impacts(self.path("one.bin"))
        img = blackbox.Image(bytes(data))
        self.assertEqual([ln for c in img.captures for ln in c.summary()], listing)
        self.assertEqual(img.impacts_csv(), waves)
        data[at + (1 - newest) * 64 + 20] ^= 0x01                       # both gone: the slot holds no capture
        with open(self.path("none.bin"), "wb") as f:
            f.write(data)
        listing, waves, count = self.gauge_impacts(self.path("none.bin"))
        img = blackbox.Image(bytes(data))
        self.assertEqual(count, "impacts: 2 of 8 slots used. 'E' dumps the waveforms as CSV.")
        self.assertEqual(([c.id for c in img.captures], [ln for c in img.captures for ln in c.summary()]),
                         ([2, 3], listing))
        self.assertEqual(img.impacts_csv(), waves)

    def test_a_chip_of_the_layout_before(self):
        # 40-byte records, written by firmware from before the IMU. This firmware does not read them:
        # it formats such a chip at power-up, and its own dump is empty from then on.
        out = self.dump(LEGACY_IMAGE)
        self.assertIn(b"FRAM: formatting", out)
        self.assertEqual(firmware_csv(out), blackbox.CSV_HEADER + "\n")
        # The tool reads the image as what its header says it is.
        old = blackbox.Image(read(LEGACY_IMAGE))
        self.assertEqual((old.lay.version, old.lay.rec_size, old.lay.capacity), (4, 40, 3251))
        self.assertEqual(old.csv(strict=True).split("\n")[0], blackbox.LAYOUT_4.csv_header)
        self.assertGreater(len(old.history), 50)

    def test_clock_never_set(self):
        image = self.make("noclock.bin", "clock:unset", "drive:30", "alarm:5")
        img, csv, _ = self.assert_strict_matches_firmware(image)
        self.assertTrue(all(row.split(",")[2] == "" for row in csv.splitlines()[1:]))

    def test_bare_bench_and_every_pdm_verdict(self):
        steps = ["clock:08:00:00", "bench:20"]
        for box in (0, 1):
            for output in (0, 6, 13):
                for verdict in (1, 2, 3):
                    steps += ["event:%d:%d:%d:%d" % (box, output, verdict, 5 + output), "alarm:2"]
        img, csv, _ = self.assert_strict_matches_firmware(self.make("bench.bin", *steps))
        events = {row.split(",")[23] for row in csv.splitlines()[1:]} - {""}
        self.assertIn("PDME:FAN1:TRP", events)
        self.assertIn("PDML:SHRC:FLT", events)
        self.assertEqual(len(events), 18)

    def test_a_ring_that_has_gone_round(self):
        image = self.make("round.bin", "clock:10:00:00", "alarm:3400")
        img, csv, inf = self.assert_strict_matches_firmware(image)
        self.assertEqual(len(img.history), blackbox.CAPACITY)
        self.assertEqual(inf["records"], str(blackbox.CAPACITY))
        self.assertEqual((img.older, img.unreadable, img.tail, img.leftovers), ([], [], None, []))
        # power dies half way through the next record: the oldest record is lost to
        # it, every other one still reads - before and after the next boot
        torn = self.make("round-torn.bin", "alarm:3", "tear:17", "alarm:2", image=image)
        img, csv, _ = self.assert_strict_matches_firmware(torn)
        self.assertEqual(len(img.history), blackbox.CAPACITY - 1)

    def test_record_written_but_power_gone_before_its_pointer(self):
        for cut in (WHOLE, "tearptr:5"):
            image = self.make("orphan.bin", "clock:10:00:00", "alarm:6", cut, "alarm:3")
            img, csv, inf = self.assert_strict_matches_firmware(image)
            self.assertIsNotNone(img.tail, cut)
            self.assertEqual(img.tail.seq, int(inf["nextseq"]))
            self.assertEqual(img.tail.seq, img.history[-1].seq + 1)
            self.assertEqual(len(img.records()), len(img.history) + 1)
            last, lost = img.history[-1].f, img.tail.f      # one a second: the lost one is next
            self.assertEqual((lost[2], lost[3], lost[4]), (last[2], last[3], last[4] + 1))
            # the gauge does not know that record: its next one takes the slot
            later = self.make("later.bin", "clock:11:00:00", "alarm:3", image=image)
            self.assertIsNone(blackbox.Image(read(later)).tail)

    def test_half_written_record(self):
        image = self.make("half.bin", "clock:10:00:00", "alarm:6", "tear:17", "alarm:3")
        img, csv, _ = self.assert_strict_matches_firmware(image)
        self.assertIsNone(img.tail)
        self.assertEqual(len(img.records()), len(img.history))

    def test_torn_fuel_slot_falls_back_to_the_save_before(self):
        whole = blackbox.Image(read(self.make("fuel.bin", "clock:10:00:00", "alarm:6")))
        image = self.make("fuel-torn.bin", "clock:10:00:00", "alarm:6", "tearfuel:10", "alarm:3")
        torn = blackbox.Image(read(image))
        # the save that was cut is gone; the one before it is what counts (the
        # cut can catch save #6 still on its way to the chip, or #7)
        self.assertIn(torn.fuel[0], (whole.fuel[0] - 1, whole.fuel[0]))
        said = bench.sim("pump:10", image=image)[0]
        self.assertIn(b"Fuel calc restored from FRAM: %.2f gal" % torn.fuel[1], said)

    def test_damaged_record_in_the_middle(self):
        car = self.car()
        data = bytearray(read(car))
        total = len(blackbox.Image(bytes(data)).history)
        victim = 40                                             # record #41, slot 40
        data[blackbox.ADDR_LOG + victim * blackbox.REC_SIZE + 9] ^= 0x10
        hurt = self.path("hurt.bin")
        with open(hurt, "wb") as f:
            f.write(data)
        img, csv, inf = self.assert_strict_matches_firmware(hurt)
        self.assertEqual(int(inf["records"]), total)            # the gauge still counts them all
        self.assertEqual(len(img.history), total - victim - 1)  # its dump stops at the damage
        self.assertEqual([r.seq for r in img.older], list(range(1, victim + 1)))
        self.assertEqual(img.unreadable, [(victim, victim + 1)])
        seqs = [int(row.split(",")[0]) for row in img.csv().splitlines()[1:]]
        self.assertEqual(seqs, [s for s in range(1, total + 1) if s != victim + 1])
        out, _ = self.tool("decode", hurt, "-o", self.path("hurt.csv"))
        self.assertIn("behind 1 unreadable record(s): %d records" % victim, out)

    def test_records_from_before_a_format_are_still_there(self):
        car = self.car()
        old_csv = firmware_csv(self.dump(car))
        wiped = self.make("wiped.bin", "key:X", "pump:300", "key:Y", "pump:500", image=car)
        img, csv, inf = self.assert_strict_matches_firmware(wiped)
        self.assertEqual((inf["records"], len(img.history), img.tail), ("0", 0, None))
        self.assertEqual(img.csv(records=img.leftovers), old_csv)
        # logging again eats them from the front, one slot per record
        reused = self.make("reused.bin", "clock:20:00:00", "alarm:6", image=wiped)
        img, csv, _ = self.assert_strict_matches_firmware(reused)
        old_rows = old_csv.splitlines()[1:]
        self.assertEqual(img.csv(records=img.leftovers).splitlines()[1:], old_rows[len(img.history):])
        out, _ = self.tool("decode", reused, "-o", self.path("new.csv"), "--leftovers", self.path("old.csv"))
        self.assertIn("left over from before a format", out)
        self.assertEqual(read(self.path("old.csv")).decode().splitlines()[1:], old_rows[len(img.history):])

    def test_both_pointers_unreadable(self):
        car = self.car()
        data = bytearray(read(car))
        whole = blackbox.Image(bytes(data))
        data[blackbox.ADDR_LOGPTR:blackbox.ADDR_LOGPTR + 32] = b"\xA5" * 32
        img = blackbox.Image(bytes(data))
        self.assertTrue(img.pointer_inferred)
        self.assertEqual(img.csv(), whole.csv())
        # ...but that is this tool's reading. The gauge would restart its log.
        self.assertFalse(img.gauge_sees)
        self.assertEqual(img.csv(strict=True), blackbox.CSV_HEADER + "\n")
        self.assertIn("the gauge itself would show none of it", "\n".join(img.report()))

    def test_lost_pointers_on_a_chip_that_was_formatted(self):
        # 40 records, a format, 10 new ones: the numbers run on from the new log into
        # what is left of the old one, and the highest number on the chip is the OLD log's.
        old = self.make("o.bin", "clock:10:00:00", "alarm:40")
        new = self.make("n.bin", "key:X", "pump:300", "key:Y", "pump:500", "clock:16:00:00", "alarm:10", image=old)
        whole = blackbox.Image(read(new))
        self.assertEqual((len(whole.history), len(whole.leftovers)), (10, 30))
        data = bytearray(read(new))
        data[blackbox.ADDR_LOGPTR:blackbox.ADDR_LOGPTR + 32] = b"\xA5" * 32
        img = blackbox.Image(bytes(data))
        self.assertEqual([r.seq for r in img.history], list(range(1, 11)))
        self.assertEqual(img.csv(), whole.csv())
        self.assertEqual(img.csv(records=img.leftovers), whole.csv(records=whole.leftovers))

    def test_the_last_record_after_a_format(self):
        # Every log starts again at slot 0 with #1, so after a format the slot the next
        # record goes to already holds a record with exactly that number: the old log's.
        fmt = ["key:X", "pump:300", "key:Y", "pump:500"]
        old = self.make("o.bin", "clock:10:00:00", "alarm:30")

        # the power goes as a record is written: it is the new log's, and it is found
        torn = self.make("t.bin", *(fmt + ["clock:12:00:00", "alarm:6", WHOLE, "alarm:3"]), image=old)
        img = blackbox.Image(read(torn))
        self.assertIsNotNone(img.tail)
        self.assertEqual((img.tail.seq, img.tail.idx), (img.next_seq, img.next_idx))
        self.assertTrue(img.tail.csv().split(",")[2].startswith("12:00:"), img.tail.csv())
        self.assertEqual(img.csv().splitlines()[-1], img.tail.csv())
        self.assertTrue(all(r.csv().split(",")[2].startswith("10:00:") for r in img.leftovers))
        self.assertEqual(len(img.leftovers), 30 - img.next_seq)

        # no power was lost: the same slot holds the old log's record, and that is all it is
        clean = self.make("c.bin", *(fmt + ["clock:12:00:00", "alarm:6"]), image=old)
        img = blackbox.Image(read(clean))
        self.assertEqual((img.tail, img.doubt), (None, None))
        self.assertEqual(len(img.leftovers), 31 - img.next_seq)

        # the old log ended exactly one record further on: nothing behind it to compare
        # with. Its clock is against it - but a gauge left powered for more than half a
        # day and then cut off as it wrote would look the same. It is shown, not counted.
        six = self.make("6.bin", "clock:10:00:00", "alarm:6")
        five = self.make("5.bin", *(fmt + ["clock:17:30:00", "alarm:5"]), image=six)
        img = blackbox.Image(read(five))
        self.assertEqual(len(img.history) + 1, len(blackbox.Image(read(six)).history))
        self.assertEqual((img.tail, img.doubt.seq, img.leftovers), (None, 6, []))
        self.assertIn("BEFORE it - or more than half a day after; nothing else on the chip", img.doubt_how)
        self.assertEqual(len(img.records()), 5)

        # one record, a format, nothing since: it could be either, and that is what is said
        one = self.make("1.bin", "clock:10:00:00", "alarm:1")
        self.assertEqual(len(blackbox.Image(read(one)).history), 1)
        none = self.make("0.bin", *fmt, image=one)
        img = blackbox.Image(read(none))
        self.assertEqual((img.tail, img.history, img.leftovers), (None, [], []))
        self.assertEqual(img.doubt.seq, 1)
        self.assertEqual(img.csv(), blackbox.CSV_HEADER + "\n")
        out, _ = self.tool("show", none)
        self.assertIn("the chip does not say which", out)
        self.assertIn(img.doubt.csv(), out)
        self.assertIn("The log is empty.", out)

    def test_a_leftover_in_the_next_slot_is_not_called_a_power_cut(self):
        # No power was lost in any of these. What sits in the next slot is an older log's
        # record of that number - the last one of its log, so nothing behind it gives it away.
        fmt = ["key:X", "pump:300", "key:Y", "pump:500"]
        a = self.make("a.bin", "clock:08:00:00", "alarm:30")
        b = self.make("b.bin", *(fmt + ["clock:11:00:00", "alarm:9"]), image=a)
        c = self.make("c.bin", *(fmt + ["clock:07:00:00", "alarm:8"]), image=b)
        img, csv, _ = self.assert_strict_matches_firmware(c)
        self.assertEqual((img.tail, img.doubt.seq, len(img.records())), (None, 9, 8))
        self.assertIn("4 h 0 min after #8", img.doubt_how)
        self.assertEqual(img.csv(), csv)

        # A chip whose header was lost is formatted anew with the count back at 1:
        # "formatted 1 time(s)" does not mean it never held another log.
        seven = bytearray(read(self.make("7.bin", "clock:17:00:00", "alarm:7")))
        seven[0] ^= 0xFF
        with open(self.path("7x.bin"), "wb") as f:
            f.write(seven)
        six = self.make("6.bin", "clock:10:00:00", "alarm:6", image=self.path("7x.bin"))
        img, csv, _ = self.assert_strict_matches_firmware(six)
        self.assertEqual((img.format_count, img.tail, img.doubt.seq, len(img.records())), (1, None, 7, 6))
        self.assertIn("nothing else on the chip is from an earlier log", img.doubt_how)
        out, _ = self.tool("decode", six, "-o", self.path("six.csv"))
        self.assertIn("Wrote 6 record(s)", out)
        self.assertIn("7 h 0 min after #6", out)
        self.assertNotIn("never indexed", out)

        # ...and the same two logs when the power did go as a record was written: said, with why
        torn = self.make("t.bin", "clock:10:00:00", "alarm:7", WHOLE, "alarm:2", image=self.path("7x.bin"))
        img = blackbox.Image(read(torn))
        self.assertEqual((img.tail.seq, img.doubt), (img.next_seq, None))
        self.assertIn("1 s after #%d, in the same power-up" % img.history[-1].seq, img.tail_why)
        self.assertEqual(img.csv().splitlines()[-1], img.tail.csv())

    def test_lost_pointers_where_nothing_marks_the_end(self):
        # The old log is LATER in the day than the new one, same session number: its
        # records can follow the new log's, clock and all. The end is not known, and
        # that is what is said - with the place the log may really end.
        fmt = ["key:X", "pump:300", "key:Y", "pump:500"]
        old = self.make("o.bin", "clock:16:00:00", "alarm:40")
        new = self.make("n.bin", *(fmt + ["clock:10:00:00", "alarm:10"]), image=old)
        data = bytearray(read(new))
        data[blackbox.ADDR_LOGPTR:blackbox.ADDR_LOGPTR + 32] = b"\xA5" * 32
        img = blackbox.Image(bytes(data))
        self.assertIn("after #10 at 10:00:10, session 1 (next: #11 at 16:00:11, session 1)", img.end_unsure)
        with open(self.path("lost.bin"), "wb") as f:
            f.write(data)
        for verb in ("decode", "show"):
            out, _ = self.tool(*([verb, self.path("lost.bin")] + (["-o", self.path("lost.csv")] if verb == "decode" else [])))
            self.assertIn("an older log may lie behind the current one", out, verb)
        # A chip that was only ever formatted once has no older log to run into.
        data = bytearray(read(self.car()))
        data[blackbox.ADDR_LOGPTR:blackbox.ADDR_LOGPTR + 32] = b"\xA5" * 32
        self.assertIsNone(blackbox.Image(bytes(data)).end_unsure)

        # The first slot gone as well: the numbers still say where the ring starts, and
        # here the clock runs backwards at the seam (old 10:00, new 16:00).
        old = self.make("o2.bin", "clock:10:00:00", "alarm:40")
        new = self.make("n2.bin", *(fmt + ["clock:16:00:00", "alarm:10"]), image=old)
        whole = blackbox.Image(read(new))
        data = bytearray(read(new))
        data[blackbox.ADDR_LOGPTR:blackbox.ADDR_LOGPTR + 32] = b"\xA5" * 32
        data[blackbox.ADDR_LOG + 9] ^= 0x10
        img = blackbox.Image(bytes(data))
        self.assertEqual([r.seq for r in img.history], list(range(2, 11)))
        self.assertEqual(img.unreadable, [(0, 1)])
        self.assertEqual(img.csv(records=img.leftovers), whole.csv(records=whole.leftovers))

    def test_lost_pointers_and_a_damaged_record(self):
        # The damage must not be taken for the end of the log: the newest records lie beyond it.
        for name, steps, victim in (("short", ["clock:10:00:00", "alarm:40"], 20),
                                    ("round", ["clock:10:00:00", "alarm:3400"], 100)):
            data = bytearray(read(self.make(name + ".bin", *steps)))
            data[blackbox.ADDR_LOG + victim * blackbox.REC_SIZE + 9] ^= 0x10
            hurt = blackbox.Image(bytes(data))
            data[blackbox.ADDR_LOGPTR:blackbox.ADDR_LOGPTR + 32] = b"\xA5" * 32
            img = blackbox.Image(bytes(data))
            self.assertTrue(img.pointer_inferred, name)
            self.assertEqual((img.next_seq, img.next_idx), (hurt.next_seq, hurt.next_idx), name)
            self.assertEqual(img.csv(), hurt.csv(), name)
            self.assertEqual((img.unreadable, img.leftovers), (hurt.unreadable, []), name)

    def test_leftovers_of_two_formats_are_kept_apart(self):
        fmt = ["key:X", "pump:300", "key:Y", "pump:500"]
        a = self.make("a.bin", "clock:08:00:00", "alarm:30")
        b = self.make("b.bin", *(fmt + ["clock:11:00:00", "alarm:20"]), image=a)
        c = self.make("c.bin", *(fmt + ["clock:15:00:00", "alarm:8"]), image=b)
        img = blackbox.Image(read(c))
        self.assertEqual([(run[0].seq, run[-1].seq) for run in img.leftover_runs], [(9, 20), (21, 30)])
        out, _ = self.tool("decode", c, "-o", self.path("new.csv"), "--leftovers", self.path("old.csv"))
        self.assertIn("22 record(s) in 2 run(s), #9 to #20 (11:00:09 to 11:00:20), #21 to #30", out)
        # ...and read back, the file shows two logs, not one that runs 21 hours
        out, _ = self.tool("show", self.path("old.csv"))
        self.assertIn("in 2 session(s)", out)
        self.assertNotIn("1260 min", out)

    def test_a_full_ring_with_the_last_record_unindexed(self):
        # The orphan sits where the oldest record was. That one is gone, not damaged.
        full = self.make("full.bin", "clock:09:00:00", "alarm:3300", WHOLE, "alarm:3")
        img = blackbox.Image(read(full))
        self.assertIsNotNone(img.tail)
        self.assertEqual((img.unreadable, img.older, img.leftovers), ([], [], []))
        self.assertEqual(len(img.history), blackbox.CAPACITY - 1)

    def test_blank_chip_wrong_size_and_other_layouts(self):
        blank = blackbox.Image(b"\xFF" * blackbox.CHIP_SIZE)
        self.assertEqual(blank.csv(), blackbox.CSV_HEADER + "\n")
        self.assertFalse(blank.header_ok)
        with self.assertRaises(blackbox.Problem):
            blackbox.Image(b"\x00" * 1000)
        data = bytearray(read(self.car()))
        data[4:6] = (3).to_bytes(2, "little")                   # says layout 3...
        data[30:32] = blackbox.crc16(bytes(data[:30])).to_bytes(2, "little")  # ...with a valid CRC
        # Formatted since by firmware with another layout: its header and pointers are
        # not ours to read, but a format does not wipe the ring.
        other = blackbox.Image(bytes(data))
        whole = blackbox.Image(read(self.car()))
        self.assertTrue(other.other_layout)
        self.assertEqual((other.history, other.tail, other.doubt, other.records(strict=True)), ([], None, None, []))
        self.assertEqual(other.csv(records=other.leftovers), whole.csv())
        self.assertIn("layout 3", "\n".join(other.report()))
        out, _ = self.tool("decode", self.path("car.bin"), "-o", self.path("l3.csv"))
        self.assertIn("Wrote 127 record(s)", out)

    def test_a_log_that_firmware_of_the_other_layout_has_formatted_away(self):
        # Flash this firmware onto a gauge whose chip still holds a log in layout 4, and its first power-up formats the
        # chip. The old records stay on the ring until new ones overwrite them, but the header now says layout 5 - so the
        # tools read the chip as that, saw an empty log, and said nothing.
        old = blackbox.Image(read(LEGACY_IMAGE))
        self.assertEqual((old.lay.version, len(old.records()), old.beneath), (4, 61, None))
        after = self.path("after.bin")
        self.assertIn(b"FRAM: formatted", bench.sim("pump:200", image=LEGACY_IMAGE, save=after)[0])
        img = blackbox.Image(read(after))
        self.assertEqual((img.lay.version, img.records(), img.leftovers, img.beneath), (5, [], [], (4, 61)))
        out, _ = self.tool("decode", after, "-o", self.path("new.csv"))
        self.assertIn("under this log: 61 record(s) of record layout 4, from before the chip was formatted for layout 5 (new "
                      "records and impact captures overwrite them; decode --layout 4 --leftovers FILE writes out what is "
                      "left)", out)
        lost = self.path("old.csv")
        out, _ = self.tool("decode", "--layout", "4", "--leftovers", lost, "-o", self.path("none.csv"), after)
        self.assertIn("note: the chip was last formatted for record layout 5 (44-byte records, 2210 slots). A format does not "
                      "wipe the ring: below is what is left on it of layout 4", out)
        self.assertNotIn("does not read", out)
        self.assertIn("Wrote 61 leftover record(s)", out)
        self.assertEqual(read(lost).decode(), old.csv())        # the whole old log, as its own firmware prints it
        # Ten new records are written over the first eleven old ones; the rest is as it was.
        bench.sim("alarm:10", image=after, save=after)
        img = blackbox.Image(read(after))
        self.assertEqual((len(img.records()), img.beneath), (10, (4, 50)))
        rest = blackbox.Image(read(after), layout=4)
        self.assertEqual([r.csv() for r in rest.leftovers], [r.csv() for r in old.records()][11:])
        self.assertEqual(rest.records(), [])
        # A capture of the chip says so as well, with the command to get them.
        cap = self.path("cap.txt")
        with open(cap, "wb") as f:
            f.write(bench.sim("key:i", "pump:300", "key:l", "pump:3000", "key:r", "pump:20000", image=after)[0])
        out, _ = self.tool("show", cap)
        self.assertIn("The chip also holds 50 record(s) of a log in record layout 4, from before it was formatted for layout 5. "
                      "They last until new records and impact captures overwrite them. Get them with:", out)
        self.assertIn("decode --layout 4 --leftovers old4.csv IMAGE.bin", out)

    def test_a_layout_5_chip_formatted_by_layout_4_firmware(self):
        # The other way round: the chip of a dead gauge, moved to one that runs firmware from before the IMU.
        chip = self.make("hits.bin", "clock:10:00:00", "imu:0.3,-0.1", "drive:4", "hit:12.3", "drive:8")
        whole = blackbox.Image(read(chip))
        self.assertIsNone(whole.beneath)
        data = bytearray(read(chip))
        header = struct.pack(blackbox.HEADER_FMT[:-1], blackbox.MAGIC, 4, 40, 3251, 1, b"\0" * 14)
        pointer = struct.pack(blackbox.PTR_FMT[:-1], 1, 0, 0, b"\0" * 5)
        data[0:0x240] = bytes(0x240)            # what that firmware's format writes: header, fuel slots, log pointers
        data[0:32] = header + struct.pack("<H", blackbox.crc16(header))
        data[0x220:0x230] = pointer + struct.pack("<H", blackbox.crc16(pointer))
        moved = blackbox.Image(bytes(data))
        self.assertEqual((moved.lay.version, moved.records(), moved.beneath), (4, [], (5, len(whole.records()))))
        self.assertEqual(moved.captures, [])
        back = blackbox.Image(bytes(data), layout=5)
        self.assertEqual("".join(r.csv() + "\n" for r in back.leftovers), whole.csv().split("\n", 1)[1])
        self.assertEqual(back.impacts_csv(), whole.impacts_csv())
        self.assertIn("the ring of layout 4 runs through the impact captures' part of the chip: if 2432 records or more have "
                      "been logged since that format, captures listed below may hold samples that are not theirs",
                      "\n".join(back.report()))

    def test_the_old_log_of_a_lone_image_gets_no_empty_file_in_the_place_of_the_log(self):
        # The page says: save the .bin, run decode --layout 4 --leftovers on it. With nothing else in the folder that also
        # wrote IMAGE.csv, empty - which then passed for the log, and stopped the plain decode ("already there").
        bench.sim("alarm:10", image=LEGACY_IMAGE, save=self.path("grab.bin"))
        image, log, old = self.path("grab.bin"), self.path("grab.csv"), self.path("old.csv")
        out, _ = self.tool("decode", "--layout", "4", image)
        self.assertIn("decode --layout 4 --leftovers FILE writes them out", out)            # the command as it has to be typed
        self.assertIn("The chip's current log is not of layout 4: no CSV of it is written (decode without --layout does "
                      "that). Add --leftovers FILE for the records above", out)
        self.assertFalse(os.path.exists(log))
        out, _ = self.tool("decode", "--layout", "4", "--leftovers", old, "--impacts", self.path("hits.csv"), image)
        self.assertIn("Wrote 50 leftover record(s)", out)
        self.assertIn("Record layout 4 has no impact captures: ", out)
        self.assertFalse(os.path.exists(log))
        out, _ = self.tool("decode", image)
        self.assertIn("Wrote 10 record(s) to " + log, out)

    def test_which_log_is_the_newer_one_when_the_header_does_not_read(self):
        # The layout with more records on the ring was taken. For the first 1500 records or so after a chip was formatted
        # for layout 5 that is the OLD log: the last moments were left out, and called the older ones.
        after = self.path("after.bin")
        bench.sim("alarm:10", image=LEGACY_IMAGE, save=after)
        now = blackbox.Image(read(after))
        def flipped(data):
            return data[:1] + bytes([data[1] ^ 0x10]) + data[2:]
        img = blackbox.Image(flipped(read(after)))
        self.assertFalse(img.header_ok)
        self.assertEqual((img.lay.version, img.csv(), img.beneath), (5, now.csv(), (4, 50)))
        self.assertTrue(img.order_known)
        # ...and a chip of layout 4 with such a header is still read as that
        old = blackbox.Image(flipped(read(LEGACY_IMAGE)))
        self.assertEqual((old.lay.version, len(old.records()), old.beneath), (4, 61, None))
        # With the log pointer gone too nothing says which log is the newer, and nothing is claimed; the command given for
        # the other one brings it.
        data = bytearray(flipped(read(after)))
        data[0x220:0x240] = bytes(32)
        img = blackbox.Image(bytes(data))
        self.assertEqual((img.lay.version, img.beneath, img.order_known), (4, (5, 10), False))
        said = "\n".join(img.report())
        self.assertNotIn("from before the chip was formatted for", said)
        self.assertIn("the chip also holds 10 record(s) of record layout 5. Its header would say which log is the newer one, "
                      "and does not read (decode --layout 5 -o FILE reads those)", said)
        with open(self.path("bad.bin"), "wb") as f:
            f.write(bytes(data))
        self.tool("decode", "--layout", "5", "-o", self.path("five.csv"), self.path("bad.bin"))
        self.assertEqual(read(self.path("five.csv")).decode(), now.csv())

    def test_a_few_old_records_where_nothing_ever_writes_are_not_a_log(self):
        # Some records of a full layout-4 ring are never overwritten: one between the new ring and the capture slots, and
        # one here and there behind the last byte of a capture. They made the note about an old log a permanent one.
        old, data = read(LEGACY_IMAGE), bytearray(read(self.car()))
        for slot in (2431, 2533, 2738, 2840, 2943, 3045, 3250):
            data[0x400 + 40 * slot:0x400 + 40 * slot + 40] = old[0x400:0x400 + 40]
        self.assertIsNone(blackbox.Image(bytes(data)).beneath)
        for slot in (2534, 2535):
            data[0x400 + 40 * slot:0x400 + 40 * slot + 40] = old[0x400:0x400 + 40]
        self.assertEqual(blackbox.Image(bytes(data)).beneath, (4, 9))

    def test_the_other_layout_is_not_seen_where_it_is_not(self):
        for data in (b"\xFF" * blackbox.CHIP_SIZE, b"\0" * blackbox.CHIP_SIZE, read(self.car()), read(LEGACY_IMAGE)):
            self.assertIsNone(blackbox.Image(data).beneath)
        # named, the chip's own layout changes nothing; and a layout this tool does not read is refused
        car = self.path("car.bin")
        self.assertEqual(blackbox.Image(read(car), layout=5).report(), blackbox.Image(read(car)).report())
        _out, err = self.tool("decode", "--layout", "3", car, expect=2)
        self.assertIn("--layout", err)


# --- captures: what a terminal logged -------------------------------------------------------

class Captures(SimCase):
    def setUp(self):
        super().setUp()
        self.image = self.car()
        self.capture = self.dump(self.image, debug=True)
        self.csv = firmware_csv(self.capture)

    def parsed(self, data):
        return blackbox.parse_capture(data)

    def assert_good(self, data):
        parser = self.parsed(data)
        blk = parser.best_csv()
        self.assertIsNotNone(blk, [b.verdict() for b in parser.csv_blocks])
        self.assertFalse(blk.legacy)
        self.assertEqual(blackbox.csv_text(blk), self.csv)
        image, how = parser.best_image()
        self.assertEqual((image, how), (read(self.image), "verified"))
        return parser

    def assert_bad(self, data, csv=True, raw=True):
        parser = self.parsed(data)
        if csv:
            self.assertIsNone(parser.best_csv())
        if raw:
            self.assertEqual(parser.best_image(), (None, None))
        return parser

    def test_a_clean_capture(self):
        parser = self.assert_good(self.capture)
        self.assertEqual(parser.info["layout"], "5")

    def test_line_ends_prefixes_and_junk_around_it(self):
        self.assert_good(self.capture.replace(b"\r\n", b"\n").replace(b"\n", b"\r\n"))
        stamped = b"".join(b"[12:34:56.789] " + line + b"\n" for line in self.capture.split(b"\n"))
        self.assert_good(stamped)
        self.assert_good(b"\xef\xbb\xbf#HOST tool=x grabbed=2026-01-01T00:00:00+0000\n" + self.capture)
        self.assert_good(b"half a line with no begi" + self.capture + b"\n[ECU ] trailing chatter")
        self.assert_good(self.capture[:-1] if self.capture.endswith(b"\n") else self.capture)

    def test_every_kind_of_damage_is_caught(self):
        cap = self.capture
        rows = [m.start() for m in re.finditer(rb"^\d+,\d+,", cap, re.M)]
        raws = [m.start() for m in re.finditer(rb"^[0-9A-F]{5}:", cap, re.M)]
        line_len = cap.index(b"\n", raws[10]) + 1 - raws[10]

        def cut(start, length):
            return cap[:start] + cap[start + length:]

        row5 = cap[rows[5]:rows[6]]
        row6 = cap[rows[6]:rows[7]]
        # a row lost, doubled, swapped with its neighbour; one character changed
        self.assert_bad(cut(rows[5], len(row5)), raw=False)
        self.assert_bad(cap[:rows[6]] + row5 + cap[rows[6]:], raw=False)
        self.assert_bad(cap[:rows[5]] + row6 + row5 + cap[rows[7]:], raw=False)
        flipped = bytearray(cap)
        flipped[rows[5] + 4] ^= 0x01
        self.assert_bad(bytes(flipped), raw=False)
        # a raw line lost; a digit of its data, its address or its CRC changed
        self.assert_bad(cut(raws[10], line_len), csv=False)
        for offset in (0, 8, line_len - 3):
            flipped = bytearray(cap)
            flipped[raws[10] + offset] = ord("0") if flipped[raws[10] + offset] != ord("0") else ord("1")
            parser = self.assert_bad(bytes(flipped), csv=False)
            self.assertEqual(parser.raw_blocks[-1].bad, 1)
        # cut off anywhere: in a row, in the CSV's END line, in a raw line, in the RAW END line
        csv_end, raw_end = cap.index(b"#BBX CSV END"), cap.index(b"#BBX RAW END")
        for at in (rows[3] + 7, rows[-1] + 2, csv_end + 20, csv_end + 45):
            self.assert_bad(cap[:at])
        for at in (raws[100] + 30, raws[-1] + 70):
            self.assert_bad(cap[:at], csv=False)
        for at in (raw_end + 20, raw_end + 46):
            # every line is there and vouches for itself; only the END line's word on
            # the whole is missing - so it is an image, but not one called verified
            parser = self.parsed(cap[:at])
            self.assertFalse(parser.raw_blocks[-1].verdict()[0])
            self.assertEqual(parser.best_image(), (read(self.image), "unchecked"))
        self.assertTrue(cap[csv_end:].startswith(b"#BBX CSV END rows=127 crc32="), cap[csv_end:csv_end + 60])
        # an END line that is honest about the count but not the content, and the reverse
        end = re.search(rb"#BBX CSV END rows=(\d+) crc32=([0-9A-F]{8}) status=ok", cap)
        self.assert_bad(cap.replace(end.group(0), end.group(0).replace(end.group(2), b"DEADBEEF")), raw=False)
        wrong_rows = b"rows=%d" % (int(end.group(1)) + 1)
        self.assert_bad(cap.replace(end.group(0), end.group(0).replace(b"rows=" + end.group(1), wrong_rows)),
                        raw=False)
        for status in (b"aborted", b"stalled", b"read-error"):
            parser = self.assert_bad(cap.replace(b"status=ok", b"status=" + status), raw=False)
            self.assertFalse(parser.raw_blocks[-1].verdict()[0])
            # (no real dump ends that way with all its lines out; here they are, so the
            # image is still built from them - and not called verified)
            self.assertEqual(parser.best_image()[1], "unchecked")

    def test_the_good_attempt_wins_whatever_surrounds_it(self):
        cap = self.capture
        rows = [m.start() for m in re.finditer(rb"^\d+,\d+,", cap, re.M)]
        broken = cap[:rows[5]] + cap[rows[6]:]
        for mix in (broken + cap, cap + broken, broken + cap + broken):
            parser = self.parsed(mix)
            self.assertEqual(blackbox.csv_text(parser.best_csv()), self.csv)
            self.assertEqual(parser.best_image()[0], read(self.image))
        # a dump that starts again before it ended: the first one never closed
        start = cap.index(b"#BBX CSV BEGIN")
        parser = self.parsed(cap[:rows[5]] + cap[start:])
        self.assertEqual([b.verdict()[0] for b in parser.csv_blocks], [False, True])

    def test_an_image_from_the_good_lines_of_two_bad_dumps(self):
        cap = self.capture
        start = cap.index(b"#BBX RAW BEGIN")
        stop = cap.index(b"\n", cap.index(b"#BBX RAW END")) + 1
        raw = cap[start:stop]
        raws = [m.start() for m in re.finditer(rb"^[0-9A-F]{5}:", raw, re.M)]
        one = raw[:raws[100]] + raw[raws[300]:]                 # lines 100-299 missing
        two = raw[:raws[2000]] + raw[raws[2500]:]               # lines 2000-2499 missing
        parser = self.parsed(one + two)
        self.assertEqual([b.verdict()[0] for b in parser.raw_blocks], [False, False])
        self.assertEqual(parser.best_image(), (read(self.image), "merged"))
        self.assertEqual(self.parsed(one + one).best_image(), (None, None))

    def test_the_previous_firmware(self):
        parser = self.parsed(read(LEGACY_CAPTURE))
        blk = parser.best_csv()
        self.assertTrue(blk.legacy)
        self.assertEqual(len(blk.rows), 61)
        self.assertIn("no checksum", blk.verdict()[1])
        text = blackbox.csv_text(blk)
        # the same records as that chip's image decodes to, in today's spelling
        self.assertEqual(text, blackbox.Image(read(LEGACY_IMAGE)).csv(strict=True))
        # a row gone from an unchecked dump still shows: the numbers have a hole
        data = read(LEGACY_CAPTURE)
        rows = [m.start() for m in re.finditer(rb"^\d+,\d+,", data, re.M)]
        self.assertIsNone(self.parsed(data[:rows[20]] + data[rows[21]:]).best_csv())

    def test_command_line(self):
        cap = self.path("session.log")
        with open(cap, "wb") as f:
            f.write(self.capture)
        out, _ = self.tool("parse", cap, "-o", self.path("out"))
        self.assertIn("checksum ok", out)
        self.assertEqual(read(self.path("out/session.csv")).decode(), self.csv)
        self.assertEqual(read(self.path("out/session.bin")), read(self.image))
        for name in ("out/session.csv", "out/session.bin", "session.log"):
            out, _ = self.tool("show", self.path(name))
            self.assertIn("in 2 session(s)", out)
            self.assertIn("PDM event at", out)
            self.assertIn("OIL LOW (red)", out)
            self.assertIn("The log stops with the engine turning (#127 at 15:02:56, session 2)", out)
        out, _ = self.tool("show", LEGACY_CAPTURE)
        self.assertIn("no checksum", out)
        with open(self.path("junk.txt"), "wb") as f:
            f.write(self.capture[:3000])
        _, err = self.tool("parse", self.path("junk.txt"), expect=1)
        self.assertIn("nothing intact", err)
        _, err = self.tool("show", self.path("nope.bin"), expect=1)
        self.assertIn("cannot read", err)

    def test_a_capture_gives_the_same_log_as_a_grab(self):
        # A damaged record stops the gauge's own dump; the image in the same
        # capture has what lies behind it, and parse/show use it.
        data = bytearray(read(self.image))
        data[blackbox.ADDR_LOG + 40 * blackbox.REC_SIZE + 9] ^= 0x10     # record #41
        hurt = self.path("hurt.bin")
        with open(hurt, "wb") as f:
            f.write(data)
        cap = self.path("hurt.txt")
        with open(cap, "wb") as f:
            f.write(self.dump(hurt))
        img = blackbox.Image(bytes(data))
        out, _ = self.tool("parse", cap, "-o", self.path("out"))
        self.assertIn("From the chip image: 40 record(s), #1 to #40, that the gauge's own dump cannot reach", out)
        self.assertEqual(read(self.path("out/hurt.csv")).decode(), img.csv())
        out, _ = self.tool("show", cap)
        self.assertIn("%d records, #1 to #127, in 2 session(s) - with 1 gap(s)" % (len(img.records())), out)
        # decode says no rather than replace a CSV that holds something else
        with open(self.path("out/hurt.csv"), "a") as f:
            f.write("edited\n")
        _, err = self.tool("decode", self.path("out/hurt.bin"), expect=1)
        self.assertIn("is already there and holds something else", err)

    def raw_block(self, capture, without=()):
        """The chip-image dump out of a capture, minus the lines for the given line numbers."""
        start = capture.index(b"#BBX RAW BEGIN")
        stop = capture.index(b"\n", capture.index(b"#BBX RAW END")) + 1
        gone = {b"%05X:" % (n * blackbox.RAW_LINE_BYTES) for n in without}
        return b"".join(line + b"\n" for line in capture[start:stop].split(b"\n")[:-1]
                        if line[:6] not in gone)

    def test_lines_of_two_chip_states_do_not_make_an_image(self):
        # The gauge records between two dumps when an alarm is up. Each line of each
        # dump passes its own check; the two halves still do not add up to a chip.
        later = self.make("later.bin", "clock:16:00:00", "alarm:5", image=self.image)
        cap2 = self.dump(later)
        one, two = read(self.image), read(later)
        differ = [n for n in range(blackbox.RAW_LINES) if one[n * 32:n * 32 + 32] != two[n * 32:n * 32 + 32]]
        ptr, rec = blackbox.ADDR_LOGPTR // 32, differ[-1]
        self.assertIn(ptr, differ)
        self.assertNotEqual(ptr, rec)
        # each dump lost a line the other one has - but has in another state
        parser = self.parsed(self.raw_block(self.capture, [ptr]) + self.raw_block(cap2, [rec]))
        self.assertEqual(parser.best_image(), (None, None))
        self.assertTrue(parser.image_in_pieces())
        mixed = self.path("mixed.txt")
        with open(mixed, "wb") as f:
            f.write(self.capture[:self.capture.index(b"#BBX RAW BEGIN")]
                    + self.raw_block(self.capture, [ptr]) + self.raw_block(cap2, [rec]))
        out, _ = self.tool("parse", mixed, "-o", self.path("mixed"))
        self.assertIn("different chip states", out)
        self.assertFalse(os.path.exists(self.path("mixed/mixed.bin")))
        out, _ = self.tool("show", mixed)
        self.assertIn("chip image: none", out)
        # where the hole is in a part of the chip that did not change, the other dump
        # may fill it - and the gauge's own checksum for that dump proves the result
        same = next(n for n in range(2000, 2100) if n not in differ)
        parser = self.parsed(self.raw_block(self.capture, [ptr]) + self.raw_block(cap2, [same]))
        self.assertEqual(parser.best_image(), (two, "merged"))
        # ...and an older state proven is still said to be the older one
        parser = self.parsed(self.raw_block(self.capture, [same]) + self.raw_block(cap2, [ptr]))
        self.assertEqual(parser.best_image(), (one, "merged"))
        self.assertIn("taken before it", " ".join(blackbox.capture_notes(parser, None, "merged")))

    def test_an_older_dump_is_not_passed_off_as_the_log(self):
        later = self.make("later.bin", "clock:16:00:00", "alarm:5", image=self.image)
        cap2 = self.dump(later)
        rows = [m.start() for m in re.finditer(rb"^\d+,\d+,", cap2, re.M)]
        broken = cap2[:rows[5]] + cap2[rows[6]:cap2.index(b"#BBX RAW BEGIN")]    # newest dump: a row lost
        both = self.path("both.txt")
        with open(both, "wb") as f:
            f.write(self.capture[:self.capture.index(b"#BBX RAW BEGIN")] + broken)
        out, _ = self.tool("show", both)
        self.assertIn("NOTE: the last log dump in this file did not come through", out)
        self.assertIn("dump 1 of 2", out)
        out, _ = self.tool("parse", both, "-o", self.path("both"))
        self.assertIn("NOTE: the last log dump in this file did not come through", out)

    def test_two_dumps_run_together_are_not_one_image(self):
        # A raw dump that never finished (the gauge was switched off), three more records,
        # a second raw dump whose BEGIN line and one data line - the pointers - are not in
        # the file. Its END line is, with status=ok: it speaks for the second chip state,
        # and what the lines add up to is neither state.
        later = self.make("later.bin", "clock:16:00:00", "alarm:3", image=self.image)
        cap2 = self.dump(later)
        one = self.capture[self.capture.index(b"#BBX RAW BEGIN"):]
        one = one[:[m.start() for m in re.finditer(rb"^[0-9A-F]{5}:", one, re.M)][3000]]
        two = cap2[cap2.index(b"#BBX RAW BEGIN"):]
        two = two[two.index(b"\n") + 1:]                                   # no BEGIN line
        ptr = re.search(rb"^00220:[^\n]*\n", two, re.M)
        two = two[:ptr.start()] + two[ptr.end():]                          # no line 00220
        parser = self.parsed(one + b"\nrebooting...\n" + two)
        self.assertEqual([(len(b.lines), b.headless) for b in parser.raw_blocks], [(3000, False), (4095, True)])
        self.assertEqual(parser.best_image(), (None, None))
        self.assertTrue(parser.image_in_pieces())
        # The first dump complete but for its END line, then the second: the first is an
        # image of the chip as it was - unchecked, and said to be the older dump.
        whole = cap2[cap2.index(b"#BBX RAW BEGIN"):]
        whole = whole[whole.index(b"\n") + 1:]
        mixed = self.parsed(self.capture[self.capture.index(b"#BBX RAW BEGIN"):self.capture.index(b"#BBX RAW END")]
                            + whole.replace(ptr.group(0), b""))
        self.assertEqual(mixed.best_image(), (read(self.image), "unchecked"))
        self.assertIs(mixed.image_block, mixed.raw_blocks[0])
        # Every line sound, the END line whole - and the two do not agree (a line changed
        # and given a matching CRC of its own). That is not "unchecked": it is no image.
        m = re.search(rb"^(00140):([0-9A-F]{64}):([0-9A-F]{4})\r?$", self.capture, re.M)
        data = bytearray(bytes.fromhex(m.group(2).decode()))
        data[3] ^= 0x40
        crc = blackbox.crc16(int(m.group(1), 16).to_bytes(3, "big") + bytes(data))
        forged = self.capture.replace(m.group(2) + b":" + m.group(3), data.hex().upper().encode() + b":%04X" % crc)
        parser = self.parsed(forged)
        self.assertEqual((parser.raw_blocks[-1].bad, len(parser.raw_blocks[-1].lines)), (0, 4096))
        self.assertEqual(parser.best_image(), (None, None))
        # a damaged line does not start a new dump, whatever its address says
        raws = [m.start() for m in re.finditer(rb"^[0-9A-F]{5}:", self.capture, re.M)]
        hurt = bytearray(self.capture)
        hurt[raws[10]:raws[10] + 5] = b"00000"
        self.assertEqual(len(self.parsed(bytes(hurt)).raw_blocks), 1)

    def test_a_log_and_an_image_of_two_different_logs_are_kept_apart(self):
        # One file, two chip states that are not one log: the log dump, then a format and
        # new records, then the image. Nothing overlaps, so nothing clashes - and they
        # must still not be put together.
        fmt = ["key:X", "pump:300", "key:Y", "pump:500"]
        new = self.make("new.bin", *(fmt + ["clock:13:00:00", "alarm:9"]), image=self.image)
        cap2 = self.dump(new)
        mixed = self.path("mixed.txt")
        with open(mixed, "wb") as f:
            f.write(self.capture[:self.capture.index(b"#BBX RAW BEGIN")] + cap2[cap2.index(b"#BBX RAW BEGIN"):])
        for verb in (["show", mixed], ["parse", mixed, "-o", self.path("mixed")]):
            out, _ = self.tool(*verb)
            self.assertIn("is not the same log as the log dump", out, verb)
            self.assertIn("It was dumped after the log", out, verb)
            self.assertNotIn("logged after the CSV dump was taken", out, verb)
        self.assertEqual(read(self.path("mixed", "mixed.csv")).decode(), self.csv)
        self.assertEqual(read(self.path("mixed", "mixed.bin")), read(new))
        # the same chip a few records later IS the same log: those records are added
        later = self.make("later.bin", "clock:16:00:00", "alarm:3", image=self.image)
        cap3 = self.dump(later)
        with open(mixed, "wb") as f:
            f.write(self.capture[:self.capture.index(b"#BBX RAW BEGIN")] + cap3[cap3.index(b"#BBX RAW BEGIN"):])
        out, _ = self.tool("show", mixed)
        self.assertIn("logged after the CSV dump was taken", out)
        self.assertNotIn("not the same log", out)

    def test_an_image_taken_before_the_log_keeps_the_record_a_power_cut_left(self):
        # 'r' first: the image holds a record written as the power went. The gauge is
        # powered again and writes its next record over it; then 'l'. That record is
        # nowhere but in the image, and it is shown - not merged, not dropped.
        torn = self.make("torn.bin", "clock:10:00:00", "alarm:19", WHOLE, "alarm:2")
        tail = blackbox.Image(read(torn)).tail
        self.assertIsNotNone(tail)
        first = bench.sim("key:r", "pump:20000", image=torn)[0]
        again = self.make("again.bin", "clock:10:30:00", "alarm:4", image=torn)
        second = bench.sim("key:l", "pump:9000", image=again)[0]
        rl = self.path("rl.txt")
        with open(rl, "wb") as f:
            f.write(first + second)
        out, _ = self.tool("show", rl)
        self.assertIn("was dumped before the log. It holds a record the log does not: #%d, written as "
                      "the power went" % tail.seq, out)
        self.assertIn(tail.csv(), out)
        self.assertNotIn("disagree", out)
        self.assertNotIn("--strict", out)

    def test_output_that_would_destroy_or_cannot_be_written(self):
        # decode never writes over a file that holds something else - a second run with
        # the same names must not replace a fuller recovery with a poorer one
        fmt = ["key:X", "pump:300", "key:Y", "pump:500"]
        wiped = self.make("wiped.bin", *fmt, image=self.image)
        later = self.make("wlater.bin", "clock:16:40:00", "alarm:20", image=wiped)
        old = self.path("old.csv")
        out, _ = self.tool("decode", wiped, "-o", self.path("a.csv"), "--leftovers", old)
        self.assertIn("Wrote 127 leftover record(s)", out)
        kept = read(old)
        _, err = self.tool("decode", later, "-o", self.path("b.csv"), "--leftovers", old, expect=1)
        self.assertIn("is already there and holds something else - give --leftovers another name", err)
        self.assertEqual(read(old), kept)
        self.assertFalse(os.path.exists(self.path("b.csv")))
        _, err = self.tool("decode", later, "-o", self.path("a.csv"), expect=1)
        self.assertIn("give -o another name", err)
        self.tool("decode", wiped, "-o", self.path("a.csv"), "--leftovers", old)    # the same again: fine
        # a port that is not one; output that has nowhere to go
        for port in ("99999", "-1", "x"):
            _, err = self.tool("serve", "--port", port, expect=2)
            self.assertIn("a port is a number from 1 to 65535", err)
        if os.path.exists("/dev/full"):
            with open("/dev/full", "w") as full:
                done = subprocess.run([sys.executable, TOOL, "decode", wiped, "-o", self.path("c.csv")],
                                      stdout=full, stderr=subprocess.PIPE, timeout=60)
            self.assertEqual(done.returncode, 1)
            self.assertIn("blackbox: cannot write the output", done.stderr.decode())
            self.assertNotIn("Traceback", done.stderr.decode())
        # a row with a form feed in it, under a checksum that passes: no merge, no traceback
        odd = self.capture.replace(b"\n7,", b"\n7\x0c,", 1)
        self.assertNotEqual(odd, self.capture)
        blk = self.parsed(odd).csv_blocks[0]
        end = re.search(rb"#BBX CSV END rows=\d+ crc32=([0-9A-F]{8}) status=ok", odd)
        odd = odd.replace(end.group(1), b"%08X" % blackbox.crc32(blk.payload()), 1)
        with open(self.path("odd.txt"), "wb") as f:
            f.write(odd)
        out, err = self.tool("show", self.path("odd.txt"))
        self.assertNotIn("Traceback", err)

    def test_files_that_are_not_what_they_seem(self):
        # a capture that happens to be exactly as long as a chip image is still a capture
        head = self.capture[:self.capture.index(b"#BBX RAW BEGIN")]
        chatter = b"[SCRN] draw max 2140us, skipped=0\r\n" * 4000
        exact = head + chatter[:blackbox.CHIP_SIZE - len(head) - 1] + b"\n"
        self.assertEqual(len(exact), blackbox.CHIP_SIZE)
        self.assertFalse(blackbox.looks_like_image(exact))
        self.assertFalse(blackbox.looks_like_image(chatter[:blackbox.CHIP_SIZE]))
        self.assertTrue(blackbox.looks_like_image(read(self.image)))
        self.assertTrue(blackbox.looks_like_image(b"\xFF" * blackbox.CHIP_SIZE))
        self.assertTrue(blackbox.looks_like_image(b"\x00" * blackbox.CHIP_SIZE))
        path = self.path("exact.txt")
        with open(path, "wb") as f:
            f.write(exact)
        out, _ = self.tool("show", path)
        self.assertIn("127 records, #1 to #127", out)
        # a CSV whose first line of data is cut short; a record number no integer will take
        self.assertEqual(blackbox.load_rows(blackbox.CSV_HEADER + "\n1,2,3\n"), [])
        legacy = read(LEGACY_CAPTURE)
        huge = legacy.replace(b"\n1,", b"\n" + b"9" * 5000 + b",", 1)
        self.assertIsNone(self.parsed(huge).best_csv())
        # a megabyte of digits where a row should be costs no time worth mentioning
        started = time.monotonic()
        self.parsed(b"#BBX CSV BEGIN rows=1\n" + b"7" * 300000 + b"\n")
        self.assertLess(time.monotonic() - started, 5)

    def test_one_session_number_two_power_ups(self):
        # The session number is one byte: after 256 power-ups it comes round again.
        row = self.csv.splitlines()[1].split(",")

        def rows(first, session, clock, count=3):
            out = []
            for i in range(count):
                cells = list(row)
                cells[0], cells[1], cells[2] = str(first + i), str(session), "%s:%02d" % (clock, i + 1)
                out.append(",".join(cells))
            return out

        text = "\n".join([blackbox.CSV_HEADER] + rows(13, 5, "06:05") + rows(16, 6, "06:10")
                          + rows(781, 5, "10:21") + rows(784, 6, "10:30")) + "\n"
        path = self.path("wrap.csv")
        with open(path, "w") as f:
            f.write(text)
        out, _ = self.tool("show", path, "--session", "5")
        self.assertIn("6 records, #13 to #783, in 2 session(s)", out)
        self.assertIn("Session 5: 3 records, #13 to #15, 06:05:01 to 06:05:03", out)
        self.assertIn("Session 5: 3 records, #781 to #783, 10:21:01 to 10:21:03", out)
        _, err = self.tool("show", path, "--session", "99", expect=1)
        self.assertIn("no session 99 in this log (it has 5, 6)", err)
        _, err = self.tool("show", path, "--last", "-3", expect=2)
        self.assertIn("must be 0 or more", err)

    def test_summary_points_at_the_engine_not_at_the_end_of_the_log(self):
        rows = blackbox.load_rows(self.csv)
        stopped = [r for r in rows if r.session == 2]
        text = "\n".join(blackbox.summarise(rows))
        self.assertIn("The log stops with the engine turning (#127 at 15:02:56, session 2). The last 12", text)
        # the same log with the engine stopped for its last eight records
        lines = self.csv.splitlines()
        for i in range(len(lines) - 8, len(lines)):
            cells = lines[i].split(",")
            cells[4] = "0"
            lines[i] = ",".join(cells)
        text = "\n".join(blackbox.summarise(blackbox.load_rows("\n".join(lines) + "\n")))
        self.assertIn("The engine last turns in #119 at 15:02:47, session 2. "
                      "The 12 record(s) up to there, and the first 3 after:", text)
        self.assertIn("... then 5 more record(s) with the engine stopped: 5 in the same session, to 15:02:56.", text)
        self.assertEqual(len(stopped), 27)
        # and a log in which it never turns at all
        for i in range(1, len(lines)):
            cells = lines[i].split(",")
            cells[4] = "0"
            lines[i] = ",".join(cells)
        text = "\n".join(blackbox.summarise(blackbox.load_rows("\n".join(lines) + "\n")))
        self.assertIn("The engine does not turn anywhere in this log. Its last 12 record(s):", text)
        self.assertEqual(text.count("the engine never turned"), 2)

    def test_summary_numbers(self):
        rows = blackbox.load_rows(self.csv)
        text = "\n".join(blackbox.summarise(rows))
        table = [line.split(",") for line in self.csv.splitlines()[1:]]
        self.assertIn("%d records, #1 to #%d, in 2 session(s)" % (len(table), len(table)), text)
        for session in ("1", "2"):
            mine = [r for r in table if r[1] == session]
            running = [int(r[5]) for r in mine if int(r[4]) > 400]
            want = "rpm max %d | oil min %d psi (engine running) | coolant max %d C | oil max %d C" % (
                max(int(r[4]) for r in mine), min(running), max(int(r[7]) for r in mine),
                max(int(r[6]) for r in mine))
            self.assertIn(want, text)
            oil_low = [r for r in mine if int(r[blackbox.CSV_FIELDS.index("alarm_hex")], 16) & 1]
            self.assertIn("OIL LOW (red)      %4d record(s), first #%s %s, last #%s %s" % (
                len(oil_low), oil_low[0][0], oil_low[0][2], oil_low[-1][0], oil_low[-1][2]), text)


# --- what 'show' says of a log: the second review's findings -----------------------------------

class LayoutBefore(unittest.TestCase):
    """A grab someone still has on file from before the IMU: 40-byte records, 28 columns."""

    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="bbx-test-")
        self.addCleanup(shutil.rmtree, self.dir, True)
        self.capture = gzip.decompress(read(V4_CAPTURE))
        self.file = os.path.join(self.dir, "v4.txt")
        with open(self.file, "wb") as f:
            f.write(self.capture)

    def tool(self, *args):
        done = subprocess.run([sys.executable, TOOL] + list(args), stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, timeout=180)
        self.assertEqual(done.returncode, 0, done.stderr.decode())
        return done.stdout.decode()

    def test_the_capture_is_read_as_it_always_was(self):
        self.assertIn(b"#BBX INFO proto=1 layout=4 recsize=40 capacity=3251 ", self.capture)
        mine = firmware_csv(self.capture)                               # the gauge's own rows, checked by hand
        self.assertEqual(mine.split("\n")[0], blackbox.LAYOUT_4.csv_header)
        self.assertEqual(len(blackbox.LAYOUT_4.csv_header.split(",")), 28)
        out = self.tool("parse", self.file, "-o", os.path.join(self.dir, "out"))
        self.assertIn("log dump 1: 69 rows - checksum ok", out)
        self.assertIn("chip image dump 1: 4096 good lines, 0 damaged - checksum ok", out)
        self.assertIn("From the chip image: 9 record(s), #70 to #78, logged after the CSV dump was taken.", out)
        self.assertNotIn("does not know record layout", out)
        saved = read(os.path.join(self.dir, "out", "v4.csv")).decode()
        self.assertTrue(saved.startswith(mine))                         # those rows, byte for byte...
        img = blackbox.Image(read(os.path.join(self.dir, "out", "v4.bin")))
        self.assertEqual((img.lay.version, img.lay.rec_size, img.lay.capacity, len(img.history)), (4, 40, 3251, 78))
        self.assertEqual(saved, img.csv(strict=True))                   # ...and the nine only the image has
        out = self.tool("show", self.file)
        self.assertIn("78 records, #1 to #78, in 2 session(s)", out)
        self.assertNotIn("NOTE", out)
        out = self.tool("decode", os.path.join(self.dir, "out", "v4.bin"), "-o", os.path.join(self.dir, "dec.csv"))
        self.assertIn("chip image: layout 4, formatted 1 time(s)", out)
        self.assertEqual(read(os.path.join(self.dir, "dec.csv")).decode(), saved)


class Reading(SimCase):
    FMT = ["key:X", "pump:300", "key:Y", "pump:500"]

    def rows_of(self, image):
        return blackbox.load_rows(blackbox.Image(read(image)).csv())

    def write(self, name, data):
        with open(self.path(name), "wb") as f:
            f.write(data)
        return self.path(name)

    def test_readings_after_the_engine_computer_goes_quiet_are_not_a_turning_engine(self):
        # The gauge logs ecu.rpm as it stands: with the computer off the bus every record
        # repeats the last values received. NO CAN takes 3 s to come up.
        lost = self.make("lost.bin", "clock:14:00:00", "drive:20", "lost:60")
        rows = self.rows_of(lost)
        blind = next(i for i, r in enumerate(rows) if "NO CAN" in r.alarms)
        ecu = lambda r: [r.cells[c] for c in blackbox.ECU_CELLS]
        live = blind
        while live > 0 and ecu(rows[live - 1]) == ecu(rows[blind]):
            live -= 1
        self.assertGreater(blind - live, 1)                 # a repeat before the alarm came up
        self.assertGreater(rows[-1].num("rpm"), 0)          # ... and the rpm stays frozen to the end
        self.assertEqual(blackbox.stale_rows(rows), {id(r) for r in rows[live + 1:]})
        out, _ = self.tool("show", lost)
        self.assertIn("The last record that shows the engine turning is #%d at %s, session 1. After it the "
                      "rpm does not move: %d record(s), to #%d at %s, repeat it to the digit, with NO CAN "
                      "showing from #%d (the alarm takes 3 s to come up)." % (
                          rows[live].seq, rows[live].time, len(rows) - live - 1, rows[-1].seq, rows[-1].time,
                          rows[blind].seq), out)
        self.assertIn("so those records do not show a turning engine, and the log does not say when the "
                      "engine stopped.", out)
        self.assertEqual(out.count("<- repeats the last rpm received (NO CAN follows)"), blind - live - 1)
        self.assertNotIn("stops with the engine turning", out)
        self.assertNotIn("with the engine stopped", out)
        self.assertNotIn("NO CAN with engine readings moving", out)
        # a drive that just ends is still a log that stops with the engine turning
        out, _ = self.tool("show", self.car())
        self.assertIn("The log stops with the engine turning", out)
        self.assertNotIn("repeats the last rpm", out)
        self.assertNotIn("NO CAN", out)
        self.assertNotIn("carry the same engine readings", out)
        # ... and a log that is nothing but frozen readings does not have a turning engine in it
        text = "\n".join(blackbox.summarise(rows[blind:]))
        self.assertIn("No record in this log shows the engine turning: where the rpm is above zero it is "
                      "not seen to move, with NO CAN showing", text)
        self.assertIn("  no record shows the engine turning: where the rpm is above zero it is not seen to move",
                      text)

    def test_no_can_with_a_live_rpm_is_a_turning_engine(self):
        # NO CAN is up when ANY of the engine computer's messages is missing. With only the target-AFR
        # broadcast gone the rpm message arrives all the same: the engine turns, and the log shows it.
        chip = self.make("nodash.bin", "clock:14:00:00", "drive:20", "nodash:300")
        rows = self.rows_of(chip)
        blind = [r for r in rows if "NO CAN" in r.alarms]
        self.assertGreater(len(blind), 140)
        self.assertGreater(len({r.cells["rpm"] for r in blind}), 5)          # the rpm moves under NO CAN
        stale = blackbox.stale_rows(rows)
        self.assertEqual([r.seq for r in rows if id(r) in stale], [])
        out, _ = self.tool("show", chip)
        self.assertIn("The log stops with the engine turning (#%d at %s, session 1)." % (rows[-1].seq, rows[-1].time),
                      out)
        self.assertIn("NO CAN with engine readings moving in %d record(s): the engine computer was talking there"
                      % len(blind), out)
        self.assertNotIn("does not move", out.replace("A reading that does not move in those", ""))
        self.assertNotIn("no record shows the engine turning", out)
        # the same car, and then the whole computer goes quiet: from there on the rpm does stand still
        both = self.rows_of(self.make("both.bin", "clock:14:00:00", "nodash:60", "lost:20"))
        stale = blackbox.stale_rows(both)
        frozen = [r for r in both if id(r) in stale]
        self.assertEqual(len({r.cells["rpm"] for r in frozen}), 1)
        self.assertEqual([r.seq for r in frozen], list(range(frozen[0].seq, both[-1].seq + 1)))
        last_live = both[both.index(frozen[0]) - 1]
        self.assertNotEqual(last_live.cells["rpm"], "0")
        text = "\n".join(blackbox.summarise(both))
        self.assertIn("The last record that shows the engine turning is #%d at %s, session 1. After it the rpm "
                      "does not move: %d record(s), to #%d at %s, repeat it to the digit, with NO CAN showing. " % (
                          last_live.seq, last_live.time, len(frozen), both[-1].seq, both[-1].time), text)

    def test_under_no_can_only_readings_that_all_stand_still_are_a_quiet_computer(self):
        # Under NO CAN an rpm is taken for the last one received only where EVERY engine reading repeats the
        # record written straight before it. The computer sends its messages together: while one reading
        # still moves they are arriving, and an rpm that holds beside it is an engine holding its speed.
        def log(*recs, step=1, clock=True, skip=()):
            lines = [blackbox.CSV_HEADER]
            for n, (rpm, oil, alarms) in enumerate(recs, 1):
                cells = dict.fromkeys(blackbox.CSV_HEADER.split(","), "0")
                cells.update(seq=str(n), session="1", time="10:00:%02d" % (n * step) if clock else "",
                             rpm=str(rpm), oil_psi=str(oil), inj_duty="30", pdm_event="", event_A="",
                             alarm_hex="0x0000000000", alarms=alarms)
                if n not in skip:
                    lines.append(",".join(cells[c] for c in blackbox.CSV_HEADER.split(",")))
            return blackbox.load_rows("\n".join(lines) + "\n")

        def stale(rows):
            marked = blackbox.stale_rows(rows)
            return [r.seq for r in rows if id(r) in marked]

        nc = "NO CAN"
        self.assertEqual(stale(log((3000, 50, nc), (3100, 51, nc), (3100, 52, nc), (3200, 53, nc))), [1])
        self.assertEqual(stale(log((3000, 50, ""), (3100, 51, nc), (3100, 51, nc), (3200, 53, nc))), [3])
        # the rpm holds for three records and the oil pressure moves: a live engine
        steady = log((3000, 50, ""), (3100, 51, nc), (3100, 52, nc), (3100, 53, nc), (3100, 54, nc))
        self.assertEqual(stale(steady), [])
        text = "\n".join(blackbox.summarise(steady))
        self.assertIn("The log stops with the engine turning (#5 at 10:00:05, session 1).", text)
        self.assertIn("NO CAN with engine readings moving in 4 record(s)", text)
        self.assertNotIn("silent engine computer", text)
        # The records before NO CAN comes up, when it comes up over readings that stand still, are repeats
        # too - those of the last 3 s before the alarm shows (it takes 3.5 s from the last message) ...
        self.assertEqual(stale(log((2900, 50, ""), (3000, 50, ""), (3000, 50, ""), (3000, 50, ""), (3000, 50, nc))),
                         [3, 4, 5])
        seven = [(3000, 50, "")] * 7 + [(3000, 50, nc)]
        self.assertEqual(stale(log(*seven)), [4, 5, 6, 7, 8])
        # ... by the clock, not by the count: at one record every 2 s that is two records, not four
        self.assertEqual(stale(log(*seven, step=2)), [6, 7, 8])
        text = "\n".join(blackbox.summarise(log((2900, 49, ""), *seven, step=2)))
        self.assertIn("The last record that shows the engine turning is #6 at 10:00:12, session 1. After it the rpm "
                      "does not move: 3 record(s), to #9 at 10:00:18, repeat it to the digit, with NO CAN showing "
                      "from #9 (the alarm takes 3 s to come up).", text)
        # ... and by the count where the log has no clock
        self.assertEqual(stale(log(*seven, clock=False)), [4, 5, 6, 7, 8])
        # ... and not when a reading has moved in the record that brings the alarm
        self.assertEqual(stale(log((3000, 50, ""), (3000, 50, ""), (3100, 50, nc), (3200, 50, nc))), [])
        self.assertEqual(stale(log((3000, 50, ""), (3000, 50, ""), (3000, 51, nc), (3000, 52, nc))), [])

    def test_a_record_after_a_hole_in_the_numbering_is_not_held_against_the_one_before_the_hole(self):
        # #3 is missing (its write failed). #4 carries NO CAN and another rpm than #2 - but #2 is not the
        # record written before it, so that proves nothing: #4 may repeat the lost #3 to the digit.
        lines = [blackbox.CSV_HEADER]
        for n, (rpm, alarms) in enumerate([(3000, ""), (3100, ""), (3200, ""), (3300, "NO CAN"), (3300, "NO CAN"),
                                           (3300, "NO CAN")], 1):
            cells = dict.fromkeys(blackbox.CSV_HEADER.split(","), "0")
            cells.update(seq=str(n), session="1", time="10:00:%02d" % n, rpm=str(rpm), oil_psi="50", inj_duty="30",
                         pdm_event="", event_A="", alarm_hex="0x0000000000", alarms=alarms)
            if n != 3:
                lines.append(",".join(cells[c] for c in blackbox.CSV_HEADER.split(",")))
        rows = blackbox.load_rows("\n".join(lines) + "\n")
        marked = blackbox.stale_rows(rows)
        self.assertEqual([r.seq for r in rows if id(r) in marked], [4, 5, 6])
        text = "\n".join(blackbox.summarise(rows))
        self.assertIn("The last record that shows the engine turning is #2 at 10:00:02, session 1. After it the log "
                      "cannot show a live rpm: 3 record(s), to #6 at 10:00:06, with NO CAN showing, and no record "
                      "straight before #4 to hold it against (a gap in the numbering). Under NO CAN the gauge may be "
                      "logging the last rpm it received, so those records do not show a turning engine, and the log "
                      "does not say when the engine stopped.", text)
        self.assertNotIn("NO CAN with engine readings moving", text)
        self.assertNotIn("repeat it to the digit", text)
        # the same from the gauge: the write of one record fails as the engine computer drops off the bus
        old = self.make("hole-old.bin", "clock:09:00:00", "alarm:30")
        chip = self.make("hole.bin", *(self.FMT + ["clock:13:00:00", "drive:10", "fail:1", "lost:8"]), image=old)
        rows = self.rows_of(chip)
        strays = blackbox.strays_among(rows)
        rows = [r for r in rows if all(r is not x for x in strays)]
        gap = next(b for a, b in zip(rows, rows[1:]) if b.seq != a.seq + 1)
        self.assertIn("NO CAN", gap.alarms + rows[rows.index(gap) + 1].alarms)
        marked = blackbox.stale_rows(rows)
        after = [r for r in rows if r.seq >= gap.seq and "NO CAN" in r.alarms]
        self.assertTrue(after)
        self.assertEqual([r.seq for r in after if id(r) not in marked], [])
        out, _ = self.tool("show", chip)
        self.assertNotIn("NO CAN with engine readings moving", out)

    def test_a_stopped_engine_is_not_marked_as_a_repeat(self):
        def log(*recs):
            lines = [blackbox.CSV_HEADER]
            for n, (rpm, oil, alarms) in enumerate(recs, 1):
                cells = dict.fromkeys(blackbox.CSV_HEADER.split(","), "0")
                cells.update(seq=str(n), session="1", time="10:00:%02d" % n, rpm=str(rpm), oil_psi=str(oil),
                             inj_duty="30", pdm_event="", event_A="", alarm_hex="0x0000000000", alarms=alarms)
                lines.append(",".join(cells[c] for c in blackbox.CSV_HEADER.split(",")))
            return blackbox.load_rows("\n".join(lines) + "\n")

        nc = "NO CAN"
        # a stopped engine is not a turning one either way, and is not marked as a repeat in the table
        rows = log((900, 50, ""), (0, 0, ""), (0, 0, ""), (0, 0, nc), (0, 0, nc))
        text = "\n".join(blackbox.summarise(rows))
        self.assertIn("The engine last turns in #1 at 10:00:01, session 1.", text)
        self.assertNotIn("repeats the last rpm received", text)

    def csv_log(self, recs):
        """A log written by hand, as the gauge prints one: (seq, session, time, rpm, alarms) per record."""
        lines = [blackbox.CSV_HEADER]
        for seq, session, when, rpm, alarms in recs:
            cells = dict.fromkeys(blackbox.CSV_HEADER.split(","), "0")
            cells.update(seq=str(seq), session=str(session), time=when, rpm=str(rpm), oil_psi="50", inj_duty="30",
                         pdm_event="", event_A="", alarm_hex="0x0000000000", alarms=alarms)
            lines.append(",".join(cells[c] for c in blackbox.CSV_HEADER.split(",")))
        return "\n".join(lines) + "\n"

    def test_a_log_without_an_engine_speed_is_not_said_to_show_a_stopped_engine(self):
        text = self.csv_log([(n, 1, "10:00:%02d" % n, 0, "NO CAN" if n > 6 else "") for n in range(1, 11)])
        header, *body = text.rstrip("\n").split("\n")
        at = header.split(",").index("rpm")
        without = "\n".join(",".join(c for i, c in enumerate(line.split(",")) if i != at)
                            for line in [header] + body) + "\n"
        blank = "\n".join([header] + [",".join("" if i == at else c for i, c in enumerate(line.split(",")))
                                      for line in body]) + "\n"
        for name, data in (("norpm.csv", without), ("blankrpm.csv", blank)):
            out, _ = self.tool("show", self.write(name, data.encode()))
            self.assertIn("This log has no readable engine speed (rpm), so nothing here can tell where the engine "
                          "last turned. Its last 10 record(s):", out, name)
            self.assertIn("  no readable engine speed (rpm) in these records", out, name)
            self.assertNotIn("never turned", out, name)
            self.assertNotIn("does not turn anywhere", out, name)

    def test_a_picked_session_is_read_as_it_is_in_the_whole_log(self):
        # One session number can name two power-ups: it wraps at 255. Picking that number out must not
        # glue the second onto the first - its first record has no record before it to be held against,
        # in the whole log or in the pick.
        recs = [(n, 5, "10:00:%02d" % n, 3000 + n, "") for n in range(1, 6)]
        for n, session in enumerate(list(range(6, 256)) + list(range(0, 5)), 6):
            recs.append((n, session, "10:%02d:%02d" % (1 + n // 60, n % 60), 0, ""))
        recs += [(260 + n, 5, "11:30:%02d" % n, 3100 + 7 * n, "NO CAN") for n in range(1, 6)]
        log = self.write("wrap255.csv", self.csv_log(recs).encode())

        def second(out):
            lines = out.split("\n")
            at = next(i for i, line in enumerate(lines) if line.startswith("Session 5: 5 records, #261 to #265"))
            return lines[at:at + 2]

        whole, _ = self.tool("show", log)
        picked, _ = self.tool("show", log, "--session", "5")
        self.assertEqual(second(picked), second(whole))
        self.assertIn("NO CAN with engine readings moving in 4 record(s)", second(whole)[1])
        self.assertIn("The records of session 5 stop with the engine turning (#265 at 11:30:05, session 5).", picked)

    def test_a_record_under_no_can_with_nothing_before_it_is_not_said_to_stand_still_or_to_show_a_stop(self):
        out, _ = self.tool("show", self.write("one.csv", self.csv_log([(1, 1, "10:00:01", 3000, "NO CAN")]).encode()))
        self.assertIn("No record in this log shows the engine turning: where the rpm is above zero it is not seen "
                      "to move, with NO CAN showing - that is the last rpm the gauge received, as far as the log "
                      "can tell, not a turning engine.", out)
        self.assertIn("  no record shows the engine turning: where the rpm is above zero it is not seen to move",
                      out)
        self.assertNotIn("does not move", out)
        # A later power-up whose one record holds such an rpm: the log does not show a stopped engine there.
        later = self.csv_log([(n, 1, "10:00:%02d" % n, 3000 + n, "") for n in range(1, 6)]
                             + [(6, 2, "11:00:00", 2800, "NO CAN")])
        out, _ = self.tool("show", self.write("later.csv", later.encode()))
        self.assertIn("The engine last turns in #5 at 10:00:05, session 1.", out)
        self.assertIn("  ... then 1 more record(s): 1 in 1 later session(s).", out)
        self.assertNotIn("engine stopped", out)
        # ... and where the later power-up reads 0 rpm, it does
        later = self.csv_log([(n, 1, "10:00:%02d" % n, 3000 + n, "") for n in range(1, 6)]
                             + [(6, 2, "11:00:00", 0, "NO CAN")])
        out, _ = self.tool("show", self.write("later0.csv", later.encode()))
        self.assertIn("  ... then 1 more record(s) with the engine stopped: 1 in 1 later session(s) - power-ups "
                      "with an alarm showing and the engine stopped, such as one to take a dump.", out)

    def test_an_old_record_beside_the_first_record_of_a_power_up_does_not_take_it_along(self):
        # The write of the second record of a power-up fails, on a chip that has been formatted. The old
        # record left in its slot carries the session number of the power-up before: it and that power-up's
        # last record make a pair that points at the good first record between them, while the good records
        # on either side of the old one point at it. Seconds apart and in step with the numbering, the good
        # ones belong together - only the old record goes, and the note names it with those two.
        old = self.make("f6-old.bin", "clock:14:00:00", "alarm:60")
        one = self.make("f6-one.bin", *(self.FMT + ["clock:13:00:00", "alarm:8"]), image=old)
        two = self.make("f6-two.bin", "clock:13:30:00", "alarm:2", "fail:2", "alarm:6", image=one)
        rows = self.rows_of(two)
        self.assertEqual([(r.seq, r.session, r.time) for r in rows[7:11]],
                         [(8, 1, "13:00:08"), (9, 2, "13:30:01"), (10, 1, "14:00:10"), (11, 2, "13:30:03")])
        self.assertEqual([r.seq for r in blackbox.strays_among(rows)], [10])
        out, _ = self.tool("show", two)
        self.assertIn("15 records, #1 to #16, in 2 session(s) - and 1 more that does not fit in it", out)
        self.assertIn("NOTE: record #10 (session 1, 14:00:10) does not fit where it stands: #9 before "
                      "it and #11 after it are from one power-up (session 2, 13:30:01 and 13:30:03), and it does "
                      "not come between them.", out)
        self.assertNotIn("NOTE: record #9", out)
        self.assertIn("Session 2: 7 records, #9 to #16, 13:30:01 to ", out)

        def report(recs):
            rows = blackbox.load_rows(self.csv_log([r + (0, "") for r in recs]))
            seq = lambda i: None if i is None else rows[i].seq
            return [(rows[k].seq, seq(a), seq(c), kind) for k, a, c, kind in blackbox.stray_report(rows)]

        # the mirror image: the old record carries the session number of the power-up that follows
        self.assertEqual(report([(7, 1, "13:00:07"), (8, 1, "13:00:08"), (9, 2, "10:00:04"), (10, 1, "13:00:10"),
                                 (11, 2, "13:30:01"), (12, 2, "13:30:02")]), [(9, 8, 10, "between")])
        # An old record where one power-up ends and the next begins, with nothing pointing at it: leaving it
        # out is the one way to let every record follow the one before it (a session number never goes back).
        edge = [(7, 1, "13:00:07"), (8, 1, "13:00:08"), (9, 2, "13:30:01"), (10, 1, "14:00:10"),
                (11, 3, "15:00:01"), (12, 3, "15:00:02")]
        self.assertEqual(report(edge), [(10, 9, 11, "fit")])
        out, _ = self.tool("show", self.write("edge.csv", self.csv_log([r + (0, "") for r in edge]).encode()))
        self.assertIn("5 records, #7 to #12, in 3 session(s) - and 1 more that does not fit in it (see the NOTE)", out)
        self.assertIn("NOTE: record #10 (session 1, 14:00:10) does not fit where it stands: from one "
                      "record to the next a session number stays or goes up by one (by two where a power-up "
                      "left no record), within one power-up the clock "
                      "is set or it is not, and the gauge writes one record a second at most. By that it does not "
                      "go between #9 (session 2, 13:30:01) and #11 (session 3, 15:00:01), which fit together "
                      "without it. It is most likely an older log's record of the same number, still in its slot "
                      "because the write of the real #10 failed. It is left out of what follows. Its row:", out)
        # With no clock nothing tells the good record from the old one: the tool says so, and names both.
        blind = [(7, 1, ""), (8, 1, ""), (9, 2, ""), (10, 1, ""), (11, 2, ""), (12, 2, "")]
        self.assertEqual(report(blind), [(9, 8, 11, "doubt"), (10, 8, 11, "doubt")])
        out, _ = self.tool("show", self.write("blind.csv", self.csv_log([r + (0, "") for r in blind]).encode()))
        self.assertIn("4 records, #7 to #12, in 2 session(s) - and 2 more that may not belong to it (see the NOTE)",
                      out)
        self.assertIn("NOTE: records #9 (session 2) and #10 (session 1) do not all fit where they stand, between #8 "
                      "(session 1) and #11 (session 2), and the log does not show which of them is out of place. "
                      "At least one is most likely an older log's record of the same number, still in its slot "
                      "because a write failed. They are left out of what follows. Their rows:", out)
        self.assertNotIn("does not fit", out)

    def test_the_engine_computer_comes_back(self):
        # The computer drops off the bus with the engine turning and is back ten seconds later, engine
        # stopped. The readings after that are live again - and the tools say so, not "from there on".
        chip = self.make("back.bin", "clock:14:00:00", "drive:20", "lost:10", "idle:40")
        rows = self.rows_of(chip)
        frozen = [r for r in rows if id(r) in blackbox.stale_rows(rows)]
        back = rows[rows.index(frozen[-1]) + 1]
        live = rows[rows.index(frozen[0]) - 1]
        self.assertEqual((back.cells["rpm"], back.alarms), ("0", []))
        self.assertGreater(len(rows) - rows.index(back), 5)
        out, _ = self.tool("show", chip)
        self.assertIn("The last record that shows the engine turning is #%d at %s, session 1." % (live.seq, live.time),
                      out)
        self.assertIn("%d record(s), to #%d at %s, repeat it to the digit" % (len(frozen), frozen[-1].seq,
                                                                           frozen[-1].time), out)
        self.assertIn("so those records do not show a turning engine. In #%d at %s the rpm is live again and "
                      "reads 0: the engine stopped somewhere in between, and the log does not say when." % (
                          back.seq, back.time), out)
        self.assertNotIn("and the log does not say when the engine stopped", out)

    def test_a_power_up_that_ends_in_repeats_may_have_lost_the_engine_computer(self):
        # The computer goes quiet and the power goes 2 s later: NO CAN never came up, and the last records
        # repeat one another to the digit. The tools say what is sure and what is not.
        chip = self.make("end.bin", "clock:14:00:00", "drive:60", "lost:2")
        rows = self.rows_of(chip)
        self.assertEqual(blackbox._ecu(rows[-1]), blackbox._ecu(rows[-2]))
        self.assertNotEqual(blackbox._ecu(rows[-2]), blackbox._ecu(rows[-3]))
        self.assertFalse(any("NO CAN" in r.alarms for r in rows))
        self.assertEqual(blackbox.end_repeats(rows), 1)
        out, _ = self.tool("show", chip)
        self.assertIn("The log stops with the engine turning (#%d at %s, session 1). But the last 2 records of "
                      "that power-up, from #%d at %s, carry the same engine readings to the digit" % (
                          rows[-1].seq, rows[-1].time, rows[-2].seq, rows[-2].time), out)
        self.assertIn("The last record sure to show live readings is #%d." % rows[-2].seq, out)
        # ... the same when the gauge is powered again afterwards to take the dump
        later = self.make("end2.bin", "clock:16:00:00", "bench:8", image=chip)
        out, _ = self.tool("show", later)
        self.assertIn("The engine last turns in #%d at %s, session 1. But the last 2 records of that power-up"
                      % (rows[-1].seq, rows[-1].time), out)
        # five or more records that agree are no quiet computer (NO CAN would be up): nothing is said
        self.assertEqual(blackbox.end_repeats(rows + [rows[-1]] * 4), 0)
        self.assertEqual(blackbox.end_repeats(rows[:-1]), 0)

    def test_a_picked_session_is_not_called_the_log(self):
        a = self.make("s1.bin", "clock:08:12:00", "drive:60")
        b = self.make("s2.bin", "clock:09:40:10", "drive:60", image=a)
        c = self.make("s3.bin", "clock:16:45:00", "bench:14", image=b)
        out, _ = self.tool("show", c, "--session", "1")
        self.assertIn("The records of session 1 stop with the engine turning (#30 at 08:12:59, session 1).", out)
        self.assertNotIn("The log stops", out)
        out, _ = self.tool("show", c, "--session", "3")
        self.assertIn("The engine does not turn anywhere in session 3.", out)
        self.assertNotIn("in this log", out)
        out, _ = self.tool("show", c)
        self.assertIn("The engine last turns in #60 at 09:41:09, session 2.", out)

    def test_decode_does_not_write_the_leftovers_over_the_log_it_has_just_written(self):
        old = self.make("old.bin", "clock:10:00:00", "alarm:30")
        chip = self.make("IMG.bin", *self.FMT, "clock:12:00:00", "alarm:6", image=old)
        for extra in (["--leftovers", self.path("IMG.csv")], ["-o", self.path("one.csv"), "--leftovers",
                                                             self.path("sub", "..", "one.csv")]):
            out, err = self.tool("decode", chip, *extra, expect=1)
            self.assertIn("--leftovers names the file the log itself goes to", err)
            self.assertFalse(os.path.exists(self.path("IMG.csv")) or os.path.exists(self.path("one.csv")))
        out, err = self.tool("decode", chip, "-o", chip, expect=1)
        self.assertIn("-o names the chip image itself", err)
        out, err = self.tool("decode", chip, "--leftovers", chip, expect=1)
        self.assertIn("--leftovers names the chip image itself", err)
        self.assertEqual(read(chip), read(self.path("IMG.bin")))
        out, _ = self.tool("decode", chip, "--leftovers", self.path("old.csv"))
        self.assertIn("Wrote 6 record(s)", out)
        self.assertIn("leftover record(s) to", out)

    def test_show_says_when_a_chip_image_dump_did_not_come_through(self):
        capture = self.dump(self.car())
        raw = capture.index(b"#BBX RAW BEGIN")
        out, _ = self.tool("show", self.write("cut.txt", capture[:raw + 40000]))
        self.assertIn("chip image: none came through (dump 1: ", out)
        self.assertIn("The image is the only place a record written as the power went can be read from", out)
        out, _ = self.tool("show", self.write("log.txt", capture[:capture.index(b"raw: the whole chip")]))
        self.assertNotIn("chip image", out)                 # no image was asked for: nothing to say
        out, _ = self.tool("show", self.write("whole.txt", capture))
        self.assertIn("chip image: " + blackbox.IMAGE_HOW["verified"], out)

    def test_show_session_does_not_count_what_it_left_out_as_gaps(self):
        # One number, two power-ups: it wraps after 255. Clock unset, so only the numbers speak.
        line = blackbox.Image(read(self.car())).csv().splitlines()
        sessions = [1, 1] + list(range(2, 256)) + [0] + [1, 1]
        body = []
        for n, session in enumerate(sessions, 1):
            cells = line[1].split(",")
            cells[0], cells[1], cells[2] = str(n), str(session), ""
            body.append(",".join(cells))
        path = self.write("wrapped.csv", ("\n".join([line[0]] + body) + "\n").encode())
        out, _ = self.tool("show", path, "--session", "1")
        self.assertIn("4 records, #1 to #259, in 2 session(s)", out)
        self.assertNotIn("gap", out)
        out, _ = self.tool("show", path)
        self.assertIn("259 records, #1 to #259, in 257 session(s)", out)
        self.assertNotIn("gap", out)
        _, err = self.tool("show", path, "--session", "300", expect=1)
        self.assertIn("no session 300 in this log", err)
        # a real hole inside a session that is shown is still a gap
        path = self.write("hole.csv", ("\n".join([line[0]] + body[:-2] + body[-1:]) + "\n").encode())
        out, _ = self.tool("show", path, "--session", "0")
        self.assertNotIn("gap", out)
        body[1] = body[1].replace("2,1,", "2,7,", 1)        # (not a stray: nothing proves where it belongs)
        path = self.write("hole.csv", ("\n".join([line[0], body[0]] + body[2:]) + "\n").encode())
        out, _ = self.tool("show", path, "--session", "1")
        self.assertIn("3 records, #1 to #259, in 2 session(s)", out)
        self.assertNotIn("gap", out)                        # #2 is missing between two sessions, not inside one
        rows = [line[0]] + [",".join([str(n), "4", ""] + line[1].split(",")[3:]) for n in (1, 2, 4, 5)]
        out, _ = self.tool("show", self.write("hole.csv", ("\n".join(rows) + "\n").encode()), "--session", "4")
        self.assertIn("4 records, #1 to #5, in 1 session(s) - with 1 gap(s) in the numbering", out)

    def test_parse_does_not_write_over_a_file_that_holds_something_else(self):
        cap = self.write("cap.txt", self.dump(self.car()))
        self.tool("parse", cap)
        kept_csv, kept_bin = read(self.path("cap.csv")), read(self.path("cap.bin"))
        self.tool("parse", cap)                             # the same again: fine
        with open(self.path("cap.csv"), "ab") as f:
            f.write(b"my notes\n")
        mine = read(self.path("cap.csv"))
        os.remove(self.path("cap.bin"))
        _, err = self.tool("parse", cap, expect=1)
        self.assertIn("cap.csv is already there and holds something else", err)
        self.assertEqual(read(self.path("cap.csv")), mine)
        self.assertFalse(os.path.exists(self.path("cap.bin")))      # nothing at all was written
        self.tool("parse", cap, "-o", self.path("elsewhere"))
        self.assertEqual(read(self.path("elsewhere", "cap.csv")), kept_csv)
        self.assertEqual(read(self.path("elsewhere", "cap.bin")), kept_bin)

    def test_two_captures_in_one_file_keep_their_own_lines(self):
        monday = self.make("mon.bin", "clock:12:00:00", "alarm:22")
        saturday = self.make("sat.bin", "clock:15:00:00", "drive:60", "alarm:10", image=monday)

        def host(day, gauge, device, gap):
            return ("#HOST tool=test version=0\n#HOST grabbed=2026-12-%sT12:01:00+00:00 transport=serial\n"
                    "#HOST gauge_clock=%s host_clock=%s gauge_minus_host_s=%d\n"
                    % (day, gauge, device, gap)).encode()
        a = host("21", "12:00:40", "12:01:00", -20) + self.dump(monday, "clock:12:00:40")
        b = host("26", "15:02:10", "15:05:00", -170) + self.dump(saturday, "clock:15:02:10")
        out, _ = self.tool("show", self.write("both.txt", a + b))
        self.assertIn("captured 2026-12-26T12:01:00+00:00", out)
        self.assertIn("gauge clock 15:02:10, the device that took the capture 15:05:00: the gauge is "
                      "2 min 50 s behind", out)
        self.assertNotIn("2026-12-21", out)
        self.assertNotIn("NOTE", out)
        # the newer grab failed: Monday's log, with Monday's lines - and the tool says it is not the last
        text = b.decode("latin-1")
        hurt = bytearray(b)
        hurt[text.index(",", text.index("#BBX CSV BEGIN") + 400) + 1] ^= 0x01
        out, _ = self.tool("show", self.write("both.txt", a + bytes(hurt)[:text.index("#BBX RAW BEGIN") + 30000]))
        self.assertIn("captured 2026-12-21T12:01:00+00:00", out)
        self.assertIn("gauge clock 12:00:40, the device that took the capture 12:01:00: the gauge is "
                      "20 s behind", out)
        self.assertNotIn("2026-12-26", out)
        self.assertIn("NOTE: the last log dump in this file did not come through", out)
        self.assertIn("NOTE: the last chip image dump in this file did not come through", out)
        self.assertIn("22 records, #1 to #22, in 1 session(s)", out)
        # a terminal's log with no host lines at all: the status line used is the one above the dump
        parser = blackbox.parse_capture(self.dump(monday, "clock:12:00:40") + self.dump(saturday, "clock:15:02:10"))
        parser.facts_of(parser.csv_blocks[0])
        self.assertTrue(parser.info["rtc"].startswith("12:00:4"))
        parser.facts_of(parser.best_csv())
        self.assertTrue(parser.info["rtc"].startswith("15:02:1"))

    def test_one_power_up_through_the_night_is_one_session(self):
        # The gauge cannot set its clock: a step back in the time of day is the next day.
        night = self.make("night.bin", "clock:23:00:00", "alarm:6", "idle:46800", "alarm:6")
        out, _ = self.tool("show", night)
        self.assertRegex(out, r"\d+ records, #1 to #\d+, in 1 session\(s\)\n")
        self.assertRegex(out, r"Session 1: \d+ records, #1 to #\d+, 23:00:01 to 12:00:\d\d \(13 h 00 min\)")
        self.assertNotIn("does not fit", out)

    def test_a_record_left_in_place_by_a_failed_write_is_named(self):
        # After a format every log starts again at slot 0 with #1. The write of #6 fails
        # on the bus: its slot keeps the old log's #6, and the gauge's own dump prints it.
        old = self.make("old.bin", "clock:10:00:00", "alarm:30")
        new = self.make("new.bin", *(self.FMT + ["clock:16:00:00", "alarm:5", "fail:2", "alarm:5"]), image=old)
        img = blackbox.Image(read(new))
        self.assertEqual([r.seq for r in img.history], list(range(1, 11)))
        self.assertEqual([r.secs // 3600 for r in img.history], [16] * 5 + [10] + [16] * 4)
        out, _ = self.tool("show", new)
        self.assertIn("9 records, #1 to #10, in 1 session(s) - and 1 more that does not fit in it "
                      "(see the NOTE)", out)
        self.assertIn("NOTE: record #6 (session 1, 10:00:06) does not fit where it stands: #5 "
                      "before it and #7 after it are from one power-up (session 1, 16:00:05 and 16:00:07)", out)
        self.assertIn("\n  " + img.history[5].csv() + "\n", out)
        self.assertIn("Session 1: 9 records, #1 to #10, 16:00:01 to 16:00:10 (9 s)", out)
        self.assertNotIn("gap", out)
        # the files keep it - they are the gauge's words - and so does the gauge's own dump
        self.tool("decode", new, "-o", self.path("new.csv"))
        self.assertEqual(read(self.path("new.csv")).decode(), img.csv())
        self.assertEqual(img.csv(), img.csv(strict=True))
        capture = self.dump(new)
        self.assertEqual(firmware_csv(capture), img.csv())
        out, _ = self.tool("show", self.write("new.txt", capture))
        self.assertIn("NOTE: record #6 (session 1, 10:00:06) does not fit where it stands", out)
        # healthy logs have none: two outings, a full ring, no clock, a night
        for steps in (None, ["clock:09:00:00", "alarm:3300"], ["clock:unset", "drive:60", "alarm:10"],
                      ["clock:23:59:50", "alarm:30"]):
            image = self.car() if steps is None else self.make("ok.bin", *steps)
            self.assertEqual(blackbox.strays_among(self.rows_of(image)), [])

    def test_two_records_left_in_place_do_not_take_a_good_one_with_them(self):
        # Two writes fail in a row, and the old records left in their slots carry this log's session
        # number and times of day right beside the new ones: old #13 has the very second of #11. Read
        # one way, #13 and #14 are the old ones; read the other, #11 and #12 are - #10, #13, #14, #15
        # follow one another just as well. The clocks of the two logs agree to the second, so nothing
        # in the log tells the readings apart: the four are named as a doubt, and none "for certain".
        old = self.make("old8.bin", "clock:10:00:08", "alarm:30")
        new = self.make("new8.bin", *(self.FMT + ["clock:10:00:00", "drive:24", "fail:5", "alarm:5"]), image=old)
        rows = self.rows_of(new)
        self.assertEqual([(r.seq, r.time) for r in rows[9:15]], [
            (10, "10:00:19"), (11, "10:00:21"), (12, "10:00:23"), (13, "10:00:21"), (14, "10:00:22"), (15, "10:00:27")])
        self.assertEqual([(rows[k].seq, kind) for k, _a, _c, kind in blackbox.stray_report(rows)],
                         [(11, "doubt"), (12, "doubt"), (13, "doubt"), (14, "doubt")])
        out, _ = self.tool("show", new)
        self.assertIn("13 records, #1 to #17, in 1 session(s) - and 4 more that may not belong to it", out)
        self.assertIn("NOTE: records #11 (session 1, 10:00:21), #12 (session 1, 10:00:23), #13 (session 1, 10:00:21) "
                      "and #14 (session 1, 10:00:22) do not all fit where they stand, between #10 (session 1, "
                      "10:00:19) and #15 (session 1, 10:00:27), and the log does not show which of them is out "
                      "of place.", out)
        self.assertNotIn("does not fit", out)

        # the same in small. What a record is named with are the nearest records that are not strays.
        def strays(*times):
            lines = [blackbox.CSV_HEADER]
            for n, secs in enumerate(times, 1):
                cells = dict.fromkeys(blackbox.CSV_HEADER.split(","), "0")
                cells.update(seq=str(n), session="1", time="10:%02d:%02d" % (secs // 60, secs % 60), pdm_event="",
                             event_A="", alarm_hex="0x0000000000", alarms="")
                lines.append(",".join(cells[c] for c in blackbox.CSV_HEADER.split(",")))
            rows = blackbox.load_rows("\n".join(lines) + "\n")
            return [(rows[k].seq, kind) for k, _a, _c, kind in blackbox.stray_report(rows)]

        self.assertEqual(strays(10, 12, 14, 16, 18, 20), [])
        self.assertEqual(strays(10, 12, 3000, 16, 18, 20), [(3, "between")])                  # one left behind
        self.assertEqual(strays(10, 12, 3000, 3001, 18, 20), [(3, "between"), (4, "between")])    # two, later times
        self.assertEqual(strays(3010, 3012, 5, 6, 3018, 3020), [(3, "between"), (4, "between")])  # two, earlier times
        self.assertEqual(strays(10, 10, 11, 12, 13, 14), [])                  # a tick that ran late is no stray
        # A clock half a minute from its neighbours' proves nothing: then the older log's clock ran close
        # to this one's, and its record could as well be one of the two that this one is held against.
        self.assertEqual(strays(10, 12, 40, 16, 18, 20), [(3, "maybe")])
        self.assertEqual(strays(10, 12, 40, 41, 18, 20), [(3, "maybe"), (4, "maybe")])
        # where an old record fits between its neighbours to the second, nothing can tell it from a new one
        self.assertEqual(strays(16, 18, 19, 20, 21, 22), [])
        # ... and two right beside the good ones, in a longer log: the same doubt as above
        self.assertEqual(strays(8, 10, 12, 14, 16, 18, 16, 17, 21, 22, 24, 26),
                         [(5, "doubt"), (6, "doubt"), (7, "doubt"), (8, "doubt")])

    def log_of(self, *recs):
        """A log written by hand: (seq, session, time) per record."""
        return blackbox.load_rows(self.csv_log([(seq, session, when, 0, "") for seq, session, when in recs]))

    def named(self, rows):
        return [(rows[k].seq, kind) for k, _a, _c, kind in blackbox.stray_report(rows)]

    def test_old_records_are_told_from_good_ones_by_what_keeps_step_not_by_how_many_there_are(self):
        # A power-up writes its first record (#6); the next two writes fail, and the old log's #7 and #8
        # left there carry the session number of the power-up before. With #5 they make a pair that
        # points at the good #6. One record against two: counting would throw out the good one. But #6
        # keeps step with #9 - three numbers and 6 s on - which an old record does only by chance.
        rows = self.log_of((3, 108, "12:07:41"), (4, 108, "12:07:42"), (5, 108, "12:08:17"), (6, 109, "10:29:25"),
                           (7, 108, "22:09:09"), (8, 108, "22:09:10"), (9, 109, "10:29:31"), (10, 109, "10:29:32"),
                           (11, 109, "10:29:34"), (12, 109, "10:29:35"))
        self.assertEqual(self.named(rows), [(7, "between"), (8, "between")])
        # the next good record comes 39 s on, not seconds: nothing keeps step, and the log does not say
        rows = self.log_of((1, 44, "16:57:07"), (2, 44, "16:57:09"), (3, 45, "16:34:31"), (4, 44, "21:09:51"),
                           (5, 44, "21:09:53"), (6, 45, "16:35:10"), (7, 45, "16:35:11"), (8, 45, "16:35:13"),
                           (9, 45, "16:35:14"))
        self.assertEqual(self.named(rows), [(3, "doubt"), (4, "doubt"), (5, "doubt")])
        # ... nor does it without a clock
        rows = self.log_of(*[(n, ses, "") for n, ses in enumerate((7, 7, 7, 8, 7, 7, 8, 8, 8, 8), 1)])
        self.assertEqual(self.named(rows), [(4, "doubt"), (5, "doubt"), (6, "doubt")])
        # keeping step means seconds: the old #17 and #18 stand between two records 25 s apart, which
        # do not. Their clock does not run on from #16 - no fault, on a clock without a date. They are
        # named, and not for certain.
        rows = self.log_of((12, 204, "17:37:01"), (13, 204, "17:37:03"), (14, 204, "17:37:05"), (15, 205, "17:34:02"),
                           (16, 205, "17:34:04"), (17, 205, "17:27:47"), (18, 205, "17:27:49"), (19, 205, "17:34:29"),
                           (20, 205, "17:34:30"), (21, 205, "17:34:32"), (22, 205, "17:35:07"))
        self.assertEqual(self.named(rows), [(17, "maybe"), (18, "maybe")])

    def test_where_the_log_ends_there_is_nothing_to_hold_a_record_against(self):
        # The last write of all fails: the old #7 left there has the session number of the power-up
        # before, and with #5 it points at the good #6 - the first record of the last power-up. No
        # record follows to show which of the two is the old one. Both are named, as a doubt.
        recs = [(3, 78, "16:54:35"), (4, 78, "16:54:37"), (5, 78, "16:54:39"), (6, 79, "02:59:19"), (7, 78, "02:17:04")]
        rows = self.log_of(*recs)
        self.assertEqual([(rows[k].seq, a, c, kind) for k, a, c, kind in blackbox.stray_report(rows)],
                         [(6, 2, None, "doubt"), (7, 2, None, "doubt")])
        text = self.csv_log([(seq, session, when, 2400, "") for seq, session, when in recs])
        out, _ = self.tool("show", self.write("end.csv", text.encode()))
        self.assertIn("3 records, #3 to #5, in 1 session(s) - and 2 more that may not belong to it", out)
        self.assertIn("NOTE: records #6 (session 79, 02:59:19) and #7 (session 78, 02:17:04) do not all fit where "
                      "they stand, after #5 (session 78, 16:54:39), where the log ends, and the log does not show "
                      "which of them is out of place.", out)
        # ... and the closing words, which would say that the log stops at #5, say that it does not
        mind = ("Mind the NOTE: 2 records after #5, at the end of this log, are left out here. So the log does not "
                "end where this says: the gauge wrote, or tried to write, after #5.")
        lines = out.split("\n")
        self.assertIn(mind, lines)
        self.assertTrue(lines[lines.index(mind) + 1].startswith("The log stops with the engine turning (#5 at 16:54:39"),
                        lines[lines.index(mind) + 1])
        picked, _ = self.tool("show", self.path("end.csv"), "--session", "78")
        self.assertIn(mind, picked)
        self.assertIn("NOTE: records #6 (session 79, 02:59:19) and #7 (session 78, 02:17:04)", picked)
        self.assertIn("3 records, #3 to #5, in 1 session(s) - and 2 more that may not belong to it", picked)
        # with records after it, the log does say
        rows = self.log_of(*(recs + [(8, 80, "09:00:01"), (9, 80, "09:00:02")]))
        self.assertEqual(self.named(rows), [(7, "fit")])
        # ... and the same where the log begins
        rows = self.log_of((1, 4, ""), (2, 3, ""), (3, 4, ""), (4, 4, ""), (5, 4, ""), (6, 4, ""))
        self.assertEqual([(rows[k].seq, a, c, kind) for k, a, c, kind in blackbox.stray_report(rows)],
                         [(1, None, 2, "doubt"), (2, None, 2, "doubt")])

    def show_of(self, name, recs, rpm=2400):
        text = self.csv_log([(seq, session, when, rpm, "") for seq, session, when in recs])
        return self.tool("show", self.write(name, text.encode()))[0]

    RULES = ("from one record to the next a session number stays or goes up by one (by two where a power-up "
             "left no record), within one power-up the "
             "clock is set or it is not, and the gauge writes one record a second at most")
    OLD = "It is most likely an older log's record of the same number, still in its slot because the write of "

    def test_the_last_record_of_all_can_be_an_older_logs(self):
        # The write of the last record fails; the pointer after it is written. What the gauge then prints
        # as its last record is the old log's - after a crash, the one row that matters most. No record
        # follows to hold it against. But a session number never goes back: it cannot have been written
        # after #6, and #6 keeps step with five records before it.
        recs = [(n, 78, "16:54:%02d" % (30 + n)) for n in range(1, 7)] + [(7, 77, "02:17:04")]
        rows = self.log_of(*recs)
        self.assertEqual([(rows[k].seq, a, c, kind) for k, a, c, kind in blackbox.stray_report(rows)],
                         [(7, 5, None, "after")])
        out = self.show_of("last.csv", recs)
        self.assertIn("6 records, #1 to #6, in 1 session(s) - and 1 more that does not fit in it (see the NOTE)", out)
        self.assertIn("NOTE: record #7 (session 77, 02:17:04) does not fit after #6 (session 78, "
                      "16:54:36), the record before it, where the log ends: " + self.RULES + ". " + self.OLD +
                      "the real #7 failed. It is left out of what follows. Its row:", out)
        lines = out.split("\n")
        mind = ("Mind the NOTE: 1 record after #6, at the end of this log, is left out here. So the log does not "
                "end where this says: the gauge wrote, or tried to write, after #6.")
        self.assertIn(mind, lines)
        self.assertTrue(lines[lines.index(mind) + 1].startswith("The log stops with the engine turning (#6 at 16:54:36"))
        # the same with the old record's clock not set, where this log's is
        self.assertEqual(self.named(self.log_of(*(recs[:6] + [(7, 78, "")]))), [(7, "after")])
        # ... with three of them (the bus gone for three seconds), which keep step with one another
        three = recs[:6] + [(7, 9, "02:17:04"), (8, 9, "02:17:05"), (9, 9, "02:17:07")]
        self.assertEqual(self.named(self.log_of(*three)), [(7, "after"), (8, "after"), (9, "after")])
        # (after four records only, the four could as well be the old ones: nothing is left out, and the
        # two that cannot both be this log's are named)
        short = self.log_of(*(recs[:4] + [(5, 9, "02:17:04"), (6, 9, "02:17:05"), (7, 9, "02:17:07")]))
        self.assertEqual(self.named(short), [])
        self.assertEqual([(short[i].seq, short[j].seq) for i, j in blackbox.standing_faults(short)], [(4, 5)])
        # ... and where the log begins
        first = [(1, 9, "02:17:04")] + [(n, 3, "16:54:%02d" % (30 + n)) for n in range(2, 7)]
        self.assertEqual(self.named(self.log_of(*first)), [(1, "before")])
        self.assertIn("NOTE: record #1 (session 9, 02:17:04) does not fit before #2 (session 3, "
                      "16:54:32), the record after it, where the log begins: " + self.RULES + ".",
                      self.show_of("first.csv", first))
        # An old record that carries this power-up's number, or the next one, and a later time of day
        # fits: nothing can tell it from a record the gauge wrote.
        self.assertEqual(self.named(self.log_of(*(recs[:6] + [(7, 78, "19:10:00")]))), [])
        self.assertEqual(self.named(self.log_of(*(recs[:6] + [(7, 79, "02:17:04")]))), [])

    def test_a_session_number_that_cannot_follow_gives_an_old_record_away(self):
        # Where one power-up ends and the next begins no two records of one power-up stand around the
        # old one. Its session number still gives it away - here it is 9 between 5 and 6.
        day = [(1, 5, "08:00:01"), (2, 5, "08:00:02"), (3, 5, "08:00:04"), (4, 5, "08:00:05")]
        eve = [(6, 6, "09:30:00"), (7, 6, "09:30:01"), (8, 6, "09:30:03"), (9, 6, "09:30:04")]
        self.assertEqual(self.named(self.log_of(*(day + [(5, 9, "11:11:11")] + eve))), [(5, "fit")])
        # A power-up whose one record was never written still leaves its number behind (it is in the
        # pointer): 5, then 7 two records on, is no proof against either of them - the 2 between is.
        lost = day + [(5, 2, "11:11:11")] + [(n, 7, when) for n, _ses, when in eve]
        self.assertEqual(self.named(self.log_of(*lost)), [(5, "fit")])
        self.assertIn("NOTE: record #5 (session 2, 11:11:11) does not fit where it stands: " + self.RULES
                      + ". By that it does not go between #4 (session 5, 08:00:05) and #6 (session 7, 09:30:00), "
                      "which fit together without it. " + self.OLD + "the real #5 failed.", self.show_of("lost.csv", lost))
        # ... but 5, then 8 right after it, cannot be: one of the two is not this log's - and it is not
        # the one that keeps step with the three records before it
        longer = [(0, 5, "08:00:00")] + day
        self.assertEqual(self.named(self.log_of(*(longer + [(5, 9, "08:00:07"), (6, 9, "08:00:08")]))),
                         [(5, "after"), (6, "after")])
        # (8 two records after 5 can be - with a power-up that left no record. The second goes with
        # the first, and is not called out of place by itself.)
        self.assertEqual(self.named(self.log_of(*(longer + [(5, 8, "08:00:07"), (6, 8, "08:00:08")]))),
                         [(5, "after"), (6, "maybe")])
        # Two old records with a clock, in a log that has none - the gauge was flashed on the bench (which
        # sets its clock) and has no clock battery in the car. Within one power-up the clock is set or it
        # is not: a session number that fits does not save them.
        bare = [(n, 5, "") for n in range(1, 5)] + [(5, 5, "11:11:11"), (6, 5, "11:11:12")] + \
               [(n, 5, "") for n in range(7, 11)]
        self.assertEqual(self.named(self.log_of(*bare)), [(5, "between"), (6, "between")])
        self.assertIn("NOTE: record #5 (session 5, 11:11:11) does not fit where it stands: #4 before it "
                      "and #7 after it are from one power-up (session 5 and the clock not set), and it does not come "
                      "between them.", self.show_of("bare.csv", bare))
        # ... and where one power-up ends: counting records would throw out the good #24 (one against
        # two). The two keep step with each other, and stand or fall together.
        rows = self.log_of(*([(n, 20, "") for n in range(18, 22)] + [(22, 20, "11:07:40"), (23, 20, "11:07:42")] +
                             [(n, 22, "") for n in range(24, 28)]))
        self.assertEqual(self.named(rows), [(22, "fit"), (23, "fit")])

    def test_a_clock_that_runs_backwards_is_no_proof(self):
        # The records carry no date. A gauge left powered all day writes the next record of the same
        # power-up half a day later - "backwards" on a clock that only knows the time of day.
        long_day = [(1, 5, "08:00:01"), (2, 5, "08:00:02"), (3, 5, "08:00:04"), (4, 5, "21:30:05"),
                    (5, 5, "21:30:06"), (6, 5, "21:30:08"), (7, 5, "21:30:09")]
        self.assertEqual(self.named(self.log_of(*long_day)), [])
        self.assertNotIn("NOTE", self.show_of("day.csv", long_day))
        # With an old record right behind such a gap, only the old record goes: the gap is no fault,
        # and the records before it stay.
        night = [(1, 5, "18:00:01"), (2, 5, "08:00:02"), (3, 9, "11:11:11"), (4, 5, "08:00:05"),
                 (5, 5, "08:00:06"), (6, 5, "08:00:08"), (7, 5, "08:00:09")]
        self.assertEqual(self.named(self.log_of(*night)), [(3, "between")])
        out = self.show_of("night.csv", night)
        self.assertIn("6 records, #1 to #7, in 1 session(s) - and 1 more that does not fit in it (see the NOTE)", out)
        self.assertIn("NOTE: record #3 (session 9, 11:11:11) does not fit where it stands: #2 before it "
                      "and #4 after it are from one power-up (session 5, 08:00:02 and 08:00:05), and it does not "
                      "come between them.", out)
        # A gauge left powered for more than a day, and two records written by themselves in that time
        # (#12 and #13): on a clock without a date they do not come between #11 and #14, which are a
        # quarter of an hour apart - and a day. Nothing here is a fault. They are named, since an older
        # log's records would look the same, and nothing is said for certain.
        days = [(8, 217, "18:18:49"), (9, 217, "18:18:50"), (10, 217, "18:18:51"), (11, 217, "18:18:53"),
                (12, 217, "20:18:53"), (13, 217, "10:12:13"), (14, 217, "18:32:13"), (15, 217, "18:32:14"),
                (16, 217, "18:32:15")]
        self.assertEqual(self.named(self.log_of(*days)), [(12, "maybe"), (13, "maybe")])
        out = self.show_of("days.csv", days)
        self.assertNotIn("cannot", out)
        self.assertIn("NOTE: record #12 (session 217, 20:18:53), between #11 (session 217, 18:18:53) and #14 "
                      "(session 217, 18:32:13), may not be this log's - the log does not show it for certain "
                      "either way. It may be an older log's record of the same number, still in its slot because "
                      "a write failed. It is left out of what follows. Its row:", out)
        # An old record where the recording paused for seven minutes: its clock is against it, but the
        # two records it stands between do not keep step - no proof, so "may not".
        pause = [(1, 1, "10:00:00"), (2, 1, "10:00:01"), (3, 1, "10:00:03"), (4, 1, "03:00:00"),
                 (5, 1, "10:07:00"), (6, 1, "10:07:01"), (7, 1, "10:07:03")]
        self.assertEqual(self.named(self.log_of(*pause)), [(4, "maybe")])
        # The same old record between two that keep step is one for certain.
        run = [(n, 1, when) if n != 4 else (4, 1, "03:00:00") for n, _ses, when in
               [(n, 1, "10:00:%02d" % n) for n in range(1, 8)]]
        self.assertEqual(self.named(self.log_of(*run)), [(4, "between")])
        # An old record (#9) that happens to carry the next power-up's number, right before a pause of
        # fourteen hours in this log: read one way #9 is the old one, read the other #10 and #11 are.
        # A clock that runs backwards settles nothing, so all three are named as a doubt.
        both = [(6, 185, "10:59:32"), (7, 185, "11:00:07"), (8, 185, "13:00:07"), (9, 186, "20:21:22"),
                (10, 185, "03:23:27"), (11, 185, "03:30:07"), (12, 186, "21:18:38"), (13, 186, "21:18:39"),
                (14, 186, "21:18:41")]
        self.assertEqual(self.named(self.log_of(*both)), [(9, "doubt"), (10, "doubt"), (11, "doubt")])
        self.assertNotIn("cannot", self.show_of("both.csv", both))
        # Two logs written at the same time of day, with the same session numbers: #7 and #8 are the old
        # ones, and #7 keeps step with #4 by chance - six seconds and three numbers on. That pair points
        # at the good #5 and #6. Their clock is half a minute from their neighbours': no proof, no "cannot".
        chance = [(1, 1, "03:31:56"), (2, 1, "03:38:36"), (3, 1, "03:38:37"), (4, 1, "03:38:39"), (5, 1, "03:39:14"),
                  (6, 1, "03:39:15"), (7, 1, "03:38:45"), (8, 1, "03:45:25"), (9, 2, "06:46:06"), (10, 2, "06:46:07"),
                  (11, 2, "06:46:42")]
        self.assertEqual(self.named(self.log_of(*chance)), [(5, "maybe"), (6, "maybe")])
        out = self.show_of("chance.csv", chance)
        self.assertNotIn("cannot", out)
        self.assertIn("NOTE: record #5 (session 1, 03:39:14), between #4 (session 1, 03:38:39) and #7 (session 1, "
                      "03:38:45), may not be this log's - the log does not show it for certain either way.", out)

    def test_a_log_of_a_handful_has_nothing_to_hold_a_record_against(self):
        # Three records, the first with a session number the second cannot follow. Either the first is
        # an old one or the other two are: both are one stretch, neither is more than the other needs.
        # Nothing is left out - there would be nothing left to show - and the two that cannot both be
        # this log's are named as that.
        rows = self.log_of((1, 5, ""), (2, 9, ""), (3, 9, ""))
        self.assertEqual(self.named(rows), [])
        self.assertEqual(blackbox.standing_faults(rows), [(0, 1)])
        # two records: the same
        two = [(1, 5, ""), (2, 9, "")]
        self.assertEqual(self.named(self.log_of(*two)), [])
        self.assertEqual(blackbox.standing_faults(self.log_of(*two)), [(0, 1)])
        out = self.show_of("two.csv", two)
        self.assertIn("2 records, #1 to #2, in 2 session(s)", out.split("\n"))
        self.assertIn("NOTE: records #1 (session 5) and #2 (session 9) cannot both be this log's as they stand: "
                      + self.RULES + ". The log does not show which of them is out of place - most likely one is "
                      "an older log's record of the same number, still in its slot because a write failed, and so "
                      "may others near it be. Both are kept in what follows: read it with that in mind.",
                      out.split("\n"))
        self.assertIn("Mind the NOTE about #1 and #2, close to the end of this log: if the records after them are "
                      "an older log's as well, the log does not end where this says.", out.split("\n"))
        # a healthy log has no such pair
        self.assertEqual(blackbox.standing_faults(self.log_of((1, 5, ""), (2, 5, ""), (3, 6, ""))), [])

    def test_a_dump_that_shows_less_than_the_gauge_holds_is_said_so(self):
        # The ring has gone round and a write fails: the slot keeps a record a whole lap old, and the gauge's
        # own dump, which walks back from the newest record, ends there. Its status line still counts 2210.
        chip = self.make("lap.bin", "clock:10:00:00", "drive:4500", "alarm:20", "fail:2", "alarm:6")
        said = bench.sim("clock:11:00:00", "key:i", "pump:300", "key:l", "pump:9000", image=chip)[0]
        self.assertEqual(info(said)["records"], "2210")
        rows = firmware_csv(said).count("\n") - 1
        self.assertLess(rows, 10)
        cap = self.path("csv-only.txt")
        with open(cap, "wb") as f:
            f.write(said)
        want = ("The gauge holds 2210 records but its own dump reached only %d: the history is broken by a "
                "damaged record. A chip image would have the rest." % rows)
        self.assertIn(want, self.tool("show", cap)[0])
        self.assertIn(want, self.tool("parse", cap, "-o", self.path("out"))[0])
        # with the image in the capture the rest is read from it, and the line says so without sending for one
        both = self.path("both.txt")
        with open(both, "wb") as f:
            f.write(self.dump(chip, "clock:11:00:00"))
        out = self.tool("show", both)[0]
        self.assertIn("The gauge holds 2210 records but its own dump reached only %d: the history is broken by a "
                      "damaged record.\n" % rows, out)
        self.assertIn("From the chip image: ", out)
        self.assertNotIn("A chip image would have the rest", out)
        # a status line from after the dump proves nothing: the gauge may have recorded since
        after = said.replace(b"#BBX INFO", b"#BBX XNFO", 1) + [ln for ln in said.split(b"\n") if ln.startswith(b"#BBX INFO")][0] + b"\n"
        with open(cap, "wb") as f:
            f.write(after)
        self.assertNotIn("The gauge holds", self.tool("show", cap)[0])
        # and a healthy log gets no such line
        car = self.path("car.txt")
        with open(car, "wb") as f:
            f.write(self.dump(self.car()))
        self.assertNotIn("The gauge holds", self.tool("show", car)[0])

    def test_four_writes_that_fail_in_a_row_leave_the_good_records_alone(self):
        # One outage of the bus can cost four records in a row and no more (the eighth failed transfer
        # in a row gives the chip up, and a record is two transfers). The old log's #14 to #17, two good
        # records, then the next power-up, whose session number the old four carry: with it they make
        # pairs that point at the good #18 and #19. But those keep step with #13.
        recs = ([(n, 1, "14:20:%02d" % n) for n in range(8, 14)]
                + [(14, 2, "11:00:01"), (15, 2, "11:00:03"), (16, 2, "11:00:05"), (17, 2, "11:00:07")]
                + [(18, 1, "14:20:18"), (19, 1, "14:20:19")]
                + [(n, 2, "15:00:%02d" % (2 * (n - 20) + 1)) for n in range(20, 26)])
        self.assertEqual(self.named(self.log_of(*recs)),
                         [(14, "between"), (15, "between"), (16, "between"), (17, "between")])
        out = self.show_of("four.csv", recs).split("\n")
        self.assertIn("14 records, #8 to #25, in 2 session(s) - and 4 more that do not fit in it (see the NOTE)", out)
        # what is said is the likeliest reading, and says so
        self.assertIn("(Which record is the old one is the likeliest reading, not a proven one: it is the other way "
                      "round if five or more writes failed in a row there, or if writes failed in two places a few "
                      "records apart.)", out)
        # the same four where a power-up ends and the log goes on in the next one
        mid = ([(n, 1, "") for n in range(1, 9)] + [(n, 2, "") for n in range(9, 13)]
               + [(n, 1, "") for n in range(13, 20)])
        self.assertEqual(self.named(self.log_of(*mid)), [(n, "between") for n in range(9, 13)])

    def test_a_log_that_ends_in_old_records(self):
        # The last four writes fail. Nothing follows to hold the old records against, but a session
        # number does not go from 1 to 13 between two records.
        recs = [(n, 1, "14:20:%02d" % n) for n in range(6, 14)] + [
            (14, 13, "11:00:03"), (15, 13, "11:00:05"), (16, 13, "11:00:07"), (17, 13, "11:00:09")]
        for count in (1, 3, 4):
            self.assertEqual(self.named(self.log_of(*recs[:8 + count])), [(14 + n, "after") for n in range(count)])
        out = self.show_of("tail.csv", recs).split("\n")
        self.assertIn("8 records, #6 to #13, in 1 session(s) - and 4 more that do not fit in it (see the NOTE)", out)
        self.assertIn("Mind the NOTE: 4 records after #13, at the end of this log, are left out here. So the log "
                      "does not end where this says: the gauge wrote, or tried to write, after #13.", out)
        # Five are more than the rule sees across. Then nothing is left out, and the two records that
        # cannot both be this log's are named as that - with a word on where the log may end.
        five = recs + [(18, 13, "11:00:11")]
        rows = self.log_of(*five)
        self.assertEqual(self.named(rows), [])
        self.assertEqual([(rows[i].seq, rows[j].seq) for i, j in blackbox.standing_faults(rows)], [(13, 14)])
        out = self.show_of("tail5.csv", five).split("\n")
        self.assertIn("13 records, #6 to #18, in 2 session(s)", out)
        self.assertTrue(any(line.startswith("NOTE: records #13 (session 1, 14:20:13) and #14 (session 13, 11:00:03) "
                                            "cannot both be this log's as they stand: ") for line in out), out)
        self.assertIn("Mind the NOTE about #13 and #14, close to the end of this log: if the records after them "
                      "are an older log's as well, the log does not end where this says.", out)

    def test_a_power_up_that_left_no_record_uses_up_a_session_number(self):
        # Power goes between a record and its pointer. The next power-up starts again at that record's
        # number; its one write fails and the pointer write after it works. So session 4 has no record
        # anywhere, the slot still holds session 3's #46 - this log's own - and #47 is session 5's: a
        # session number two up between neighbours, and nothing out of place. The power-up after it
        # wrote six records, which keep step with one another:
        recs = [(n, 3, "14:20:%02d" % (n - 30)) for n in range(40, 47)]
        more = recs + [(n, 5, "08:00:%02d" % (n - 46)) for n in range(47, 53)]
        self.assertEqual(self.named(self.log_of(*more)), [])
        self.assertNotIn("NOTE", self.show_of("torn.csv", more))
        # With one record after it the log cannot show that: an older log's record looks the same, and
        # is far the likelier. It is named - not for certain.
        last = recs + [(47, 5, "08:00:01")]
        self.assertEqual(self.named(self.log_of(*last)), [(47, "maybe")])
        out = self.show_of("torn1.csv", last)
        self.assertIn("NOTE: record #47 (session 5, 08:00:01), after #46 (session 3, 14:20:16), where the log ends, "
                      "may not be this log's - the log does not show it for certain either way.", out)
        self.assertNotIn("does not fit", out)
        # three up is no power-up's doing
        self.assertEqual(self.named(self.log_of(*(recs + [(47, 6, "08:00:01")]))), [(47, "after")])

    def test_a_time_cell_that_is_no_time_proves_nothing(self):
        # 9:59:59 for 09:59:59, spaces around it (a spreadsheet's doing): read as the time it is
        rows = self.log_of((1, 3, "9:59:58"), (2, 3, " 9:59:59"), (3, 3, "10:00:01 "), (4, 3, "10:00:02"))
        self.assertEqual([r.secs for r in rows], [35998, 35999, 36001, 36002])
        self.assertEqual(self.named(rows), [])
        # What is neither a time nor empty is not "the clock was not set": nothing is made of it.
        odd = [(1, 3, "10:00:01"), (2, 3, "10:00:02 AM"), (3, 3, "noon"), (4, 3, "10:00:05"), (5, 3, "25:00:00"),
               (6, 3, "10:00:08")]
        rows = self.log_of(*odd)
        self.assertEqual([(r.secs, r.odd_time) for r in rows], [(36001, False), (None, True), (None, True),
                                                               (36005, False), (None, True), (36008, False)])
        self.assertEqual(self.named(rows), [])
        self.assertEqual(blackbox.standing_faults(rows), [])
        self.assertNotIn("NOTE", self.show_of("odd.csv", odd))
        # An empty cell is: and within one power-up the clock is set or it is not.
        rows = self.log_of((1, 3, "10:00:01"), (2, 3, "10:00:02"), (3, 3, ""), (4, 3, "10:00:05"), (5, 3, "10:00:06"),
                           (6, 3, "10:00:08"), (7, 3, "10:00:09"))
        self.assertEqual(self.named(rows), [(3, "between")])

    def test_a_record_with_no_clock_among_holes_in_the_numbering(self):
        # (a traceback once: the clock of a record that has none was subtracted)
        recs = [(n, 5, "10:00:%02d" % n) for n in range(1, 6)] + [(6, 9, "19:26:40"), (7, 5, "10:00:07"), (200, 133, ""),
                                                                 (400, 5, "10:08:27"), (401, 5, "10:08:28"),
                                                                 (402, 5, "10:08:29"), (403, 5, "10:08:30")]
        self.assertEqual(self.named(self.log_of(*recs)), [(6, "between"), (7, "maybe"), (200, "maybe")])
        out = self.show_of("holes.csv", recs)
        self.assertIn("NOTE: record #200 (session 133), between #5 (session 5, 10:00:05) and #400 (session 5, "
                      "10:08:27), may not be this log's", out)
        # the same whatever the time of day
        night = [(seq, ses, when and "00" + when[2:]) for seq, ses, when in recs]
        self.assertEqual(self.named(self.log_of(*night)), [(6, "between"), (7, "maybe"), (200, "maybe")])

    def test_an_empty_line_before_a_record_that_is_left_out_still_parts_the_logs(self):
        recs = ([(n, 7, "10:00:%02d" % n) for n in range(1, 6)] + [(6, 3, "13:53:20")]
                + [(n, 7, "10:00:%02d" % (n + 20)) for n in range(7, 13)])
        lines = self.csv_log([(seq, session, when, 0, "") for seq, session, when in recs]).split("\n")
        text = "\n".join(lines[:6] + [""] + lines[6:])
        rows = blackbox.load_rows(text)
        self.assertEqual([r.seq for r in rows if r.brk], [6])
        self.assertEqual(self.named(rows), [(6, "before")])
        out = self.tool("show", self.write("parted.csv", text.encode()))[0].split("\n")
        self.assertIn("11 records, #1 to #12, in 2 session(s) - and 1 more that does not fit in it (see the NOTE)", out)
        self.assertIn("Session 7: 5 records, #1 to #5, 10:00:01 to 10:00:05 (4 s)", out)
        self.assertIn("Session 7: 6 records, #7 to #12, 10:00:27 to 10:00:32 (5 s)", out)
        # the rows given are not touched by it: said twice, it is said the same
        self.assertEqual(blackbox.summarise(rows), blackbox.summarise(rows))
        self.assertEqual([r.seq for r in rows if r.brk], [6])

    def test_a_picked_session_is_told_of_what_was_left_out_at_its_edge(self):
        recs = ([(n, 1, "14:20:%02d" % n) for n in range(1, 15)] + [(15, 13, "11:00:05")]
                + [(n, 2, "15:00:%02d" % (n - 15)) for n in range(16, 22)])
        path = self.write("edge2.csv", self.csv_log([(seq, session, when, 0, "") for seq, session, when in recs]).encode())
        for session, head in ((1, "14 records, #1 to #14, in 1 session(s)"), (2, "6 records, #16 to #21, in 1 session(s)")):
            out = self.tool("show", path, "--session", str(session))[0]
            self.assertIn(head + " - and 1 more that does not fit in it (see the NOTE)", out)
            self.assertIn("NOTE: record #15 (session 13, 11:00:05) does not fit where it stands: ", out)

    def test_without_session_numbers_nothing_is_called_out_of_place(self):
        # A file whose session cells cannot be read (or that has no such column) says nothing about
        # power-ups: a clock that is set in some records and not in others, or that does not run on,
        # proves nothing then. Nothing is named - and nothing falls over.
        recs = [(1, 5, "08:00:01"), (2, 5, ""), (3, 5, "08:00:04"), (4, 5, "07:00:00"), (5, 5, "08:00:06")]
        text = self.csv_log([(seq, session, when, 2400, "") for seq, session, when in recs])
        self.assertTrue(blackbox.stray_report(blackbox.load_rows(text)))        # (with them, plenty is)
        header, *body = text.rstrip("\n").split("\n")
        at = header.split(",").index("session")
        blank = "\n".join([header] + [",".join("" if i == at else c for i, c in enumerate(line.split(",")))
                                       for line in body]) + "\n"
        self.assertEqual(blackbox.stray_report(blackbox.load_rows(blank)), [])
        self.assertNotIn("NOTE", self.tool("show", self.write("blank.csv", blank.encode()))[0])
        without = "\n".join(",".join(c for i, c in enumerate(line.split(",")) if i != at)
                            for line in [header] + body) + "\n"
        self.assertEqual(blackbox.stray_report(blackbox.load_rows(without)), [])
        self.assertNotIn("NOTE", self.tool("show", self.write("without.csv", without.encode()))[0])

    def test_two_logs_in_one_file_are_not_held_against_each_other(self):
        # 'decode --leftovers' writes old logs with an empty line between them, and the numbers of one
        # can run on into the next. The session numbers need not: 7, then 1.
        recs = [(5, 7, "09:00:01"), (6, 7, "09:00:02"), (7, 7, "09:00:04"), (8, 7, "09:00:05"), (9, 1, "12:00:00"),
                (10, 1, "12:00:01"), (11, 1, "12:00:03")]
        text = self.csv_log([(seq, session, when, 0, "") for seq, session, when in recs])
        lines = text.split("\n")
        apart = "\n".join(lines[:5] + [""] + lines[5:])
        self.assertEqual([r.seq for r in blackbox.load_rows(apart) if r.brk], [9])
        self.assertEqual(blackbox.stray_report(blackbox.load_rows(apart)), [])
        # Without the empty line it is one log, whose last three records cannot follow the fourth - or
        # whose first four cannot come before the fifth: seven records do not show which. Nothing is
        # left out, and the two are named.
        rows = blackbox.load_rows(text)
        self.assertEqual(self.named(rows), [])
        self.assertEqual([(rows[i].seq, rows[j].seq) for i, j in blackbox.standing_faults(rows)], [(8, 9)])
        # ... in a longer log the records before it settle it
        longer = [(n, 7, "08:59:%02d" % (n + 40)) for n in range(1, 5)] + recs
        self.assertEqual(self.named(self.log_of(*longer)), [(9, "after"), (10, "after"), (11, "after")])

    def test_old_logs_are_written_with_an_empty_line_between_them(self):
        a = self.make("a.bin", "clock:08:00:00", "alarm:30")
        b = self.make("b.bin", *(self.FMT + ["clock:11:00:00", "alarm:20"]), image=a)
        c = self.make("c.bin", *(self.FMT + ["clock:15:00:00", "alarm:8"]), image=b)
        self.tool("decode", c, "-o", self.path("new.csv"), "--leftovers", self.path("old.csv"))
        text = read(self.path("old.csv")).decode()
        img = blackbox.Image(read(c))
        self.assertEqual(text, blackbox.CSV_HEADER + "\n" + "\n".join(
            "".join(r.csv() + "\n" for r in run) for run in img.leftover_runs))
        self.assertEqual(text.count("\n\n"), 1)
        rows = blackbox.load_rows(text)
        self.assertEqual([r.seq for r in rows if r.brk], [21])
        self.assertEqual([len(run) for run in blackbox.split_sessions(rows)], [12, 10])
        # without the empty line nothing tells the two apart: the numbers run on
        joined = blackbox.load_rows(text.replace("\n\n", "\n"))
        self.assertEqual(len(blackbox.split_sessions(joined)), 1)


# --- the grab tool, on a serial port ---------------------------------------------------------

class Recorder(SimCase):
    """When the firmware records - the part of it a host tool can see from outside: the records a script
    of the virtual gauge leaves on the chip, and the status line."""

    LIMIT = int(re.search(r"LOG_ENGINE_OFF_MAX_S\s*=\s*(\d+)\s*;", source("config.h")).group(1))
    GRACE = int(re.search(r"LOG_GRACE_MS\s*=\s*(\d+)\s*;", source("config.h")).group(1)) // 1000

    def rows_after(self, name, *steps, image=None):
        return blackbox.load_rows(blackbox.Image(read(self.make(name, *steps, image=image))).csv())

    def status(self, *steps, image=None):
        return info(bench.sim(*(list(steps) + ["key:i", "pump:300"]), image=image)[0])

    def test_the_limit_is_five_minutes(self):
        self.assertEqual(self.LIMIT, 300)
        self.assertEqual(self.GRACE, 30)

    def test_an_alarm_with_the_engine_off_is_recorded_for_the_allowance_and_no_longer(self):
        # A bare gauge (no CAN, DIALFAIL up) and a parked car (ECU talking, rpm 0, FUEL LOW up):
        # a record a second, and after LOG_ENGINE_OFF_MAX_S seconds the recorder stops by itself.
        for script in ("bench", "parked"):
            rows = self.rows_after(script + ".bin", "clock:10:00:00", "%s:%d" % (script, self.LIMIT * 3 + 17))
            self.assertEqual(len(rows), self.LIMIT, script)
            self.assertEqual([r.seq for r in rows], list(range(1, self.LIMIT + 1)), script)
            self.assertEqual(rows[-1].time, "10:05:00", script)          # one a second, from 10:00:01
            self.assertTrue(all(r.alarms for r in rows), script)        # the alarm was up to the end
        short = self.rows_after("short.bin", "clock:10:00:00", "parked:%d" % (self.LIMIT - 40))
        self.assertEqual(len(short), self.LIMIT - 40)                   # under the limit nothing is cut

    def test_a_running_engine_is_never_limited(self):
        # alarm: the engine runs with OIL LOW up - a record a second for as long as it lasts
        rows = self.rows_after("alarm.bin", "clock:10:00:00", "alarm:%d" % (self.LIMIT * 3))
        self.assertEqual(len(rows), self.LIMIT * 3)
        rows = self.rows_after("drive.bin", "clock:10:00:00", "drive:%d" % (self.LIMIT * 4))
        self.assertEqual(len(rows), self.LIMIT * 2)                     # nominal: every 2 s

    def test_the_engine_turning_or_a_power_up_makes_the_allowance_whole(self):
        much = "parked:%d" % (self.LIMIT + 100)
        rows = self.rows_after("again.bin", "clock:10:00:00", much, "drive:20", much)
        off = [r for r in rows if r.cells["rpm"] == "0"]
        self.assertEqual(len(rows) - len(off), 10)                      # the 20 s of driving
        self.assertEqual(len(off), 2 * self.LIMIT)
        # a second power-up on the same chip starts with a whole allowance again
        first = self.make("p1.bin", "clock:10:00:00", much)
        both = self.rows_after("p2.bin", "clock:11:00:00", much, image=first)
        self.assertEqual([sum(1 for r in both if r.session == s) for s in (1, 2)], [self.LIMIT, self.LIMIT])

    def test_the_grace_period_and_every_alarm_count_against_the_same_allowance(self):
        # engine stops (30 s of grace, engine off), a quiet stretch, then an alarm that stays:
        # together never more than the allowance, and the status line counts the seconds
        rows = self.rows_after("mix.bin", "clock:10:00:00", "drive:20", "idle:120", "parked:%d" % (self.LIMIT * 2))
        last_turn = max(i for i, r in enumerate(rows) if r.cells["rpm"] != "0")
        off = rows[last_turn + 1:]
        span = blackbox._run_span(rows[last_turn:])
        quiet = 120 - self.GRACE                                        # nothing recorded, nothing counted
        self.assertLessEqual(span - quiet, self.LIMIT + 2)
        self.assertGreaterEqual(span - quiet, self.LIMIT - 2)
        self.assertLessEqual(len(off), self.LIMIT)
        st = self.status("clock:10:00:00", "drive:20", "idle:120", "parked:%d" % (self.LIMIT * 2))
        self.assertEqual((st["logging"], st["held"], st["offrec"], st["offmax"]),
                         ("0", "1", str(self.LIMIT), str(self.LIMIT)))
        # an alarm that comes and goes cannot get more out of it than one that stays
        flap = ["parked:40", "idle:50"] * 12
        rows = self.rows_after("flap.bin", "clock:10:00:00", *flap)
        self.assertLessEqual(blackbox._run_span(rows), 12 * 90)
        self.assertLessEqual(len(rows), self.LIMIT)

    def test_the_status_line_says_what_the_recorder_is_doing(self):
        st = self.status("clock:10:00:00", "idle:5")
        self.assertEqual((st["logging"], st["held"], st["offrec"]), ("0", "0", "0"))
        st = self.status("clock:10:00:00", "parked:100")
        self.assertEqual((st["logging"], st["held"], st["offrec"]), ("1", "0", "100"))
        st = self.status("clock:10:00:00", "parked:100", "drive:10")
        self.assertEqual((st["logging"], st["held"], st["offrec"]), ("1", "0", "0"))
        st = self.status("clock:10:00:00", "parked:%d" % (self.LIMIT + 5))
        self.assertEqual((st["logging"], st["held"], st["offrec"]), ("0", "1", str(self.LIMIT)))
        # The alarm goes away: the allowance is still used up, and the status goes on saying so - a new
        # alarm would not be recorded either - until the engine turns.
        gone = ["clock:10:00:00", "parked:%d" % (self.LIMIT + 5), "idle:%d" % (self.GRACE + 5)]
        st = self.status(*gone)
        self.assertEqual((st["logging"], st["held"], st["offrec"]), ("0", "1", str(self.LIMIT)))
        st = self.status(*(gone + ["bench:3"]))               # (another alarm, engine still stopped)
        self.assertEqual((st["logging"], st["held"], st["records"]), ("0", "1", str(self.LIMIT)))
        st = self.status(*(gone + ["drive:3"]))
        self.assertEqual((st["logging"], st["held"], st["offrec"]), ("1", "0", "0"))
        debug = bench.sim(*gone, debug=True)[0].decode()
        self.assertTrue([ln for ln in debug.split("\n") if ln.startswith("[FRAM]")][-1].startswith("[FRAM] held"))
        # the 1 Hz debug line says the same in a word
        debug = bench.sim("clock:10:00:00", "parked:%d" % (self.LIMIT + 3), debug=True)[0].decode()
        fram = [ln for ln in debug.split("\n") if ln.startswith("[FRAM]")]
        self.assertTrue(fram[self.LIMIT - 1].startswith("[FRAM] REC "), fram[self.LIMIT - 1])
        self.assertTrue(fram[-1].startswith("[FRAM] held"), fram[-1])

    def test_a_dump_does_not_use_up_the_allowance(self):
        # A chip image over a slow link takes many seconds, and the recorder stands still for all of
        # them (a dump holds new records back). Those seconds are not recorded, so they are not counted.
        out = bench.sim("clock:10:00:00", "parked:100", "key:i", "pump:300",
                        "txbuf:2048", "host:30", "key:r", "pump:30000", "txbuf:0", "host:100000", "pump:500",
                        "key:i", "pump:300", "parked:%d" % self.LIMIT, "key:i", "pump:300",
                        save=self.path("d.bin"))[0]
        self.assertIn(b"#BBX RAW END lines=4096", out)
        before, after, end = [{k: int(v) for k, v in (tok.split(b"=") for tok in line.split()[2:])
                               if k in (b"records", b"uptime", b"offrec", b"held")}
                              for line in out.split(b"\n") if line.startswith(b"#BBX INFO")]
        self.assertEqual((before[b"records"], before[b"offrec"]), (100, 100))
        went_by = after[b"uptime"] - before[b"uptime"]
        counted = after[b"offrec"] - before[b"offrec"]
        self.assertGreaterEqual(went_by - counted, 5)                   # the dump took at least 5 s ...
        self.assertEqual(after[b"records"] - before[b"records"], counted)   # ... and a second counts only
        self.assertEqual((end[b"records"], end[b"offrec"], end[b"held"]), (self.LIMIT, self.LIMIT, 1))
        rows = blackbox.load_rows(blackbox.Image(read(self.path("d.bin"))).csv())
        self.assertEqual(len(rows), self.LIMIT)                         # if a record was written in it

    def test_the_first_second_of_a_new_stretch_is_recorded(self):
        # Recording starts again - the engine turns after a hold, or after the window had closed. Its
        # first second is recorded at once, alarm or no alarm, not on the tick after.
        def first(*steps):                      # the first record after the longest pause in the log
            rows = self.rows_after("first.bin", "clock:10:00:00", *steps)
            at = max(range(1, len(rows)), key=lambda i: rows[i].secs - rows[i - 1].secs)
            self.assertGreater(rows[at].num("rpm"), 0)
            return rows[at].seq, rows[at].time, rows[at].secs - rows[at - 1].secs

        held = self.LIMIT + 3
        self.assertEqual(first("parked:%d" % held, "drive:5"), first("parked:%d" % held, "alarm:3"))
        self.assertEqual(first("parked:%d" % held, "drive:5")[::2], (self.LIMIT + 1, 3))   # 2 s held, then at once
        closed = self.GRACE + 20
        self.assertEqual(first("drive:10", "idle:%d" % closed, "drive:5"),
                         first("drive:10", "idle:%d" % closed, "alarm:3"))

    def test_a_gauge_left_powered_for_weeks_does_not_start_to_record(self):
        # The window closes 30 s after the last second worth recording - and stays closed. (Asked again
        # 2^31 ms later, the deadline alone would read as "not yet": millis() has gone half round.)
        usual = self.status("clock:10:00:00", "drive:10", "idle:60")
        later = self.status("clock:10:00:00", "drive:10", "idle:60", "stall:2147483648", "pump:400", "idle:400")
        self.assertGreater(int(usual["records"]), 10)
        self.assertEqual((later["records"], later["logging"], later["held"]), (usual["records"], "0", "0"))
        never = self.status("clock:10:00:00", "idle:60", "stall:2147483648", "pump:400", "idle:400")
        self.assertEqual((never["records"], never["logging"], never["held"]), ("0", "0", "0"))

    def test_a_pdm_event_that_could_not_be_recorded_does_not_ride_in_a_later_record(self):
        # A PDM event waits for the next record written. With the recorder stopped by the limit that
        # record is the first of the next drive: it must not show a trip that happened minutes before.
        late = self.rows_after("late.bin", "clock:10:00:00", "parked:%d" % (self.LIMIT + 10),
                               "event:0:4:1:23", "idle:5", "drive:10")
        self.assertEqual([r.seq for r in late if r.cells["pdm_event"]], [])
        self.assertEqual(sum(1 for r in late if r.cells["rpm"] != "0"), 6)        # 10 s of driving, from its first second
        # with room left the same event is in the log at once, at the second it happened
        soon = self.rows_after("soon.bin", "clock:10:00:00", "parked:100", "event:0:4:1:23", "idle:5", "drive:10")
        hit = [r for r in soon if r.cells["pdm_event"]]
        self.assertEqual([(r.cells["pdm_event"], r.time[:7]) for r in hit], [("PDME:PUMP:TRP", "10:01:4")])


    def test_the_debug_line_of_the_firmware_is_the_one_the_virtual_gauge_prints(self):
        # The 1 Hz "[FRAM]" line these tests read is printed by the virtual gauge's own copy of
        # debugPrint(): src/main.cpp is not compiled into it. Held against each other here, so that the
        # real line cannot lose its "held" unnoticed.
        def fram_line(*path):
            with open(os.path.join(REPO, *path), encoding="utf-8") as f:
                text = f.read()
            at = text.index('Serial.printf("[FRAM] %s log')
            return " ".join(text[at:text.index(";", at)].split())

        firmware = fram_line("src", "main.cpp")
        self.assertEqual(firmware, fram_line("tools", "sim", "sim_main.cpp"))
        self.assertIn('fr.logging ? "REC " : fr.logHeld ? "held" : "idle"', firmware)

    def test_the_virtual_gauge_ticks_as_the_firmware_does(self):
        # main.cpp drops the backlog after a slow pass of the loop instead of running the 1 s tick in a
        # burst; the virtual gauge must do the same, or its "seconds" are not the recorder's.
        def tick_lines(*path):
            with open(os.path.join(REPO, *path), encoding="utf-8") as f:
                return re.findall(r"(?i)sinceSlow\s*(?:-=\s*TICK_SLOW_MS|>=\s*TICK_SLOW_MS\)\s*\w*sinceSlow\s*=\s*0)",
                                  f.read())
        self.assertEqual(len(tick_lines("src", "main.cpp")), 2)
        self.assertEqual(len(tick_lines("tools", "sim", "sim_main.cpp")), 2)
        late = self.status("clock:10:00:00", "parked:10", "stall:5000", "parked:10")
        self.assertEqual((late["records"], late["offrec"]), ("20", "20"))

    def test_the_tool_says_in_words_what_the_recorder_is_doing(self):
        words = blackbox.recorder_state
        self.assertIsNone(words({"logging": "0", "held": "0", "offrec": "0", "offmax": "300"}))
        self.assertIsNone(words({"logging": "0"}))
        held = words(self.status("clock:10:00:00", "parked:%d" % (self.LIMIT + 5)))
        self.assertIn("has stopped recording by itself", held)
        self.assertIn("records 5 minutes at most", held)
        self.assertIn("Nothing is recorded now, whatever alarm is up, until the engine turns or the gauge is "
                      "powered up again", held)
        self.assertNotIn("an alarm is up, but", held)
        # (a gauge whose firmware cleared 'held' once the alarm had gone says the same by its count)
        self.assertEqual(words({"logging": "0", "held": "0", "offrec": "300", "offmax": "300"}), held)
        self.assertIsNone(words({"logging": "0", "held": "0", "offrec": "299", "offmax": "300"}))
        going = words(self.status("clock:10:00:00", "parked:20"))
        self.assertIn("is recording right now (the engine is turning, or an alarm is up or has just cleared)", going)
        self.assertIn("stops by itself after 5 minutes of recording", going)
        # firmware from before the limit sends neither field: there an alarm records for as long as it is up
        old = words({"logging": "1", "records": "61"})
        self.assertIn("for as long as an alarm stays up", old)
        self.assertIn("Switch the gauge off", old)
        self.assertNotIn("stops by itself", old)
        self.assertIn("records 90 s at most", words({"logging": "0", "held": "1", "offmax": "90"}))
        self.assertIn("after 1 minute of recording", words({"logging": "1", "held": "0", "offmax": "60"}))


# --- a bus that fails as the gauge mounts its chip, or formats it ---------------------------

class PowerUp(SimCase):
    """What the gauge does with its chip when a transfer fails as it is mounted or formatted.
    It used to take a header that did not read for a virgin chip, and format: one glitch on the
    bus at power-up, and the log was out of reach - on the power-up meant to read it out."""

    ASK = ["key:i", "pump:300", "key:e", "pump:600", "key:f", "pump:600"]

    def chip(self):
        """Two outings, with an impact capture and a fuel record on the chip."""
        a = self.make("pu1.bin", "clock:14:20:00", "imu:0.3,-0.1", "drive:30", "hit:12.3", "drive:8", "alarm:6")
        return self.make("pu.bin", "clock:15:02:10", "drive:20", image=a)

    @staticmethod
    def count(notes, what):
        return int(re.search(what + r" (\d+)", notes).group(1))

    def at_power_up(self, chip):
        """How many transfers, and how many reads, a clean power-up of this chip makes."""
        notes = bench.sim("pump:1", image=chip)[1]
        return self.count(notes, "i2c transfers"), self.count(notes, "i2c transfers") // 2

    def test_one_transfer_that_fails_at_power_up_changes_nothing(self):
        chip = self.chip()
        before, after = read(chip), self.path("after.bin")
        clean = bench.sim(*self.ASK, image=chip)[0]
        self.assertIn(b"1 impact capture(s) on the chip", clean)
        self.assertIn(b"Fuel calc restored from FRAM", clean)
        self.assertEqual((info(clean)["mounted"], info(clean)["standdown"]), ("1", "no"))
        transfers, reads = self.at_power_up(chip)
        self.assertGreater(transfers, 60)       # the probe, the header, two pointers, 16 capture headers, 2 + 16 slots
        for k in range(transfers):
            said = bench.sim(*self.ASK, image=chip, save=after, boot_fail="%d:1" % k)[0]
            self.assertEqual(said, clean, "transfer %d failed" % k)
            self.assertEqual(read(after), before, "transfer %d failed" % k)
        # ... nor does one bit flipped on the way in any read of it (I2C has no check on its data)
        for n in range(1, reads + 1):
            said = bench.sim(*self.ASK, image=chip, save=after, boot_flip=n)[0]
            self.assertEqual(said, clean, "read %d came with a flipped bit" % n)
            self.assertEqual(read(after), before, "read %d came with a flipped bit" % n)
        # the log itself, read out after the two that used to cost it: the header and the newer pointer slot
        dump = self.dump(chip)
        for fail in ("2:1", "3:1", "4:1", "5:1", "6:1", "7:1"):
            self.assertEqual(bench.sim(*DUMP_BOTH, image=chip, boot_fail=fail)[0], dump, fail)

    def test_a_healthy_power_up_waits_for_nothing(self):
        # The second look at a record that fails its CRC costs one more read for each empty slot, and no
        # waiting: the pause between tries is for a bus that is upset.
        def cost(image, **how):
            notes = bench.sim(image=image, **how)[1]
            found = re.search(r"i2c transfers (\d+), waited (\d+) ms", notes)
            self.assertIsNotNone(found, notes)
            return int(found.group(1)), int(found.group(2))
        fresh = self.make("fresh.bin", "key:X", "key:Y", "pump:50")
        # probe, header, two log pointers, 16 capture headers, two level calibrations, 16 fuel slots: 38 reads
        # of two transfers each - and the 34 of them a format leaves empty are read twice
        self.assertEqual(cost(fresh), (2 * (38 + 34), 0))
        used = self.chip()
        transfers, waited = cost(used)
        self.assertEqual(waited, 0)
        self.assertLess(transfers, 2 * (38 + 34))
        # a bit flipped in a read: the second look follows at once
        self.assertEqual(cost(used, boot_flip=2), (transfers + 2, 0))
        # a transfer that fails: one pause, then the read again
        self.assertEqual(cost(used, boot_fail="2:1")[1], 5)
        # a header that does not read at all: three tries, a pause before the second and the third - and then
        # the chip is left alone, with nothing more read from it
        self.assertEqual(cost(used, boot_fail="2:3"), (5, 10))
        # a chip that stops answering for good once the log pointers are read: eight transfers fail, with a pause
        # after five of them, and that is all - nothing waits for a chip that has been given up (every record
        # still to be read used to cost 10 ms: a third of a second in all)
        self.assertEqual(cost(used, boot_fail="8:400"), (16, 25))

    def test_a_chip_that_cannot_be_read_at_power_up_is_left_alone(self):
        chip = self.chip()
        before, after = read(chip), self.path("after.bin")
        want = info(bench.sim("key:i", "pump:300", image=chip)[0])
        for fail, why in (("2:3", b"the chip could not be read at power-up and is left as it is"),               # the header
                          ("4:3", b"the log pointer could not be read at power-up; the chip is left as it is"),  # slot 0
                          ("6:3", b"the log pointer could not be read at power-up; the chip is left as it is")): # slot 1
            # asked for everything, then an alarm, an impact and a format request: not a byte of the chip changes
            said = bench.sim("key:i", "pump:300", "key:l", "pump:300", "key:r", "pump:300", "key:e", "pump:300",
                             "imu:0.3,-0.1", "alarm:20", "hit:12.3", "drive:8", "key:X", "pump:300", "key:Y", "pump:500",
                             image=chip, save=after, boot_fail=fail)[0]
            now = info(said)
            self.assertEqual((now["present"], now["mounted"], now["logging"]), ("1", "0", "0"), fail)
            self.assertEqual(now["standdown"], "read", fail)    # (the status line's word for it)
            self.assertIn(b"FRAM: WARNING " + why + b". No black box and no fuel memory until the gauge is switched off "
                          b"and on again", said)
            self.assertEqual(said.count(b"FRAM: not available - " + why + b". Switch the gauge off and on, then try again"),
                             5, fail)                               # l, r, e, X and Y
            for never in (b"formatting", b"FORMAT ARMED", b"#BBX CSV BEGIN", b"#BBX RAW BEGIN", b"Fuel calc restored"):
                self.assertNotIn(never, said, fail)
            self.assertEqual(read(after), before, fail)
            # ... and at the next power-up it is all there, as it was
            again = info(bench.sim("key:i", "pump:300", image=after)[0])
            self.assertEqual(again, want, fail)
        # the same read failing twice is not yet that: the third try reads it
        for fail in ("2:2", "4:2", "6:2"):
            self.assertEqual(info(bench.sim("key:i", "pump:300", image=chip, boot_fail=fail)[0]), want, fail)

    def test_a_chip_that_does_not_answer_the_probe_once_is_still_found(self):
        chip = self.chip()
        want = info(bench.sim("key:i", "pump:300", image=chip)[0])
        for fail in ("0:1", "1:1", "0:2"):
            self.assertEqual(info(bench.sim("key:i", "pump:300", image=chip, boot_fail=fail)[0]), want, fail)
        said = bench.sim("key:i", "pump:300", "key:l", "pump:300", image=chip, boot_fail="0:3")[0]
        self.assertIn(b"FRAM: no response at 0x50 - persistence and black box disabled", said)
        self.assertEqual((info(said)["present"], info(said)["mounted"], info(said)["standdown"]), ("0", "0", "no"))
        self.assertIn(b"FRAM: not available\r\n", said)             # (no chip: nothing to add to that)

    def test_a_virgin_chip_is_formatted_whatever_fails_once(self):
        clean = self.path("virgin.bin")
        said, notes = bench.sim("key:i", "pump:300", save=clean)
        self.assertIn(b"FRAM: formatted - log holds 2210 records", said)
        other = self.path("other.bin")
        for k in range(self.count(notes, "i2c transfers")):
            for how in ("%d:1", "%d:1:hang"):   # it ends in an error, or it never ends
                again = bench.sim("key:i", "pump:300", save=other, boot_fail=how % k)[0]
                self.assertEqual(again, said, how % k)
                self.assertEqual(read(other), read(clean), how % k)
        # a header that reads as empty once, and then not at all, is no virgin chip: nothing is written on one read
        blank = b"\xff" * 131072
        for steps in (["key:i", "pump:300"], ["key:i", "pump:300", "alarm:10"]):
            again = bench.sim(*steps, save=other, boot_fail="4:400")[0]
            self.assertNotIn(b"formatt", again)
            self.assertIn(b"FRAM: WARNING the chip could not be read at power-up and is left as it is", again)
            self.assertEqual(read(other), blank, steps)
        # ... and a chip that reads as empty twice and then takes no write is not called formatted
        again = bench.sim("key:i", "pump:300", "alarm:10", save=other, boot_fail="6:400")[0]
        self.assertIn(b"FRAM: formatting", again)
        self.assertNotIn(b"FRAM: formatted", again)
        self.assertIn(b"FRAM: WARNING the format could not be completed (writes did not read back)", again)
        self.assertEqual((info(again)["mounted"], info(again)["standdown"]), ("0", "format"))
        self.assertEqual(read(other), blank)

    def test_a_transfer_that_never_ends_is_tried_again(self):
        # A transfer that ends in an error leaves the bus driver ready for the next. One that never ends does
        # not: the firmware times out and resets the bus, and the driver - still "busy" by its own books -
        # turned the next request away unsent. That request was the retry: of three tries, two.
        chip = self.chip()
        before, after = read(chip), self.path("after.bin")
        clean = bench.sim(*self.ASK, image=chip)[0]
        want = info(clean)
        for k in range(self.at_power_up(chip)[0]):
            said, notes = bench.sim(*self.ASK, image=chip, save=after, boot_fail="%d:1:hang" % k)
            self.assertEqual(said, clean, "transfer %d hung" % k)
            self.assertEqual(read(after), before, "transfer %d hung" % k)
            self.assertEqual(self.count(notes, "turned away"), 1, k)    # the bus reset's own empty request
        # two that hang, on the probe, the header or a log pointer: the third try reads it
        for fail in ("0:2:hang", "2:2:hang", "4:2:hang", "6:2:hang"):
            said, notes = bench.sim("key:i", "pump:300", image=chip, boot_fail=fail)
            self.assertEqual(info(said), want, fail)
            self.assertEqual(self.count(notes, "turned away"), 2, fail)
        # three: no telling what the chip holds, and it is left alone
        said = bench.sim("key:i", "pump:300", image=chip, save=after, boot_fail="2:3:hang")[0]
        self.assertEqual((info(said)["present"], info(said)["mounted"], info(said)["standdown"]), ("1", "0", "read"))
        self.assertEqual(read(after), before)

    def test_a_write_that_never_ends_costs_that_write_only(self):
        # While recording: a queued write that hangs is given up after 5 ms. The request the driver then turned
        # away was the next one in the queue - a record, its pointer or a fuel save went with it, uncounted
        # for what it was.
        chip = self.chip()
        steps = ["clock:16:00:00", "drive:10", None, "drive:10"]
        clean = self.count(bench.sim(*[s for s in steps if s], image=chip)[1], "i2c transfers")
        for k in range(8):
            run = [s or "failafter:%d:1:hang" % k for s in steps]
            said, notes = bench.sim(*run, image=chip, debug=True)
            self.assertEqual(self.count(notes, "i2c transfers"), clean, k)      # every other write went out
            self.assertEqual(self.count(notes, "turned away"), 1, k)
            self.assertEqual(re.findall(rb" err=(\d+) ", said)[-1], b"1", k)    # one transfer failed, and one is counted

    def test_a_read_that_comes_short_is_not_the_chips_word(self):
        # The bus driver can end a read one byte short and call it finished without an error. The byte that did
        # not come was whatever the buffer held - after a first short read, that read's own last byte. So two
        # short reads of a good header agreed with each other: "damaged, twice the same" - and the chip was
        # formatted.
        chip = self.chip()
        before, after = read(chip), self.path("after.bin")
        clean = bench.sim(*self.ASK, image=chip)[0]
        for n in range(self.at_power_up(chip)[1]):
            for count in (1, 2):
                said = bench.sim(*self.ASK, image=chip, save=after, boot_short="%d:%d" % (n, count))[0]
                self.assertEqual(said, clean, (n, count))
                self.assertEqual(read(after), before, (n, count))
        # three in a row: nothing is known - and nothing is done
        said = bench.sim("key:i", "pump:300", image=chip, save=after, boot_short="1:3")[0]
        self.assertEqual((info(said)["present"], info(said)["mounted"], info(said)["standdown"]), ("1", "0", "read"))
        self.assertNotIn(b"formatt", said)
        self.assertEqual(read(after), before)

    def test_a_dump_asks_again_for_a_read_that_fails(self):
        # One transfer in the thousands of a dump that fails, hangs or comes short used to end the dump - or
        # worse: the raw dump went out whole and "ok" with a byte in it that was never read, and a bit flipped
        # while the log dump looked for where history starts passed for that place (a short log, checksum good).
        chip = self.chip()
        raw = bench.sim("key:r", "pump:20000", image=chip)[0]
        self.assertIn(b"crc32=%08X status=ok" % (zlib.crc32(read(chip)) & 0xFFFFFFFF), raw)
        for step in ("shortread:5:1", "shortread:700:2", "failafter:11:1", "failafter:2001:2", "failafter:300:1:hang"):
            self.assertEqual(bench.sim("key:r", step, "pump:20000", image=chip)[0], raw, step)
        log = bench.sim("key:l", "pump:8000", image=chip)[0]
        self.assertIn(b"#BBX CSV BEGIN rows=36", log)
        for step in ("shortread:3:1", "shortread:40:2", "failafter:7:1", "failafter:90:2", "failafter:21:1:hang",
                     "flipread:5", "flipread:50"):     # (37 reads look for where history starts, 36 send it)
            self.assertEqual(bench.sim("key:l", step, "pump:8000", image=chip)[0], log, step)
        hits = bench.sim("key:E", "pump:8000", image=chip)[0]
        self.assertIn(b"impacts: dump done", hits)
        for step in ("shortread:3:1", "failafter:9:2", "failafter:30:1:hang"):
            self.assertEqual(bench.sim("key:E", step, "pump:8000", image=chip)[0], hits, step)
        # the fuel slot list reads its records the same way - and a bit flipped on the wire no longer lists a slot
        # that holds a record as "empty/invalid"
        slots = bench.sim("key:f", "pump:600", image=chip)[0]
        self.assertIn(b"<- newest", slots)
        self.assertNotIn(b"read error", slots)
        for step in ("shortread:2:1", "shortread:9:2", "failafter:3:1", "failafter:14:2", "failafter:2:1:hang",
                     "flipread:1", "flipread:3", "flipread:16"):
            self.assertEqual(bench.sim("key:f", step, "pump:600", image=chip)[0], slots, step)
        self.assertIn(b"read error", bench.sim("key:f", "failafter:2:3", "pump:600", image=chip)[0])
        # three tries, and then it does end: a chip that will not be read is said to be that
        said = bench.sim("key:r", "shortread:5:3", "pump:20000", image=chip)[0]
        self.assertIn(b"#BBX RAW END lines=5 ", said)
        self.assertIn(b"status=read-error", said)
        self.assertIn(b"raw: dump ABORTED (read error)", said)
        said = bench.sim("key:l", "shortread:40:3", "pump:8000", image=chip)[0]
        self.assertIn(b"ABORTED (read error)", said)
        self.assertNotIn(b"status=ok", said)

    def test_a_damaged_record_is_known_for_one_despite_a_flipped_bit(self):
        # A record that IS damaged is believed to be when the chip gives the same bytes twice. A bit flipped in
        # the second look made that "A, A', A" - the third look agreed with the first, and nobody compared them:
        # no telling, so the whole chip was left alone for that power-up.
        torn = self.make("torn.bin", "clock:16:00:00", "drive:10", "tearptr:7", "drive:4", image=self.chip())
        want = info(bench.sim("key:i", "pump:300", image=torn)[0])
        self.assertEqual((want["mounted"], want["standdown"]), ("1", "no"))
        after = self.path("after.bin")
        for n in range(1, 9):       # the probe, the header, and every look at the two log pointers
            said = bench.sim("key:i", "pump:300", image=torn, save=after, boot_flip=n)[0]
            self.assertEqual(info(said), want, n)
            self.assertEqual(read(after), read(torn), n)
        # a virgin chip: a flipped bit in either look at its header, and it is formatted all the same
        for n in (2, 3):
            self.assertIn(b"FRAM: formatted - log holds 2210 records", bench.sim("key:i", "pump:300", boot_flip=n)[0], n)

    def test_a_capture_slot_that_cannot_be_read_is_not_taken_for_empty(self):
        chip = self.chip()
        hit = ["imu:0.3,-0.1", "drive:4", "hit:9.0", "drive:8", "key:e", "pump:600"]
        # Both header copies of slot 0 fail all three tries, and then the bus is back. The slot was entered as
        # empty: the next impact went on top of the capture in it, under its number.
        said = bench.sim(*hit, image=chip, boot_fail="8:6")[0]
        self.assertIn(b"FRAM: 1 impact capture(s) on the chip, newest #1", said)    # asked again, and there it is
        self.assertIn(b"IMPACT #2: recording to slot 1", said)
        self.assertIn(b"impact 1 (slot 0): complete, 100/100 blocks, session 1 at 14:20:30", said)
        self.assertIn(b"impacts: 2 of 8 slots used", said)
        # If it cannot be read the second time either (the seven empty slots between are 56 transfers), what it
        # holds is not known. No capture is stored in that power-up; the black box records as ever.
        after = self.path("after.bin")
        said = bench.sim("key:e", "pump:300", "key:E", "pump:300", *(hit + ["key:C", "pump:300", "key:Y", "pump:300",
                         "key:i", "pump:300"]), image=chip, save=after, boot_fail=["8:6", "56:6"])[0]
        self.assertIn(b"FRAM: WARNING impact capture slot 0 could not be read at power-up. The captures on the chip are "
                      b"left as they are, and new impacts are not stored until the gauge is switched off and on again", said)
        self.assertNotIn(b"IMPACT #", said)
        self.assertEqual(said.count(b"impacts: not available - a capture slot could not be read at power-up. They are "
                                    b"still on the chip (a raw dump, 'r', has them)"), 4)      # e, E, e, and C then Y
        now = info(said)
        self.assertEqual((now["present"], now["mounted"], now["standdown"], now["logging"]), ("1", "1", "no", "1"))
        self.assertGreater(int(now["records"]), int(info(bench.sim("key:i", "pump:300", image=chip)[0])["records"]))
        self.assertEqual(read(after)[blackbox.ADDR_EVENTS:], read(chip)[blackbox.ADDR_EVENTS:])    # not a byte of them
        again = bench.sim("key:e", "pump:600", image=after)[0]
        self.assertIn(b"impact 1 (slot 0): complete, 100/100 blocks, session 1 at 14:20:30", again)
        self.assertIn(b"impacts: 1 of 8 slots used", again)
        # The black box has the hit - and no capture number to it: the number it would have borne is not
        # on the chip, or is another impact's there.
        rows = [dict(zip(blackbox.CSV_FIELDS, r.split(","))) for r in blackbox.Image(read(after)).csv().splitlines()[1:]]
        mine = [r for r in rows if r["session"] == rows[-1]["session"]]
        self.assertGreater(max(float(r["g_peak"] or 0) for r in mine), 8.0)
        self.assertEqual({r["impact"] for r in mine}, {""})
        # A format takes what could not be read with the rest, and captures are stored again.
        said = bench.sim("key:X", "pump:300", "key:Y", "pump:500", "key:e", "pump:300", *hit, image=chip,
                         boot_fail=["8:6", "56:6"])[0]
        self.assertIn(b"FRAM: format complete", said)
        self.assertNotIn(b"impacts: not available", said)
        self.assertIn(b"impacts: none stored", said)
        self.assertIn(b": recording to slot 0", said)
        self.assertIn(b"impacts: 1 of 8 slots used", said)
        # ...but not an impact from BEFORE the format, from while the store was off. The gauge still had it on
        # offer, and wrote it to the fresh chip under the clock, the session and the record number of the moment
        # after the format - with zeros for its frames, which had long left the buffer.
        said = bench.sim("clock:16:00:00", "imu:0.3,-0.1", "drive:4", "hit:11.0", "drive:20", "key:X", "pump:300", "key:Y",
                         "pump:500", "drive:3", "key:e", "pump:600", "hit:8.0", "drive:8", "key:e", "pump:600",
                         image=chip, boot_fail=["8:6", "56:6"])[0]
        before, since = said.split(b"FRAM: format complete")
        self.assertNotIn(b"IMPACT #", before)
        self.assertIn(b"impacts: none stored", since.split(b"IMPACT #")[0])     # the first 'e': nothing came back
        self.assertEqual(since.count(b": recording to slot 0"), 1)              # then the hit after the format,
        self.assertIn(b"peak 9.0 g", since)                                     # (8 g on top of the 1 g it stands in)
        self.assertNotIn(b"peak 12.0 g", since)
        self.assertNotIn(b"SAMPLES-LOST", since)                                # whole,
        self.assertIn(b"session 1 at 16:00:2", since)                           # and under its own time
        self.assertIn(b"impacts: 1 of 8 slots used", since)

    @staticmethod
    def impact_column(said):
        """What the log dump in 'said' has in its impact column, record by record."""
        block = blackbox.parse_capture(said).best_csv()
        return [dict(zip(blackbox.CSV_FIELDS, r.split(",")))["impact"]
                for r in blackbox.csv_text(block).splitlines()[1:]]

    def test_the_log_names_no_capture_that_has_been_erased(self):
        # Every record carries the number of the last impact capture. A clear or a format erases the captures, and the
        # records went on naming the last of them until the next impact - a number that a capture made after the next
        # power-up bears again.
        hit = ["imu:0.3,-0.1", "drive:4", "hit:9.0", "drive:8"]
        log = ["key:l", "pump:3000"]
        clear, fmt = ["key:C", "pump:300", "key:Y", "pump:500"], ["key:X", "pump:300", "key:Y", "pump:500"]
        blank = self.path("new.bin")
        bench.sim("pump:1", save=blank)
        # a clear: the records from before it keep the number, those after it have none, and the next impact has its own
        said = bench.sim(*(hit + clear + ["drive:6"] + hit + log), image=blank)[0]
        self.assertIn(b"impacts: all captures cleared", said)
        self.assertIn(b"IMPACT #2: recording to slot 0", said)
        column = self.impact_column(said)
        runs = [v for i, v in enumerate(column) if i == 0 or v != column[i - 1]]
        self.assertEqual(runs, ["", "1", "", "2"], column)
        # a format, with the store on and with it off (a slot that could not be read at power-up)
        chip = self.chip()
        for fail, number in ((None, "3"), (["8:6", "56:6"], "2")):     # (capture 1 not read: the count begins at 1)
            said = bench.sim(*(hit + fmt + ["drive:6"] + log), image=chip, boot_fail=fail)[0]
            self.assertIn(b"FRAM: format complete", said, fail)
            self.assertEqual(set(self.impact_column(said)), {""}, fail)
            said = bench.sim(*(hit + fmt + ["drive:6"] + hit + log), image=chip, boot_fail=fail)[0]
            self.assertEqual(set(self.impact_column(said)), {"", number}, fail)
        # A clear that fails at the first slot has erased nothing: capture 2 is still named.
        said = bench.sim(*(hit + ["key:C", "pump:300", "failwrites:3", "key:Y", "pump:500", "drive:6"] + log), image=chip)[0]
        self.assertIn(b"impacts: CLEAR FAILED", said)
        self.assertEqual(self.impact_column(said)[-1], "2")
        # One that fails further on may have erased it. All eight slots are used, the two hardest hits in the first two,
        # so capture 9 takes the third - and the clear (two header copies a slot) fails at the fourth.
        steps = ["imu:0.3,-0.1", "drive:4"]
        for g in (30, 25, 9, 10, 11, 12, 13, 14):
            steps += ["hit:%d" % g, "drive:8"]
        full = self.make("full.bin", *steps)
        said = bench.sim(*(hit + ["key:C", "pump:300", "failwrites:3:6", "key:Y", "pump:500", "key:e", "pump:300", "drive:6"] + log),
                         image=full)[0]
        self.assertIn(b"IMPACT #9: recording to slot 2", said)
        self.assertIn(b"impacts: CLEAR FAILED", said)
        self.assertIn(b"impacts: 5 of 8 slots used", said)
        self.assertEqual(self.impact_column(said)[-1], "")

    def test_a_level_calibration_that_cannot_be_read_is_not_written_over(self):
        def numbers(image):     # the record numbers in the two calibration slots (FRAM_ADDR_IMUCAL in config.h)
            return [struct.unpack_from("<I", read(image), 0x0240 + 32 * slot)[0] for slot in (0, 1)]
        chip = self.make("cal.bin", "calsave", "pump:50", image=self.chip())
        self.assertEqual(numbers(chip), [0, 1])
        self.assertIn(b"IMU: level calibration restored", bench.sim("pump:1", image=chip)[0])
        last = self.at_power_up(chip)[0] - 2        # its slot is the last thing a power-up reads
        after = self.path("after.bin")
        # it fails three times: asked again, and there it is. A LEVEL SET then goes to the other slot, as number 2
        said = bench.sim("calsave", "pump:50", image=chip, save=after, boot_fail="%d:3" % last)[0]
        self.assertIn(b"IMU: level calibration restored", said)
        self.assertNotIn(b"NOT saved", said)
        self.assertEqual(numbers(after), [2, 1])
        # and three times more: no record was found and one could not be read, so the number a new one has to
        # outrank is not known. Saved as number 1 it would lose to an older record at the next power-up.
        said = bench.sim("calsave", "pump:50", image=chip, save=after, boot_fail="%d:6" % last)[0]
        self.assertIn(b"IMU: WARNING the level calibration records could not be read at power-up. A LEVEL SET done in "
                      b"this power-up holds until the gauge is switched off, and is not saved", said)
        self.assertIn(b"IMU: no level calibration", said)
        self.assertIn(b"IMU: level calibration NOT saved - the chip's calibration records could not be read at power-up", said)
        self.assertEqual(read(after), read(chip))
        self.assertIn(b"IMU: level calibration restored", bench.sim("pump:1", image=after)[0])

    def test_a_second_look_at_the_level_calibration_takes_nothing_away(self):
        # The second look began from nothing: the record the first look HAD read was dropped, and if the second
        # look then got only the other slot, the OLDER calibration was restored - without a word.
        def numbers(image):
            return [struct.unpack_from("<I", read(image), 0x0240 + 32 * slot)[0] for slot in (0, 1)]
        # LEVEL SET twice: with the gauge 10 degrees nose-up, then level. The newer record is in slot 0.
        chip = self.make("cal2.bin", "calsave:10", "pump:50", "calsave", "pump:50", image=self.chip())
        self.assertEqual(numbers(chip), [2, 1])
        level = b"IMU: level calibration restored (mounting 0.0 deg nose-up"
        self.assertIn(level, bench.sim("pump:1", image=chip)[0])
        last = self.at_power_up(chip)[0] - 2        # the older record's slot is the last thing a power-up reads
        after = self.path("after.bin")
        # The older one cannot be read, in either look. The newer one stands; the gauge says that one was not
        # read; and a LEVEL SET then outranks both.
        said = bench.sim("calsave", "pump:50", image=chip, save=after, boot_fail="%d:6" % last)[0]
        self.assertIn(level, said)
        self.assertIn(b"IMU: WARNING one of the two level calibration records could not be read at power-up - the "
                      b"calibration in use may not be the latest. Switching the gauge off and on reads them again", said)
        self.assertNotIn(b"NOT saved", said)
        self.assertEqual(numbers(after), [2, 3])
        # Only the slot that could not be read is asked again. (Both were: with the newer record in slot 1, a
        # failure of ITS second read left the older one.)
        newest = self.make("cal3.bin", "calsave:20", "pump:50", image=chip)
        self.assertEqual(numbers(newest), [2, 3])
        last = self.at_power_up(newest)[0] - 2
        said = bench.sim("pump:1", image=newest, boot_fail=["%d:3" % (last - 2), "4:3"])[0]
        self.assertIn(b"IMU: level calibration restored (mounting 20.0 deg nose-up", said)
        self.assertNotIn(b"IMU: WARNING", said)
        # The newer one cannot be read, in either look: the older is used - and the gauge says that it may be.
        said = bench.sim("pump:1", image=newest, save=after, boot_fail="%d:6" % last)[0]
        self.assertIn(level, said)
        self.assertIn(b"the calibration in use may not be the latest", said)
        self.assertEqual(read(after), read(newest))

    def test_the_last_reads_of_a_power_up_do_not_cost_the_chip(self):
        # Eight failures in a row and the gauge gives the chip up for the rest of the power-up: no black box, no fuel
        # memory. The level calibration is the last thing a power-up reads, and nothing touches the bus for a while after
        # it. Two slots of three tries, looked at twice, made up those eight: a bus dead for 30 ms at that moment cost the
        # whole run its records. Then the second look was left out where it could be the one - and the count stood at six:
        # the next two failures, hours later, ended the chip.
        chip = self.make("cal2.bin", "calsave:10", "pump:50", "calsave", "pump:50", image=self.chip())
        first = self.at_power_up(chip)[0] - 4       # where the first of the two calibration slots is read
        restored = b"IMU: level calibration restored (mounting 0.0 deg nose-up"
        run = ["drive:6", "key:i", "pump:300"]
        records = int(info(bench.sim(*run, image=chip)[0])["records"])
        for start in range(first - 4, first + 4):   # (from the last two fuel slots on: their failures count as well)
            for ms in (4, 12, 22, 30, 60, 400):
                said = bench.sim(*run, image=chip, boot_down="%d:%d" % (start, ms))[0]
                self.assertNotIn(b"giving up on the chip", said, (start, ms))
                now = info(said)
                self.assertEqual((now["present"], now["mounted"], int(now["records"])), ("1", "1", records), (start, ms))
                if ms <= 30:                        # waited out: the newer record is read, by one look or the other
                    self.assertIn(restored, said, (start, ms))
                if ms <= 12:                        # ...and so is the older
                    self.assertNotIn(b"IMU: WARNING", said, (start, ms))
        said = bench.sim(*run, image=chip, boot_down="%d:400" % first)[0]
        self.assertIn(b"IMU: WARNING the level calibration records could not be read at power-up", said)
        # What failed there is not held against the chip later on: it takes eight new failures to give it up.
        for ms in (22, 30, 400):
            steps = ["idle:3", "fail:7", "drive:6", "fail:0", "drive:4", "key:i", "pump:300"]
            said = bench.sim(*steps, image=chip, boot_down="%d:%d" % (first, ms))[0]
            self.assertNotIn(b"giving up on the chip", said, ms)
            self.assertEqual(info(said)["present"], "1", ms)
        self.assertIn(b"giving up on the chip", bench.sim("idle:3", "fail:8", "drive:6", image=chip)[0])

    def test_a_level_set_that_is_not_saved_says_so(self):
        # A power-up that runs without the chip - left alone after a read that failed, or not answering - printed
        # "IMU: no level calibration", the roll screen asked for a LEVEL SET, and the LEVEL SET was dropped without
        # a line: after the next power-up the old calibration was back.
        chip = self.make("cal.bin", "calsave", "pump:50", image=self.chip())
        after = self.path("after.bin")
        for fail in ("2:3", "0:3"):         # the header cannot be read; the chip does not answer at all
            said = bench.sim("calsave", "pump:300", image=chip, save=after, boot_fail=fail)[0]
            self.assertIn(b"IMU: the level calibration on the memory chip was not read - the chip is not in use in this "
                          b"power-up", said, fail)
            self.assertIn(b"IMU: level calibration NOT saved - the memory chip is not in use in this power-up. It holds "
                          b"until the gauge is switched off; do the LEVEL SET again after the next power-up", said, fail)
            self.assertEqual(read(after), read(chip), fail)
        # ...and one that is saved says nothing of the kind
        said = bench.sim("calsave", "pump:300", image=chip)[0]
        self.assertNotIn(b"NOT saved", said)
        self.assertNotIn(b"was not read", said)

    def test_a_capture_header_that_cannot_be_read_is_not_an_empty_slot_in_the_lists(self):
        # 'e' and 'E' took "this header could not be read" for "nothing there": a chip with a capture answered
        # "none stored", a dump ended "done" with no rows - or went by the slot's older header copy and gave a
        # finished capture out as cut short, 72 rows less, and "done".
        chip = self.make("multi.bin", "clock:17:00:00", "imu:0.3,-0.1", "drive:4", "hit:9", "drive:8", "hit:15", "drive:8",
                         image=self.chip())
        listed = bench.sim("key:e", "pump:600", image=chip)[0]
        self.assertIn(b"impacts: 3 of 8 slots used", listed)
        dumped = bench.sim("key:E", "pump:8000", image=chip)[0]
        self.assertIn(b"impacts: dump done", dumped)
        self.assertEqual(dumped.count(b"\n3,"), 1200)
        # three tries that fail: the slot is named, the others are listed, and the list says it is not complete
        said = bench.sim("fail:3", "key:e", "pump:600", "key:e", "pump:600", image=chip)[0]
        self.assertEqual(said.count(b"Send 'e' again"), 1)
        first, second = said.split(b"Send 'e' again")
        self.assertIn(b"impact slot 0: could not be read", first)
        self.assertIn(b"impacts: READ ERROR - 1 of 8 slots could not be read, so this list is not complete", first)
        self.assertNotIn(b"impact 1 (slot 0)", first)             # not from its other header copy
        self.assertNotIn(b"INCOMPLETE", first)
        self.assertNotIn(b"none stored", first)
        self.assertIn(b"impact 2 (slot 1): complete", first)
        self.assertIn(b"impact 1 (slot 0): complete", second)     # asked again: all there
        self.assertIn(b"impacts: 3 of 8 slots used", second)
        # ...and a dump ends, and says why, where it said "done"
        for steps in (("key:E", "fail:6", "pump:8000"), ("key:E", "failafter:0:3", "pump:8000")):
            said = bench.sim(*steps, image=chip)[0]
            self.assertIn(b"impacts: dump ABORTED (read error)", said, steps)
            self.assertNotIn(b"impacts: dump done", said, steps)
            self.assertNotIn(b"INCOMPLETE", said, steps)
        # with the chip given up on while it listed, sending 'e' again is no help before the next power-up
        said = bench.sim("fail:1000", "key:e", "pump:900", image=chip)[0]
        self.assertIn(b"giving up on the chip", said)
        self.assertIn(b"so this list is not complete. Switch the gauge off and on, then send 'e' again", said)
        # one or two tries that fail are not seen at all
        for step in ("fail:1", "fail:2"):
            self.assertEqual(bench.sim(step, "key:e", "pump:600", image=chip)[0], listed, step)
            self.assertEqual(bench.sim("key:E", step, "pump:8000", image=chip)[0], dumped, step)

    def test_a_clear_that_fails_forgets_nothing_it_did_not_erase(self):
        # C then Y, and the first write does not read back: the clear stops there. The slots it never got to were
        # struck from the gauge's own list all the same. 'e' (which reads the chip) listed the captures, 'E' said
        # "none stored", and the next impact was written over the first of them.
        chip = self.make("multi.bin", "clock:17:00:00", "imu:0.3,-0.1", "drive:4", "hit:9", "drive:8", "hit:15", "drive:8",
                         "hit:11", "drive:8", image=self.chip())
        said = bench.sim("imu:0.3,-0.1", "key:C", "pump:300", "failwrites:3", "key:Y", "pump:500", "key:e", "pump:600",
                         "key:E", "pump:9000", "drive:2", "hit:7.0", "drive:8", "key:e", "pump:600", image=chip)[0]
        self.assertIn(b"impacts: CLEAR FAILED", said)
        self.assertIn(b"impacts: 4 of 8 slots used", said)
        self.assertIn(b"impacts: dumping 4 capture(s)", said)
        self.assertIn(b"impacts: dump done", said)
        self.assertNotIn(b"none stored", said)
        self.assertIn(b"IMPACT #5: recording to slot 4", said)    # a free slot - not on top of capture 1
        self.assertIn(b"impact 1 (slot 0): complete", said.split(b"IMPACT #5: stored")[1])
        self.assertIn(b"impacts: 5 of 8 slots used", said)
        self.assertIn(b"impacts: CLEAR FAILED - a write did not read back: captures may still be on the chip ('e' lists "
                      b"what is there). Send C then Y again", said)
        # a clear cut short later forgets what it did erase, and no more
        # (two header copies a slot: four writes go through, then one fails its three tries)
        said = bench.sim("key:C", "pump:300", "failwrites:3:4", "key:Y", "pump:500", "key:e", "pump:600", image=chip)[0]
        self.assertIn(b"impacts: CLEAR FAILED", said)
        listed = said.split(b"CLEAR FAILED")[1]
        self.assertNotIn(b"impact 1 (slot 0)", listed)
        self.assertNotIn(b"impact 2 (slot 1)", listed)
        self.assertIn(b"impact 3 (slot 2): complete", listed)
        self.assertIn(b"impact 4 (slot 3): complete", listed)
        self.assertIn(b"impacts: 2 of 8 slots used", listed)
        # The usual way for it to fail is a bus that is dead: the chip has then been given up on, and neither 'e' nor another
        # C and Y would be answered. It said "send C then Y again" all the same.
        said = bench.sim("key:C", "pump:300", "fail:1000", "key:Y", "pump:500", "fail:0", "key:e", "pump:300", image=chip)[0]
        self.assertIn(b"giving up on the chip", said)
        self.assertIn(b"impacts: CLEAR FAILED - the chip has stopped answering: captures may still be on it. Switch the gauge "
                      b"off and on, look with 'e', then send C then Y again", said)
        self.assertNotIn(b"a write did not read back", said)
        # and one that works clears, as ever
        said = bench.sim("key:C", "pump:300", "key:Y", "pump:500", "key:e", "pump:600", "key:E", "pump:600", image=chip)[0]
        self.assertIn(b"impacts: all captures cleared", said)
        self.assertIn(b"impacts: none stored - nothing to dump", said)

    def test_a_format_that_stops_half_way_is_done_again_at_the_next_power_up(self):
        # The header used to be written first: a format cut short left a chip that looked formatted, with the old
        # log pointer (the old log back in full, and nothing said) or old fuel records still on it.
        chip = self.chip()
        fmt = ["key:X", "pump:300", "key:Y"]
        said, notes = bench.sim(*(fmt + ["pump:500"]), image=chip)
        transfers = self.count(notes, "i2c transfers") - self.at_power_up(chip)[0]
        half, other = self.path("half.bin"), self.path("other.bin")
        tail = ["pump:500", "key:i", "pump:300", "key:l", "pump:300"]
        for k in range(transfers):      # the bus goes away for good at this transfer of the format
            said = bench.sim(*(fmt + ["failafter:%d:400" % k] + tail), image=chip, save=half)[0]
            self.assertIn(b"FRAM: FORMAT FAILED", said, k)
            now = info(said)
            self.assertEqual((now["present"], now["mounted"], now["standdown"]), ("0", "0", "format"), k)
            self.assertIn(b"FRAM: not available - the format could not be completed (writes did not read back) - and "
                          b"the chip has since stopped answering. Switch the gauge off and on, then try again", said, k)
            again = bench.sim("key:i", "pump:300", "key:f", "pump:600", image=half, save=other)[0]
            if k < 3:                   # (two transfers read the header, for its format count.) The write that
                                        # strikes it out never reached the chip: all is as it was
                self.assertEqual(read(half), read(chip))
                self.assertIn(b"FRAM: mounted - log resumes at seq", again)
                continue
            if k < transfers - 2:       # no valid header on the chip: formatted, from the start
                self.assertIn(b"FRAM: the last format was not finished - doing it again", again, k)
                self.assertIn(b"FRAM: formatted - log holds 2210 records", again, k)
            else:                       # (the header - the last write - is on the chip; it was its read-back
                                        # that failed. The format is whole, and is mounted as one)
                self.assertIn(b"FRAM: mounted - log resumes at seq 1 (0/2210 records), session 1", again, k)
            # the chip's count of its formats is the one this format was to leave: the decoder goes by it
            # when it weighs whether an older log lies around
            self.assertEqual(blackbox.Image(read(other)).format_count, 2, k)
            self.assertIn(b"FRAM: no impact captures yet", again, k)
            self.assertNotIn(b"Fuel calc restored", again, k)
            self.assertEqual((info(again)["mounted"], info(again)["records"], info(again)["standdown"]), ("1", "0", "no"), k)
            self.assertEqual(blackbox.Image(read(other)).history, [], k)
        # The first power-up of this firmware on a chip from the one before (record layout 4), cut short the
        # same way: the next power-up used to take the old layout's log pointer for the new log's.
        v4 = self.path("v4")
        os.mkdir(v4)
        with open(os.path.join(v4, "v4.txt"), "wb") as f:
            f.write(gzip.decompress(read(V4_CAPTURE)))
        self.tool("parse", os.path.join(v4, "v4.txt"), "-o", v4)
        old = [os.path.join(v4, name) for name in os.listdir(v4) if name.endswith(".bin")]
        self.assertEqual(len(old), 1, os.listdir(v4))
        for k in (20, 55, 90):
            said = bench.sim("key:i", "pump:300", image=old[0], save=half, boot_fail="%d:400" % k)[0]
            self.assertIn(b"FRAM: WARNING the format could not be completed (writes did not read back)", said, k)
            again = bench.sim("key:i", "pump:300", image=half)[0]
            self.assertIn(b"FRAM: the last format was not finished - doing it again", again, k)
            self.assertIn(b"FRAM: formatted - log holds 2210 records", again, k)
            self.assertEqual(info(again)["records"], "0", k)

    def test_a_format_is_read_back(self):
        chip = self.chip()
        fmt = ["key:X", "pump:300", "key:Y"]
        clean, other = self.path("clean.bin"), self.path("other.bin")
        said, notes = bench.sim(*(fmt + ["pump:500"]), image=chip, save=clean)
        self.assertIn(b"FRAM: format complete", said)
        self.assertEqual(blackbox.Image(read(clean)).history, [])
        transfers = self.count(notes, "i2c transfers") - self.at_power_up(chip)[0]
        self.assertGreater(transfers, 100)      # every write of it, and its read-back
        for k in range(transfers):
            for n in (1, 2):                    # one transfer of it fails, or two in a row
                again = bench.sim(*(fmt + ["failafter:%d:%d" % (k, n), "pump:500"]), image=chip, save=other)[0]
                self.assertEqual(again, said, (k, n))
                self.assertEqual(read(other), read(clean), (k, n))
        # a write that fails every time it is sent: said, and the chip is not used again before the next power-up
        tail = ["pump:500", "key:i", "pump:300", "key:l", "pump:300"]
        said = bench.sim(*(fmt + ["failwrites:3"] + tail), image=chip, save=other)[0]
        why = b"the format could not be completed (writes did not read back)"
        self.assertIn(b"FRAM: WARNING " + why, said)
        self.assertIn(b"FRAM: FORMAT FAILED - switch the gauge off and on. It then formats the chip by itself; "
                      b"if the old log is still there instead, send X then Y again", said)
        self.assertNotIn(b"format complete", said)
        self.assertEqual((info(said)["present"], info(said)["mounted"], info(said)["standdown"]), ("1", "0", "format"))
        self.assertIn(b"FRAM: not available - " + why, said)
        # (the first write of a format strikes the header out. It was this one that took no write: the chip
        # is as it was, and the next power-up finds the old log on it)
        self.assertEqual(read(other), read(chip))
        self.assertEqual(info(bench.sim("key:i", "pump:300", image=other)[0]), info(bench.sim("key:i", "pump:300", image=chip)[0]))
        later = self.path("later.bin")
        bench.sim(*(fmt + ["failwrites:3"] + tail + ["imu:0.3,-0.1", "alarm:20", "hit:12.3", "drive:8"]), image=chip, save=later)
        self.assertEqual(read(later), read(other))
        # ... and the same for the impact captures cleared by themselves
        said = bench.sim("key:C", "pump:300", "failwrites:3", "key:Y", "pump:500", image=chip)[0]
        self.assertIn(b"impacts: CLEAR FAILED", said)
        self.assertNotIn(b"all captures cleared", said)
        said = bench.sim("key:C", "pump:300", "failwrites:1", "key:Y", "pump:500", "key:e", "pump:600", image=chip)[0]
        self.assertIn(b"impacts: all captures cleared", said)


class Grab(SimCase):
    ALLOWED_KEYS = {b"i", b"l", b"r", b"f", b"q"}

    def grab(self, gauge, wire=None, expect=0, args=()):
        out_dir = self.path("grab")
        with bench.Bench(gauge, wire=wire) as b:
            done = subprocess.run([sys.executable, TOOL, "grab", "-p", b.path, "-o", out_dir, "--name", "t"]
                                  + list(args), stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=120)
        self.bench = b
        out, err = done.stdout.decode(), done.stderr.decode()
        self.assertEqual(done.returncode, expect, out + err)
        # whatever happened, the tool kept to the rules of the console
        keys = b.keys()
        self.assertLessEqual({k for _t, k in keys}, self.ALLOWED_KEYS, keys)
        if len(keys) > 1:
            self.assertGreaterEqual(b.closest_keys(), 0.1, keys)
        return out, err

    def saved(self, ext):
        path = self.path("grab/t." + ext)
        return read(path) if os.path.exists(path) else None

    def serve(self, image, *steps):
        self.after = self.path("after.bin")
        return bench.SimGauge(["--image", image, "--save", self.after, "clock:16:30:00"] + list(steps) + ["serve"])

    def test_grab_saves_the_impact_captures(self):
        image = self.make("hit.bin", "clock:10:00:00", "imu:0.3,-0.1", "drive:4", "hit:12.3", "drive:8")
        out, _err = self.grab(self.serve(image))
        img = blackbox.Image(self.saved("bin"))
        self.assertEqual([c.id for c in img.captures], [1])
        self.assertEqual(read(self.path("grab/t-impacts.csv")).decode(), img.impacts_csv())
        self.assertIn(self.path("grab/t-impacts.csv"), out.split("Saved: ")[1].split("\n")[0])
        self.assertIn("impact captures: 1 of 8 slots used", out)
        self.assertIn("  impact 1 (slot 0): complete, 100/100 blocks, session 1 at 10:00:0", out)
        # a second grab into the same folder takes another name for all four files
        os.rename(self.path("grab/t.txt"), self.path("grab/moved.txt"))
        os.rename(self.path("grab/t.csv"), self.path("grab/moved.csv"))
        os.rename(self.path("grab/t.bin"), self.path("grab/moved.bin"))
        self.grab(self.serve(image))
        self.assertTrue(os.path.exists(self.path("grab/t-2-impacts.csv")))
        self.assertFalse(os.path.exists(self.path("grab/t.txt")))

    def test_grab_says_when_the_gauge_has_stopped_recording_by_itself(self):
        # A parked car with an alarm up, on for longer than the engine-off allowance: the recorder has stopped.
        # The grab says so, takes everything, and adds no record to the chip.
        blank = self.make("blank.bin", "clock:09:00:00")
        out, err = self.grab(self.serve(blank, "parked:330"))
        self.assertIn("has stopped recording by itself", err)      # (the progress lines go to stderr)
        self.assertNotIn("is recording right now", out + err)
        self.assertEqual(self.saved("csv").count(b"\n") - 1, 300)
        self.assertEqual(blackbox.Image(read(self.after)).csv(), self.saved("csv").decode())
        self.assertIn("Cross-check: the chip image decodes to exactly the gauge's CSV.", out)

    def test_grab_of_a_full_ring_with_a_record_written_as_the_power_went(self):
        # On a full ring the next record goes into the slot of the oldest one. Written but never counted,
        # it leaves the gauge's own dump one record short of its count - with nothing damaged.
        full = self.make("full.bin", "clock:10:00:00", "alarm:3400", WHOLE, "alarm:3")
        out, err = self.grab(self.serve(full))
        self.assertIn("The gauge counts 2210 records and its own dump shows 2209: nothing is damaged. Its memory "
                      "was full, so the record written as the power went (#3400) took the slot of the oldest "
                      "one, which is gone.", out)
        self.assertNotIn("history is broken", out + err)
        self.assertIn("From the chip image: record #3400, written as the power went", out)
        self.assertEqual(self.saved("csv").count(b"\n") - 1, 2210)

    def test_grab(self):
        car = self.car()
        out, err = self.grab(self.serve(car))
        truth = firmware_csv(self.dump(car))
        self.assertEqual(self.saved("csv").decode(), truth)
        self.assertEqual(self.saved("bin"), read(car))
        self.assertEqual(read(self.after), read(car))           # the gauge's chip is as it was
        self.assertIn("Cross-check: the chip image decodes to exactly the gauge's CSV.", out)
        self.assertIn("Gauge clock 16:30:0", out)
        self.assertIn("in 2 session(s)", out)
        capture = self.saved("txt")
        self.assertTrue(capture.startswith(b"#HOST tool=blackbox.py"))
        parser = blackbox.parse_capture(capture)                # the capture alone remakes both files
        self.assertEqual(blackbox.csv_text(parser.best_csv()), truth)
        self.assertEqual(parser.best_image()[0], read(car))
        self.assertIn("gauge_minus_host_s", parser.host)
        self.assertIn(b"fuel slots", capture)

    def test_grab_while_the_debug_text_is_running(self):
        car = self.car()
        gauge = bench.SimGauge(["--image", car, "serve"])       # debug block every second
        out, _ = self.grab(gauge)
        self.assertEqual(self.saved("csv").decode(), firmware_csv(self.dump(car)))
        self.assertEqual(self.saved("bin"), read(car))

    def test_a_full_ring(self):
        image = self.make("round.bin", "clock:10:00:00", "alarm:3400")
        out, _ = self.grab(self.serve(image))
        self.assertEqual(self.saved("csv").decode(), firmware_csv(self.dump(image)))
        self.assertEqual(self.saved("csv").count(b"\n"), blackbox.CAPACITY + 1)
        self.assertEqual(self.saved("bin"), read(image))

    def test_an_empty_log(self):
        out, _ = self.grab(bench.SimGauge(["serve"]))
        self.assertEqual(self.saved("csv").decode(), blackbox.CSV_HEADER + "\n")
        self.assertIn("The log is empty.", out)

    def test_damage_on_the_wire_is_noticed_and_asked_for_again(self):
        car = self.car()
        state = {"csv": False, "raw": False}

        def wire(to_host, data, b):
            if to_host and not state["csv"] and b",0x" in data:
                state["csv"] = True
                return data.replace(b",0x", b",0y", 1)          # one character of one row
            if to_host and not state["raw"] and re.search(rb"\n[0-9A-F]{5}:[0-9A-F]{64}:", data):
                state["raw"] = True
                return data[:len(data) // 2]                    # half a read never arrives
            return data

        out, err = self.grab(self.serve(car), wire=wire)
        self.assertEqual(state, {"csv": True, "raw": True})
        self.assertIn("log: attempt 1 failed - the checksum does not match", err)
        self.assertIn("chip image: attempt 1 failed", err)
        self.assertEqual(self.saved("csv").decode(), firmware_csv(self.dump(car)))
        self.assertEqual(self.saved("bin"), read(car))
        self.assertIn("Cross-check", out)

    def test_an_image_pieced_together_when_no_attempt_is_clean(self):
        car = self.car()
        seen = {"attempt": 0}

        def wire(to_host, data, b):
            if to_host and b"#BBX RAW BEGIN" in data:
                seen["attempt"] += 1
                seen["lines"] = 0
            if to_host and seen["attempt"]:
                seen["lines"] = seen.get("lines", 0) + data.count(b"\n")
                hole = 500 * seen["attempt"]                    # a different hole each time
                if hole < seen["lines"] < hole + 200 and b"#BBX" not in data:
                    return b""
            return data

        out, err = self.grab(self.serve(car), wire=wire, args=["--attempts", "2"])
        self.assertIn("put together from the good lines of 2 attempts", err)
        self.assertEqual(self.saved("bin"), read(car))
        self.assertIn("put together from several attempts", out)

    def test_never_clean_is_said_plainly(self):
        car = self.car()

        def wire(to_host, data, b):
            return data.replace(b",0x", b",0y") if to_host else data

        out, err = self.grab(self.serve(car), wire=wire, expect=2)
        self.assertEqual(err.count("failed - the checksum does not match"), 3)
        self.assertEqual(self.saved("bin"), read(car))          # the image came through...
        self.assertIn("No intact CSV dump: the log is decoded from the chip image", out)
        # ...so the log saved is its decode, record by record - never the CSV that failed
        self.assertEqual(self.saved("csv").decode(), firmware_csv(self.dump(car)))
        self.assertNotIn(b",0y", self.saved("csv"))
        self.assertIn("Only part of it came out intact", err)

    def test_unplugged_half_way(self):
        car = self.car()

        def wire(to_host, data, b):
            if to_host and b.to_host > 150000:                  # well into the chip image
                b.unplug()
                return b""
            return data

        out, err = self.grab(self.serve(car), wire=wire, expect=2)
        self.assertIn("the gauge went away", err)
        self.assertEqual(self.saved("csv").decode(), firmware_csv(self.dump(car)))
        self.assertIsNone(self.saved("bin"))
        self.assertIn(b"#BBX RAW BEGIN", self.saved("txt"))     # what did arrive is kept

    def test_a_lost_key_is_not_waited_on_for_minutes(self):
        # The gauge's once-a-second status text carries on when a key never arrives.
        # Bytes are not progress: the tool has to notice that no dump began.
        car = self.car()
        seen = {"l": 0}

        def wire(to_host, data, b):
            if not to_host and data == b"l":
                seen["l"] += 1
                if seen["l"] == 1:
                    return b""
            return data

        started = time.monotonic()
        out, err = self.grab(self.serve(car), wire=wire)
        self.assertLess(time.monotonic() - started, 30)
        self.assertIn("log: attempt 1 failed", err)
        self.assertEqual(self.saved("csv").decode(), firmware_csv(self.dump(car)))
        self.assertEqual(self.saved("bin"), read(car))

    def test_what_is_asked_for_and_where_it_goes(self):
        car = self.car()
        out, err = self.grab(self.serve(car), args=["--no-raw"])
        self.assertEqual([k for _t, k in self.bench.keys()], [b"i", b"l", b"f"])
        self.assertIsNone(self.saved("bin"))
        # a folder that cannot be written to is found out before the gauge is asked anything
        locked = self.path("locked")
        os.mkdir(locked)
        os.chmod(locked, 0o500)
        self.addCleanup(os.chmod, locked, 0o700)
        if not os.access(locked, os.W_OK):                      # (root writes anywhere)
            with bench.Bench(self.serve(car)) as b:
                done = subprocess.run([sys.executable, TOOL, "grab", "-p", b.path, "-o", locked],
                                      stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=60)
            self.assertEqual(done.returncode, 1)
            self.assertIn("cannot write files into", done.stderr.decode())
            self.assertEqual(b.keys(), [])
        _, err = self.tool("grab", "-p", "/dev/null", "--attempts", "0", expect=2)
        self.assertIn("must be 1 or more", err)

    def test_nothing_on_the_port(self):
        out, err = self.grab(bench.FakeGauge({}), expect=1)
        self.assertIn("does not answer", err)
        self.assertIn("12 V", err)
        self.assertFalse(os.path.exists(self.path("grab")))
        self.assertEqual({k for _t, k in self.bench.keys()}, {b"i"})

    def test_a_gauge_on_the_previous_firmware(self):
        legacy = read(LEGACY_CAPTURE)
        dump = legacy[legacy.index(b"log: scanning ring"):legacy.index(b"log: dump done") + 16]
        helptext = (b"FRAM console:  l = dump black box as CSV   f = show fuel slots\r\n"
                    b"               X then Y = FORMAT (erases fuel record + log)   q = abort dump\r\n")
        gauge = bench.FakeGauge({b"i": helptext, b"l": dump, b"r": helptext, b"q": helptext},
                                chatter=b"[SCRN] draw max 2140us, skipped=0\r\n")
        out, err = self.grab(gauge)
        self.assertIn("older firmware", err)
        self.assertIn("NOT VERIFIED", out)
        self.assertEqual(self.saved("csv").decode(), blackbox.Image(read(LEGACY_IMAGE)).csv(strict=True))
        self.assertIsNone(self.saved("bin"))
        self.assertNotIn(b"r", {k for _t, k in self.bench.keys()})

    def test_previous_firmware_with_nothing_logged(self):
        helptext = b"FRAM console:  l = dump black box as CSV   f = show fuel slots\r\n"
        gauge = bench.FakeGauge({b"i": helptext, b"l": b"log: empty - nothing to dump\r\n"})
        out, err = self.grab(gauge)
        self.assertEqual(self.saved("csv").decode(), blackbox.CSV_HEADER + "\n")
        self.assertIn("The log is empty.", out)

    def test_a_gauge_that_could_not_read_its_chip_at_power_up(self):
        # the real thing: the header fails to read three times over, and the gauge leaves the chip alone
        car = self.car()
        gauge = bench.SimGauge(["--image", car, "--save", self.path("after.bin"), "--boot-fail", "2:3", "serve"])
        out, err = self.grab(gauge, expect=1)
        self.assertIn("could not read its memory chip (FRAM) when it was switched on", err)
        self.assertIn("nothing on it was changed. Switch the gauge off and on, then grab again", err)
        self.assertIn("the fuel figure on the chip is not kept up", err)     # what such a power-up costs besides
        self.assertNotIn("there is no log to read", err)
        self.assertEqual({k for _t, k in self.bench.keys()}, {b"i"})
        self.assertEqual(read(self.path("after.bin")), read(car))
        # ... and with no chip at all it is still said as that
        gauge = bench.SimGauge(["--image", car, "--boot-fail", "0:3", "serve"])
        out, err = self.grab(gauge, expect=1)
        self.assertIn("FRAM is not available - there is no log to read", err)
        # a format that did not complete is another matter: that chip has been written to
        gauge = bench.SimGauge(["--image", car, "key:X", "pump:300", "key:Y", "failwrites:3", "pump:500", "serve"])
        out, err = self.grab(gauge, expect=1)
        self.assertIn("a format of the gauge's memory chip (FRAM) did not complete", err)
        self.assertIn("it then formats the chip again by itself. If it does not - the old log is back - format again "
                      "(X, then Y, on its console)", err)
        self.assertNotIn("nothing on it was changed", err)
        self.assertNotIn("stopped answering", err)
        # ... mostly because the bus went away, and then the gauge has given up on the chip as well (present=0):
        # still a format that failed, not a gauge without a chip
        gauge = bench.SimGauge(["--image", car, "key:X", "pump:300", "key:Y", "failafter:20:400", "pump:500", "serve"])
        out, err = self.grab(gauge, expect=1)
        self.assertIn("a format of the gauge's memory chip (FRAM) did not complete", err)
        self.assertIn("and the chip has stopped answering since", err)
        self.assertNotIn("FRAM is not available", err)
        # A status line that does not say which it was (the firmware of a few commits only): neither is claimed.
        said = bench.sim("key:i", "pump:300", image=car, boot_fail="2:3")[0]
        line = [x for x in said.split(b"\n") if x.startswith(b"#BBX INFO")][-1].replace(b" standdown=read", b"")
        self.assertNotIn(b"standdown", line)
        gauge = bench.FakeGauge({b"i": line + b"\n", b"l": b"FRAM: not available\r\n"})
        out, err = self.grab(gauge, expect=1)
        self.assertIn("has left its memory chip (FRAM) alone since it was switched on: a read of it failed then, or a "
                      "format did not complete - this firmware does not say which", err)
        self.assertNotIn("nothing on it was changed", err)
        # A terminal log of such a gauge has no dump in it - and has the gauge's own words for why.
        log = self.path("console.txt")
        with open(log, "wb") as f:
            f.write(bench.sim("key:i", "pump:300", "key:X", "pump:300", "key:Y", "failwrites:3", "pump:500", "key:l",
                              "pump:300", image=car)[0])
        _out, err = self.tool("show", log, expect=1)
        self.assertIn("nothing in it looks like a dump. The gauge's own words in it: \"FRAM: not available - the format "
                      "could not be completed (writes did not read back). Switch the gauge off and on, then try again\"", err)

    GIVEN_UP = ("the gauge's memory chip (FRAM) has stopped answering, and the gauge has given up on it until it is switched "
                "off and on again: nothing can be read from it now. Switch the gauge off and on, then grab again: if the "
                "chip answers then, what was recorded before is still on it")

    def test_a_chip_the_gauge_has_given_up_on(self):
        # In use at power-up, then eight failed transfers in a row: present=0, mounted=1. The tool called that "not
        # available - there is no log to read" and closed with "try again". Before the gauge's next power-up no try can
        # work - and after it the log is there.
        car, after = self.car(), self.path("after.bin")
        gauge = bench.SimGauge(["--image", car, "--save", after, "drive:5", "fail:100000", "drive:20", "serve"])
        _out, err = self.grab(gauge, expect=1)
        self.assertIn(self.GIVEN_UP, err)
        self.assertIn("calculated fuel is the one from when the chip went quiet", err)
        self.assertIn("switch the gauge off and on before you try again", err)
        self.assertNotIn("there is no log to read", err)
        self.assertEqual({k for _t, k in self.bench.keys()}, {b"i"})
        # The file it saved says the same when it is opened later. (It said "nothing in it looks like a dump".)
        _out, shown = self.tool("show", self.path("grab/t.txt"), expect=1)
        self.assertIn("By the gauge's status line in it: " + self.GIVEN_UP, shown)
        # And the advice is good: the next power-up reads the chip.
        records = int(info(bench.sim("key:i", "pump:300", image=after)[0])["records"])
        self.assertGreaterEqual(records, len(blackbox.Image(read(car)).csv().splitlines()) - 1)
        _out, err = self.grab(bench.SimGauge(["--image", after, "serve"]))
        self.assertIn("log: %d rows, checksum ok" % records, err)

    def test_a_chip_that_stops_answering_during_a_grab(self):
        # The status line was healthy when the grab began. Each dump then ends in a read error, until the gauge gives the
        # chip up; after that it answers every key "not available". The tool went on asking - and closed with "try again".
        car = self.car()
        rows = len(blackbox.Image(read(car)).csv().splitlines()) - 1
        log = 2 * (2 * rows + 1)        # the transfers of the log dump: each record is read twice, each read takes two
        gauge = bench.SimGauge(["--image", car, "failafter:%d:100000" % (log // 3), "serve"])
        _out, err = self.grab(gauge, expect=1)
        self.assertIn("log: attempt 1 failed - the gauge ended it with status 'read-error'", err)
        self.assertIn(self.GIVEN_UP, err)
        self.assertIn("switch the gauge off and on before you try again", err)
        self.assertNotIn(b"r", {k for _t, k in self.bench.keys()})      # the image is not asked for in vain
        # in the image, with the log already read: the log is kept
        # (with an alarm up, so that the gauge records between the dump and the status lines asked for after it)
        gauge = bench.SimGauge(["--image", car, "alarm:3", "failafter:%d:100000" % (log + 700), "serve"])
        out, err = self.grab(gauge, expect=2)
        self.assertRegex(err, r"log: \d+ rows, checksum ok")
        self.assertIn("chip image: attempt 1 failed - the gauge ended it with status 'read-error'", err)
        self.assertIn(self.GIVEN_UP, err)
        self.assertIn("Switch the gauge off and on, then try again for the rest", err)
        self.assertIn(".csv", out.split("Saved: ")[1].split("\n")[0])
        counts = [int(kv["records"]) for _n, kv in blackbox.parse_capture(read(self.path("grab/t-2.txt"))).infos]
        self.assertGreater(counts[-1], counts[0])                       # it did record...
        self.assertNotIn("its own dump reached only", out)              # ...and that is not held against the dump before it
        # a gauge that answers "not available" at once, by the firmware that gives no reason for it: one status line more
        # says what it is, and the key is not sent again and again
        said = bench.sim("key:i", "pump:300", image=car)[0]
        line = [x for x in said.split(b"\n") if x.startswith(b"#BBX INFO")][-1] + b"\n"
        answers = {b"i": line, b"l": b"FRAM: not available\r\n", b"r": b"FRAM: not available\r\n"}
        _out, err = self.grab(bench.FakeGauge(answers), expect=1)
        self.assertEqual([k for _t, k in self.bench.keys()], [b"i", b"l", b"i"])
        self.assertIn("the gauge says its FRAM is not available", err)
        self.assertIn("switch the gauge off and on before you try again", err)
        # one read that fails in all its tries is no reason to stop asking: the second try brings the log
        gauge = bench.SimGauge(["--image", car, "failafter:%d:3" % (log // 3), "serve"])
        _out, err = self.grab(gauge)
        self.assertIn("log: attempt 1 failed - the gauge ended it with status 'read-error'", err)
        self.assertIn("log: %d rows, checksum ok" % rows, err)

    def test_what_a_terminal_log_says_of_the_chip_is_from_its_last_power_up(self):
        # A terminal's log file with no dump in it: the tool quotes the gauge's own words for a chip it is not using - and
        # went on quoting them when a later power-up in the same file had the chip in use again.
        car = self.car()
        def shown(*parts):
            log = self.path("console.txt")
            with open(log, "wb") as f:
                f.write(b"".join(parts))
            return self.tool("show", log, expect=1)[1]
        unread = bench.sim("key:i", "pump:300", "key:l", "pump:300", image=car, boot_fail="2:3")[0]
        words = bench.sim("key:l", "pump:300", image=car, boot_fail="2:3")[0]           # (no status line in it)
        boot = bench.sim("pump:1500", image=car)[0]                                     # a power-up, and no key pressed
        well = bench.sim("key:i", "pump:300", image=car)[0]
        half = self.path("half.bin")
        failed = bench.sim("key:i", "pump:300", "key:X", "pump:300", "key:Y", "failafter:20:400", "pump:500", "key:l",
                           "pump:300", image=car, save=half)[0]
        again = bench.sim("pump:1500", image=half)[0]
        self.assertIn(b"FRAM: the last format was not finished - doing it again", again)
        quote = "The gauge's own words in it: \"FRAM: not available - the chip could not be read at power-up"
        self.assertIn(quote, shown(unread))
        self.assertIn("By the gauge's status line in it: the gauge could not read its memory chip (FRAM)", shown(unread))
        self.assertIn(quote, shown(words))
        self.assertIn(quote, shown(well, words))
        self.assertNotIn("By the gauge's status line", shown(well, words))              # that line is of the power-up before
        self.assertIn("\"FRAM: not available - the format could not be completed", shown(failed))
        for later in ((unread, boot), (unread, well), (words, well), (failed, again)):
            err = shown(*later)
            self.assertIn("nothing in it looks like a dump", err)
            self.assertNotIn("own words", err)
            self.assertNotIn("status line", err)
        # A terminal that attached after the lines of the second power-up had gone: the dump itself says that the chip is
        # read again. What the gauge said before it is not quoted against it.
        dump = bench.sim("key:l", "pump:9000", image=car)[0]
        dump = dump[dump.index(b"log: scanning ring"):].replace(b",0x", b",x", 1)       # (one row arrives damaged)
        for before in (words, unread, bench.sim("key:l", "pump:300", image=car, boot_fail="0:3")[0]):
            err = shown(before, dump)
            self.assertIn("log dump: ", err)
            self.assertNotIn("own words", err)
            self.assertNotIn("status line", err)
        # A chip given up on, in the gauge's words; no chip at all; and a capture slot that could not be read, which is
        # not about the chip.
        gone = bench.sim("drive:5", "fail:100000", "drive:20", "key:l", "pump:300", image=car)[0]
        self.assertIn("\"FRAM: not available - the chip has stopped answering (8 failed transfers in a row) and is given up "
                      "on until the gauge is switched off and on again\"", shown(gone))
        self.assertIn("\"FRAM: no response at 0x50", shown(bench.sim("pump:300", image=car, boot_fail="0:3")[0]))
        slot = bench.sim("key:e", "pump:300", image=car, boot_fail=["8:6", "56:6"])[0]
        self.assertIn(b"FRAM: WARNING impact capture slot 0 could not be read at power-up", slot)
        self.assertNotIn("own words", shown(slot))

    def test_previous_firmware_without_a_chip(self):
        gauge = bench.FakeGauge({b"i": b"FRAM: not available\r\n", b"l": b"FRAM: not available\r\n"})
        out, err = self.grab(gauge, expect=1)
        self.assertIn("FRAM is not available", err)
        self.assertIn("If this gauge has a memory chip, switch the gauge off and on, then grab again", err)
        self.assertIn("switch the gauge off and on before you try again", err)

    def test_the_gauge_is_recording_while_it_is_read(self):
        # An alarm is up, so the recorder runs at 1 Hz - except during a dump.
        car = self.car()
        gauge = bench.SimGauge(["--image", car, "--save", self.path("after.bin"), "clock:16:30:00",
                                "alarm:3", "serve"])
        out, _ = self.grab(gauge)
        csv = self.saved("csv").decode()
        img = blackbox.Image(self.saved("bin"))
        sent = blackbox.csv_text(blackbox.parse_capture(self.saved("txt")).best_csv())
        self.assertEqual(img.csv(strict=True)[:len(sent)], sent)  # the image: the CSV, and what came after
        self.assertEqual(csv, img.csv())                        # ...and the saved log has both
        if csv != sent:
            self.assertIn("logged after the CSV dump was taken", out)

    def test_a_full_ring_that_is_still_being_written(self):
        # Every record logged between the two dumps costs the image the oldest
        # one the CSV has: the saved log is the two put together.
        image = self.make("round.bin", "clock:10:00:00", "alarm:3400")
        gauge = bench.SimGauge(["--image", image, "clock:16:30:00", "alarm:3", "serve"])
        out, _ = self.grab(gauge)
        sent = blackbox.csv_text(blackbox.parse_capture(self.saved("txt")).best_csv())
        img = blackbox.Image(self.saved("bin"))
        seqs = [int(row.split(",")[0]) for row in self.saved("csv").decode().splitlines()[1:]]
        first, last = int(sent.splitlines()[1].split(",")[0]), img.history[-1].seq
        self.assertEqual(seqs, list(range(first, last + 1)))
        self.assertEqual(self.saved("csv").decode()[:len(sent)], sent)

    def test_the_record_written_as_the_power_went_is_in_the_saved_log(self):
        car = self.make("cut.bin", "clock:14:20:00", "drive:60", "alarm:5", WHOLE, "alarm:3")
        whole = blackbox.Image(read(car))
        self.assertIsNotNone(whole.tail)
        out, _ = self.grab(self.serve(car))                     # powered up with nothing to record
        self.assertEqual(self.saved("csv").decode(), whole.csv())
        self.assertEqual(blackbox.csv_text(blackbox.parse_capture(self.saved("txt")).best_csv()),
                         whole.csv(strict=True))                # the capture: what the gauge itself sent
        self.assertIn("record #%d, written as the power went" % whole.tail.seq, out)
        self.assertIn("The log stops with the engine turning (#%d at" % whole.tail.seq, out)

    def test_a_power_up_for_the_dump_is_told_from_the_outing(self):
        # A gauge fed on the bench has an alarm up (the dial reads open) and
        # records: the newest session in the log is then the dump's own.
        car = self.car()
        last = blackbox.Image(read(car)).history[-1]
        out, _ = self.grab(self.serve(car, "bench:20"))
        self.assertIn("The engine last turns in #%d at 15:02:56, session 2." % last.seq, out)
        self.assertIn("the engine never turned", out)
        self.assertRegex(out, r"then \d+ more record\(s\) with the engine stopped: \d+ in 1 later session")
        table = out[out.index("The engine last turns"):].splitlines()
        self.assertEqual(int(table[-2].split()[0]), last.seq)   # the table ends where the engine did


class Echo(SimCase):
    """A tty left in its default mode sends the gauge's own output back to it."""

    def test_an_echoing_tty_cannot_type_commands(self):
        car = self.car()
        after = self.path("after.bin")
        with bench.Bench(bench.SimGauge(["--image", car, "--save", after, "serve"]), raw=False) as b:
            fd = os.open(b.path, os.O_RDONLY | os.O_NOCTTY)     # "cat": reads, never touches termios
            heard, end = bytearray(), time.monotonic() + 3.5
            os.set_blocking(fd, False)
            while time.monotonic() < end:
                time.sleep(0.01)
                try:
                    heard += os.read(fd, 65536)
                except OSError:
                    pass
            os.close(fd)
        echoed = b"".join(data for _t, data in b.sent)
        self.assertGreater(len(echoed), 1000)                   # the tty really did echo...
        self.assertIn(b"[ECU ]", echoed)
        self.assertNotIn(b"FRAM console", heard)                # ...and the console took none of it
        self.assertNotIn(b"FORMAT", heard)
        self.assertNotIn(b"#BBX", heard)
        self.assertLess(len(heard), 20000)                      # three debug blocks, not a flood
        self.assertEqual(read(after), read(car))                # the chip is as it was


if __name__ == "__main__":
    unittest.main()
