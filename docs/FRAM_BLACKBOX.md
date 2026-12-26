# FRAM: fuel persistence, black-box flight recorder, impact captures

The gauge carries an Infineon **FM24V10** F-RAM: 128 KB, I2C, nonvolatile.
It does three jobs:

1. **Fuel record** - the calculated-fuel accumulators survive the kill
   switch. Saved every second they change, restored at boot bit-exactly.
2. **Black box** - a circular log of one snapshot per second-ish (all gauge
   fields + active warnings + g). The ECU's own log is the primary record;
   this is the backup that survives when that log is lost with the car in a
   hedge.
3. **Impact captures** - five seconds of high-g waveform around each hard
   hit, in eight slots of their own. See the section near the end.

It also keeps the IMU's level calibration (`IMU_SETUP.md`).

Code: `src/fram.h/.cpp` (chip driver, non-blocking write queue),
`src/fram_log.h/.cpp` (record formats, gating, console),
`src/fram_events.h/.cpp` (the impact captures). Constants: the FRAM section
of `src/config.h`.

## Why F-RAM (and why the design looks like this)

F-RAM writes commit **at bus speed** - no page buffers, no write-cycle
polling, no EEPROM-style 5 ms stalls - and endurance is 10^14 cycles, so
once-a-second writes for the car's whole life consume a rounding error of
its life. Two consequences shape everything here:

* **Wear leveling is unnecessary.** Slots rotate for *atomicity*, not wear.
* **The only failure that matters is power dying mid-write** (the kill
  switch). Every record carries a sequence number + CRC-16, consecutive
  writes land in different slots, and recovery is always "newest copy whose
  CRC passes." A record that was mid-write when power died loses the CRC
  check and costs exactly one second of data.

## Hardware

| FM24V10 pin | Connect to | Note |
|---|---|---|
| SDA | Teensy 18 | external 2.2 kΩ pull-up to 3.3 V required |
| SCL | Teensy 19 | external 2.2 kΩ pull-up to 3.3 V required |
| A1, A2 | GND | device address 0x50 (internal pulldowns agree) |
| WP | GND | write protect off (internal pulldown agrees) |
| VDD | 3.3 V | 100 nF ceramic decoupling at the pin |
| VSS | GND | |

Bus speed is 1 MHz ("Fast-mode Plus") - the chip's fastest mode short of
Hs-mode, which the Teensy's I2C peripheral doesn't speak. At 1 MHz a byte
costs ~9 µs; a full 44-byte record plus addressing ~0.4 ms of *bus* time,
and ~0 CPU time (see next section).

## The non-blocking write path

The stock Wire library spins the CPU until the last bit is clocked out.
Instead, `fram.cpp` uses the **teensy4_i2c** library, which runs the I2C
peripheral from interrupts - the same "hand the hardware a buffer and walk
away" pattern as the display DMA and the WS2812 LEDs. On top of it sits an
8-entry write queue:

```
framWriteAsync(addr, data, len)      framPump()  (every superloop pass)
   copies into the queue, ~1 us  ->     bus idle? start next transfer
                                        I2C interrupts clock bytes out
```

The superloop never waits on the bus. Worst case per 1 s tick is three
queued writes (log record + head pointer + fuel record) ≈ 0.8 ms of bus
time ≈ 0.08% duty. While an impact capture is being recorded it adds one
39-byte write every 50 ms (three per 20 ms tick for the first 0.15 s), and
it only queues while at least five of the eight queue entries are free, so
the once-a-second records never find the queue full. Reads *are* blocking
(boot recovery, console dump only) - simplicity wins where latency doesn't
matter.

If the chip stops answering (failed, wiring shook loose), the driver counts
consecutive errors, announces once, and stands down: the gauge runs exactly
as it did before FRAM existed - fuel seeds from the sender, no black box.
What it cannot do is say so on the chip: see "the fuel record it leaves
behind" below.

**At power-up, a read that fails is not taken for an empty chip.** What the
gauge does next with the chip depends on what it reads there - the header,
the two log pointers, the fuel slots, the level calibration, the capture
headers - so each of those reads is tried up to three times
(`FRAM_READ_TRIES`), and a record whose checksum fails is read again and
believed only if the chip gives the same bytes in two of the looks (I2C has
no check on its data bytes: one bit flipped on the wire looks like a damaged
record). A try fails if the transfer ends in an error, if it never ends
(a read is given up after 2 to 3 ms, a queued write after
`FRAM_XFER_TIMEOUT_MS`, 5 ms; the bus is then reset), or if the bus driver
hands back fewer bytes than were asked for without calling it an error -
which, going by its source, it can: when its interrupt is served a few
microseconds late at the end of a read (another interrupt - CAN, USB - in
the way), the last byte or bytes are dropped. How often a real bus does
any of these has not been measured. The dumps read the same way: a
record or a line of chip that fails is asked for again, up to three tries,
before a dump ends with `status=read-error`.
That second look costs a power-up one more read for each slot that is
empty - about 20 ms on a newly formatted chip, by the bus speed and not
measured on the gauge - and no waiting: the 5 ms pause between tries
(`FRAM_RETRY_PAUSE_MS`) is taken only when a transfer fails or two reads
differ.
If the header or a log pointer still cannot be read, the gauge **leaves
the chip alone until it is switched off and on again**: nothing is
formatted, nothing is written, the console answers `l` and `r` with
`FRAM: not available - ...` and the reason, and `i` shows `present=1
mounted=0`. Everything on the chip is as it was; that one power-up runs
without the black box and without the fuel memory, like a gauge with no
chip. (Before this, one failed read of the header at power-up formatted the
chip, and one failed read of the newer log pointer put the log back by a
record, which the next record then overwrote - on the very power-up meant
to read the log out.)

**A chip that stops answering while the gauge runs.** Eight failed
transfers in a row (`FRAM_MAX_CONSEC_ERRS`), and the gauge gives the chip
up until its next power-up: `FRAM: 8 consecutive errors (...) - giving up
on the chip`. From then on nothing is recorded and nothing can be read; `i`
shows `present=0 mounted=1`, and any key that needs the chip answers
`FRAM: not available - the chip has stopped answering ...`. That is not a
gauge without a chip: what was recorded before is still on it, and the
next power-up tries it again. So switch the gauge off and on, and grab
then. Both tools say so, also when it happens in the middle of a grab.

How long the bus has to be dead for that depends on how much the gauge is
writing. In the simulator it is 3 s while driving and 2 s with an alarm up -
but **23 ms from the start of an impact capture**, when three blocks go out
every 20 ms. The log then ends before the hit, and there is no capture. A
shorter outage during a capture costs the blocks it falls on, and **nothing
marks them**: the capture lists as complete, and those rows show whatever
the slot held before - an older capture's samples, or the -0.02 g of a chip
never written there. (Only an outage that catches the very last header
shows: the capture then lists as cut short.) So do not believe a stretch of
a waveform (12 rows, or a multiple of 12) that does not join up with the
rows on either side.
Whether the bus on this board ever drops out, in a crash or otherwise, is
not known.

**The fuel record it leaves behind.** A power-up that runs without the
chip - left alone as above, not answering at all, or lost on the way -
cannot keep the fuel record up, and cannot write down that it did not. The
next power-up finds the record from before and restores it as it stands:
the calculated fuel then reads **high by what was burned in between** (and
lacks a fill made meanwhile) until the tank is next set full (FUEL FILL,
held 60 s). The gauge does not notice. The sender is not affected, and the
fuel alarms judge both - either one raises FUEL LOW, and NO GAS - so they
still come from the sender; what comes late is the calculated figure's
half, which is the only half left if the sender has failed. So after
`FRAM: WARNING ... No black box and no fuel memory ...` or `FRAM: no
response` at power-up, or `FRAM: ... giving up on the chip` later, treat
the calculated fuel as wrong until the tank is next set full. (The warning
about a single impact capture slot is another matter: the fuel record is
read and kept up as usual then. And this is how the gauge has always
behaved without its chip; it is written down here because the power-up
above now chooses that over formatting.)

**The level calibration is not read either** in a power-up that begins
without the chip. The console says `IMU: the level calibration on the
memory chip was not read`, the roll screen says `NOT LEVEL` whatever the
chip holds, and a LEVEL SET done then is not saved (`IMU: level calibration
NOT saved`, on the console only). After the next power-up the stored one is
back - so if the gauge has been moved on its bar, do the LEVEL SET again
then.

**A format is checked the same way**: every write of it is read back and
sent again if it did not take (`FRAM_WRITE_TRIES`); the first write that
still does not take ends it, the gauge says `FRAM: FORMAT FAILED` in place
of `FRAM: format complete` and leaves the chip alone until the next
power-up. The header is the first thing a format takes away - from then on
it reads "being formatted" - and the last thing it writes. So a format that
stops half-way (the bus fails, the power goes) is done again by the next
power-up, by itself (`FRAM: the last format was not finished - doing it
again`), rather than leaving a chip that looks formatted and still holds
part of the old bookkeeping. If the very first write did not take, nothing
was changed and the old log is still there: format again.

**Impact captures and the level calibration** have their own slots, read
after the log is mounted, and a slot that cannot be read is asked a second
time once the others have been. If a capture slot still cannot be read,
that power-up stores no captures (`FRAM: WARNING impact capture slot N
could not be read at power-up`; `e`, `E` and `C` then `Y` answer `impacts:
not available - ...`): taken for empty, the slot would be the first one
written to, on top of whatever it holds, under a number that may be its
own. The black box records as usual meanwhile, with an empty `impact` column, and
the captures are all there again after the next power-up.

The level calibration has two slots, and the newer record counts. If only
one of them could be read, the gauge uses that one and says so (`IMU:
WARNING one of the two level calibration records could not be read at
power-up - the calibration in use may not be the latest`); switching it off
and on reads both again. If the gauge has found no record and could not
read a slot, a LEVEL SET done in that power-up holds until power-off and is
**not saved**: the record number it would have to outrank is not known. Do
it again after the next power-up. These two slots are the last thing a
power-up reads, and what fails there does not count towards the eight
failures in a row that cost the gauge its chip. In the simulator a bus that
goes dead there for up to 20 ms costs nothing. For longer, it can leave
that power-up with the older of the two calibrations, or with none, and the
gauge says so. It costs the black box only if it lasts for the seconds that
do so at any other time (see "A chip that stops answering while the gauge
runs" above).

None of this has been seen on a gauge. It comes from failing every
transfer of a power-up in turn, in the simulator.

## Memory map

```
0x00000   header          32 B          magic "E30G", layout version, geometry
0x00020   fuel ring       16 x 32 B     slot = seq % 16
0x00220   log head ptr     2 x 16 B     slot = seq % 2 (ping-pong)
0x00240   IMU level cal    2 x 32 B     slot = seq % 2 (ping-pong)
0x00400   black box     2210 x 44 B     circular ring (95 KB)
0x18000   impact captures  8 x 4096 B   to the end of the chip (32 KB)
```

**The trade between the last two.** The capture slots are carved out of what
used to be ring. Each slot costs the black box 93 records: 3 minutes at the
nominal cadence, 1.5 minutes at the alarm cadence. With eight slots the ring
holds 74 minutes of nominal running, 37 minutes if a warning is up the whole
time. The slot count is `FRAM_EVENT_SLOTS` in `config.h`; four slots would
give 86 / 43 minutes, twelve 61 / 31. The captures can never grow beyond
their slots, so a rough stage cannot shorten the engine log.

Any change to a record layout must bump `FRAM_LAYOUT_VERSION` in
`fram_log.cpp`; the header check then treats the chip as foreign and
reformats instead of misreading old bytes.

**Fuel record** (32 B): seq, the two `double` accumulators verbatim
(gallons remaining + lifetime gallons burned), flags, CRC. Sixteen rotating
slots means a mid-write power cut always leaves the previous second's
record intact. Loading takes the newest slot that passes both CRC *and*
sanity checks (finite, plausible range) - a corrupt-but-lucky record must
never gauge the car off a lie.

**Log head pointer** (16 B): where the ring resumes after a reboot
(next seq + next index + session), rewritten after every log record,
alternating between two slots. This is what makes boot recovery two reads
instead of a 3000-record scan. If power dies between a record and its
pointer update, the pointer is one behind and that record gets overwritten
by the next one logged: one second of log, the accepted loss. Until then it
is still on the chip, and `blackbox.py` reads it out of a chip image (see
"Getting the log out").

**IMU level calibration** (32 B): seq, the direction of "up" measured by
the LEVEL SET gesture as three floats, CRC. Two alternating slots, like the
log pointer.

**Black-box record** (44 B, encodings chosen to out-resolve the sensors):

| field | size | encoding |
|---|---|---|
| seq | 4 | monotonic, never resets (except format) |
| session | 1 | run number, bumps each boot that logs |
| hh mm ss | 3 | RTC wall clock, 0xFF = clock not set - **the key that lines this log up with the ECU's own log** |
| ecuLastError | 2 | rusEFI's most recent warning/error code (what the ECU itself was complaining about) |
| rpm | 2 | as broadcast |
| oil psi / oil C / clt C / map kPa / tps % | 5 | 1:1 (temps offset +40) |
| lambda / lambda target | 2 | x100 (0 = no reading) |
| batt V | 1 | x10 |
| inj duty % / fuel sender % / fuel calc % | 3 | 1:1 |
| pack A / min cell V / max cell C | 3 | 1 A signed; (V-1.0)x100; +40 |
| PDM-E / PDM-L board C | 2 | +40; **0 = that box was not reporting** |
| PDM-E / PDM-L total A | 2 | 1 A |
| pdmEvent | 1 | last PDM output event since the previous record, 0 = none: bit 6 box (0 PDM-E, 1 PDM-L), bits 5-2 output (0 = output 1), bits 1-0 verdict (1 TRP, 2 OPN, 3 FLT) |
| pdmEventAmps | 1 | 1 A. For a trip: the highest current seen while the output was on. Otherwise the current when the verdict changed |
| roofBits | 1 | roof switches, bit 0 = SW1 on … bit 5 = SW6 on |
| alarmBits | 5 | bit n = `AlarmId` n active (byte n/8, bit n%8) |
| gLon50 | 1 | **average** longitudinal g since the previous record × 50 (0.02 g steps, ±2.5 g), + = speeding up. −128 = no IMU data |
| gLat50 | 1 | average lateral g × 50, + = turning left. −128 = no IMU data |
| gPeak | 1 | hardest hit since the previous record (total acceleration), square-root companded: g = 320 × (byte / 255)². Steps of 0.14 g at 1 g, 0.4 g at 10 g, 1.4 g at 100 g |
| impactId | 1 | low byte of the latest impact capture's number, 0 = none since power-up, or none that is still stored |
| crc | 2 | CRC-16/CCITT |

Why averages for lon and lat: next to the oil pressure byte they are the
oil-surge detector. Pressure that sags only while `g_lat` sits at 1 g for
seconds is the pickup uncovering, not the pump or the bearings.

Layout version 2 (Sept 2026): `DIALFAIL` joined the alarm catalog between
`NO CAN` and `BATTCOLD`, renumbering every `alarmBits` bit below it.

Layout version 3 (Nov 2026): the ECU moved from the Megasquirt broadcast to
rusEFI's own. rusEFI broadcasts no uptime counter, so bytes 8-9 now carry
its last error code, and the mixture bytes carry lambda x 100 instead of
AFR x 10.

Layout version 4 (Nov 2026): the alarm catalogue grew from 26 rows to 36
and was re-ordered (the PDM rows), which a 32-bit mask cannot hold. The
record grew from 32 to 40 bytes: a 40-bit alarm mask plus the PDM and roof
switch fields above. The ring holds 3251 records instead of 4064.

Layout version 5 (Nov 2026): the IMU. The record grew from 40 to 44 bytes
(the four g fields above), the top 32 KB of the chip became the impact
capture slots, and the level calibration got two slots in the bookkeeping
area. The ring holds 2210 records instead of 3251.

A chip formatted by older firmware reformats on first boot (fuel record +
log lost - nothing else changed). **Before flashing v5 onto a gauge that has
been in the car, note the fuel on board:** the calculated-fuel record is
erased with the format and re-seeds from the sender. **And take the log off
it first** if it holds anything worth keeping (see "Getting the log out";
with firmware too old for the framed dumps, both tools still read what its
`l` prints): the format restarts the log, and what stays on the ring is in
the old 40-byte layout, which the new firmware's `l` cannot show. If it has
happened already: the old records last until new ones overwrite them (and,
in the top quarter of the old ring, impact captures), so grab at once and
keep the gauge switched off otherwise. The chip image has them, and both
tools say so when they find any; `blackbox.py decode --layout 4 --leftovers
old.csv` on the `.bin` writes them out. The format itself costs 32 records
of an old ring that was full, and each new record about one more.

## When the black box records

A second is logged when it is *worth remembering*: **engine turning**, or a
**yellow/red alarm active** (the CAN-link alarms - NO CAN, BATT CAN,
PDME/PDML CAN - don't count: they are up whenever the gauge is powered with
the car off, and would use up the five engine-off minutes described below
at every power-up). After the trigger clears, logging continues 30 s
(`LOG_GRACE_MS`) - the aftermath of a stall is exactly what a black box is
for - then halts. When recording starts again, the very second that called
for it is the first record.

Cadence: every 2 s nominal, every 1 s while an alarm is up
(`LOG_NOMINAL_EVERY_S` / `LOG_ALARM_EVERY_S`) - "an alarm", here and in
the rest of this section, being one that counts for the recorder: yellow
or red, and not a CAN-link alarm. NO CAN by itself, or a blue or green
alarm (CLT COLD, CRANKING), neither starts the recorder nor speeds it up.
The 2210-record ring
therefore holds **~74 min of nominal running**, ~37 min of continuous-alarm
running, oldest overwritten first. A realistic engine failure - an hour of
nominal running, then a minute or two of alarms - fits with room to spare.

The g fields cover the time since the previous record: two seconds
normally, one while an alarm is up. Impacts do not change the cadence or
start the recorder on their own; they have their own store.

**With the engine not turning, the recorder runs for five minutes at
most** (`LOG_ENGINE_OFF_MAX_S`, 300 s). An alarm that stays up - FUEL LOW,
a tripped output, the open dial input of a gauge powered by itself - would
otherwise keep it writing a record a second for as long as the power
lasts, and 37 minutes of that is the whole ring, the last drive included.
So every second recorded with the engine stopped counts against one
allowance - the 30 s of grace included, however many alarms come and go.
When it is used up the recorder stops, and the `[FRAM]` debug line says
`held` until the engine turns - alarm or no alarm. The allowance is whole
again the moment the engine turns, and at every power-up. A turning engine
is never limited. What follows:

* A stall or a crash keeps its aftermath: up to five minutes of it, a
  record a second while an alarm is up. That is at most 300 of the ring's
  2210 records (14 %) for each time the engine stops.
* **A gauge powered on its own still records, for those five minutes.**
  Out of the car, or with only +12 V and ground connected, its mode dial
  input is open: DIALFAIL comes up after 2 s (`ROTARY_OPEN_MS`) and the
  recorder starts. Every power-up has a whole allowance, so every one can
  add up to 300 records: eight power-ups of five minutes each, with an
  alarm showing and the engine stopped, go once round the ring. The limit
  bounds what one sitting costs, not what repeated ones do.
* Once the allowance is used up, **nothing is recorded until the engine
  turns again, or the gauge is powered up again**: not a new alarm, not a
  PDM output event. The price of a limit that a failing car cannot talk
  its way round.
* "Engine turning" is the recorder's own test: the engine computer's rpm
  message arriving, with an rpm above zero. An engine that runs while that
  message does not reach the gauge counts as stopped. With an alarm up
  the recorder gives that five minutes; without one it stops after the
  30 s of grace - and NO CAN, the one alarm a lost engine computer is sure
  to raise, is not one.

A PDM output event (a trip, an open load, a fault) rides in the next record
written. Nearly always that is within the second: the verdict raises a
yellow or red alarm, and the alarm starts the recorder at its 1 s cadence.
Not every event does. All of these alarms but the engine-output trip want
the verdict to hold for 200 ms, so an open load or a fault that is gone
again sooner - or whose PDM stops reporting in that time - raises none.
With the engine running the event is then in a record two seconds later at
most. With the recorder stopped (engine off, nothing else up) it waits for
the next record, whenever that is written, and that record - at the next
engine start, perhaps - carries it as if it had happened then; if the
gauge is switched off first, the event is gone. If several
happen inside one second the worst one is
kept: this is a backup log, not a sequence-of-events recorder. An event
that arrives while the recorder is stopped by the five-minute limit is not
recorded at all - it is dropped rather than kept for the first record of
the next drive, which would show it at the wrong time.

**The engine columns are what the gauge last received, not a measurement of
its own.** rpm, oil, coolant, MAP, throttle, lambda, battery and injector
duty come from the engine computer over CAN, and a record carries them as
they stand. If the computer goes quiet while the gauge stays powered - a
cut harness, a dead feed - the recorder runs on for its 30 s and stops,
and every one of those records repeats the last values received. NO CAN,
which comes up a few seconds after the feed is lost, does not keep it
running, and
the alarms made from the computer's readings (OIL LOW, CLT HOT ...) go out
with the feed. Only an alarm from elsewhere that is up at the time - FUEL
LOW from the gauge's own sender input, DIALFAIL, a PDM or battery alarm
whose box still reaches the gauge - keeps it going, for up to the five
minutes. Engine readings that all stand still to
the digit, record after record, are a computer that has stopped talking,
not an engine holding its speed.

**NO CAN alone does not say which.** That alarm comes up when *any* of the
nine messages the gauge reads from the engine computer has been missing
for 3 s (after the 0.5 s that makes a frame stale). With a dead feed that
is all nine. But with only the target-AFR broadcast switched off in the
ECU it is one: NO CAN is then up on a healthy, running engine, and the rpm
in every record is live. So both tools go by the readings, not by the
alarm:

* Under NO CAN, a record in which any engine reading has moved since the
  record written straight before it is taken for live: a stale value
  cannot change. (What the tools cannot see is a computer that still sends
  some of its messages and not the one with the rpm. Where rpm and injector
  duty stand still for many records while other readings move, suspect
  that; the session summary counts such records and says so.)
* A record under NO CAN that repeats the record written straight before it
  in every engine reading is not counted as a turning engine. Nor is one
  with no record straight before it to compare with - the first of a
  power-up, or the first after a gap in the numbering: there the log cannot
  say. Nor are the records of the last 3 s before NO CAN comes up that
  already repeat the same way: the alarm takes 3 s (3.5 s from the last
  message), so they carry no mark of their own.
* The tools point at the last live record, count the repeats after it, and
  say that the log cannot tell when the engine stopped - or, if the
  computer came back, in which record the rpm is live again.
* A power-up that ends with the engine turning, in records that agree in
  every engine reading over its last 3 s and no NO CAN, gets a remark: the
  computer may have gone quiet in those last seconds, before the alarm
  could come up.

The BMS columns go stale the same way under BATT CAN (the tools do not
look into those). The fuel sender level is the gauge's own measurement,
and a PDM that stops reporting leaves its columns empty.

## Getting the log out

Everything comes out of the gauge's USB-C socket as text, over the Teensy's
USB serial port. Three ways to take it, all speaking the same console
(described further down):

| | needs | use it for |
|---|---|---|
| **The web page** - `docs/blackbox/` | Chrome or Edge on a Mac or PC, or Chrome on an Android phone | trackside: one button grabs the log, checks it, shows it and saves it |
| **`tools/blackbox.py`** | Python 3 on macOS or Linux, nothing to install | the laptop: grab, decode a chip image, summarise, convert |
| **Any serial terminal** | `pio device monitor`, `screen`, a USB terminal app on a phone | when nothing else is to hand - log the session to a file, feed it to `blackbox.py parse` later |

**None of this has been run against the real gauge, a real Mac or a real
phone yet.** The firmware side and both tools are tested against the
*virtual gauge* (`tools/sim`: this firmware's own logger and console built
for a laptop, see the end of this page). First time on hardware, do it on
the bench, not at a crash.

### Before you plug in

* **The gauge needs 12 V. USB cannot power it.** On this board the USB
  socket's 5 V goes to the Teensy's USB input and nowhere else; the 3.3 V
  rail is made from the 12 V feed. A phone or laptop on its own gets no
  answer from a dead car. No 12 V on the car: feed J2 pin 26 (+12 V) and
  pin 5, 8 or 13 (GND) from a jump pack, a bench supply or a spare
  battery. The regulator wants 6.5 V or more; give it 9-16 V. Fed like
  that, with the rest of the harness off, the gauge starts recording after
  2 s (DIALFAIL, see "When the black box records") and goes on for five
  minutes - read the last point of this list before you do it.
* **A USB-A port at the far end is the safe cable.** With the Adafruit 6153
  panel-mount lead, each CC line has *two* 5.1 kΩ pull-downs - one inside
  the lead (Adafruit's product page says so), one on the board (R24, R25) -
  2.55 kΩ together. USB-C defines 5.1 kΩ there for a device (4.08 kΩ at the
  least) and about 1 kΩ for the electronics in a cable; 2.55 kΩ is neither,
  and it lands in the band where the standard leaves it to each host where
  to draw the line. Over a USB-C-to-C cable a given phone or laptop may
  therefore decide nothing is attached and never switch the port on.
  A USB-A port and an A-to-C cable take CC out of the picture: a phone or a
  USB-C-only MacBook gets its USB-A port from a USB-C "OTG" adapter or a
  hub. The proper fix is one pair of pull-downs instead of two: leave R24
  and R25 off the board when that lead is used, or take the lead's two CC
  wires out of the J1 plug. Or try your own phone and cable once, on the
  bench - if the port shows up, it works. (The cable the gauge is flashed
  through evidently works with that computer.)
* **A powered gauge can still cost history - five minutes' worth at a
  time.** The ring holds the last 2210 records. With the engine stopped
  and a yellow or red alarm up - FUEL LOW, DIALFAIL, a tripped PDM output -
  the recorder writes a record a second, over the oldest ones once the
  ring is full, and stops by itself after five minutes: 300 records at
  most. Every power-up starts the five minutes afresh. So after an
  incident: power the gauge down, and power it up again only to take the
  dump. A dump itself is safe: the recorder waits while one runs, and the
  wait does not count against the five minutes.
  (A gauge whose status line has no `offmax=` runs firmware from before
  this limit. That one records for as long as the alarm stays up, and 37
  minutes of it takes the ring right round. Both tools say so when they
  find such a gauge recording; when it is at rest they say nothing, and
  the `#BBX INFO` line in the capture shows whether `offmax=` is there.)
* **Powering up to take the dump adds records too**, for the same reason -
  certainly on a gauge fed on its own (DIALFAIL), possibly in the car.
  What that costs: on a ring that is not full, nothing but the one record
  a power cut may have left uncounted (the first new record goes on top of
  it); on a full ring, also one of the oldest records for every second,
  300 at most. The new records are a session of their own at the end of
  the log, with the engine never turning; both tools say so and point at
  the last record where it did turn. To keep the cost down: leave the
  gauge plugged into the car's harness if you can, have the cable in and
  the tool open **before** you switch on, grab at once, switch off when
  the files are saved.

### The web page (Mac, PC, Android phone)

`docs/blackbox/index.html` is one self-contained page. Plug the gauge in,
press **Connect**, pick the gauge, press **Grab**. It takes the CSV and the
chip image, checks both against the gauge's checksums, and shows the
sessions, alarms, PDM events, the traces and the last moments - the records
up to where the engine last turned, which is not always where the log ends.
If the chip holds impact captures it lists them, newest first, and draws
each one: vertical, longitudinal and lateral g and the roll and pitch
around the hit.

**Grab does not put files on the device by itself.** The capture is kept in
the browser's own storage (the last 10, under "Kept on this device"), so a
closed tab does not lose it. Press **Save all 3 files** (4 with impact
captures) to write them out; on a phone, **Share...** hands the capture and
the CSVs to another app.

| file | what it is |
|---|---|
| `blackbox-YYYYMMDD-HHMMSS.txt` | the capture: everything the gauge said, as it said it. Keep this one - the other two can be remade from it |
| `...csv` | the log, ready for a spreadsheet |
| `...bin` | the chip image, 131072 bytes, for `blackbox.py decode`. The impact captures are in it too: they are its top 32 KB |
| `...-impacts.csv` | the waveforms of the impact captures, read out of the chip image: the same text the gauge's `E` prints. Only there when the chip holds any |

A dump that did not pass its check is never saved under the plain name.
What arrived of a damaged log is `...-INCOMPLETE.csv`; a chip image that
arrived whole except for the line with its checksum is
`...-UNVERIFIED.bin`; half an image, or lines from two states of the chip,
is not offered as a `.bin` at all - the `.txt` keeps every line.

It can also open a capture or CSV saved earlier, so the phone that took the
dump can show it again later with no gauge attached.

The log the gauge prints is not always all of it. From the chip image the
page also reads the record written as the power went, records on the far
side of a damaged one, and records the gauge wrote between the two dumps
(see `decode` below: same rules, same words). They are shown in the log,
marked "from the chip image", and the `.csv` holds them - it is the file
`blackbox.py parse` makes from the same capture. Left to `blackbox.py
decode` on a computer: records from before a format (it says so if they are
of another record layout), and a chip whose header or pointers are damaged.

Where it runs:

* **Mac / PC:** Chrome or Edge (it uses Web Serial; Safari has neither that
  nor WebUSB). Open the file straight from the checkout, or serve it:
  `python3 tools/blackbox.py serve` and browse to the address it prints.
* **Android:** Chrome. The page talks to the gauge over WebUSB there, which
  needs nothing but the phone's ordinary USB host support; keep Chrome up
  to date (from version 140 it takes the port over from the phone's own
  serial driver by itself). Chrome 148 on Android 17 adds Web Serial for
  wired ports on phones that expose them; whether that reaches this gauge
  is not known, so the page uses WebUSB first there and offers both.
* **iPhone / iPad:** no. No browser there offers either interface.

A phone needs the page from an **https** address - browsers only hand USB
to pages they got securely. The simplest host is this repository's own
GitHub Pages: Settings -> Pages -> Deploy from a branch -> `main`, `/docs`.
The page is then at `https://<owner>.github.io/<repo>/blackbox/`. Open it
once with a signal and it keeps working without one (it stores itself for
offline use; "Add to Home screen" puts it one tap away).

### The command line (macOS, Linux)

```
python3 tools/blackbox.py grab            # find the gauge, take CSV + image, check, save, summarise
python3 tools/blackbox.py show FILE       # summarise a .csv, .txt capture or .bin image
python3 tools/blackbox.py decode IMG.bin  # chip image -> CSV, including what the gauge's own dump cannot reach
                                          # (--leftovers FILE: also the logs from before a format)
python3 tools/blackbox.py parse CAP.txt   # a terminal's session log -> .csv and .bin
python3 tools/blackbox.py ports           # list the USB serial ports and say which is a Teensy
python3 tools/blackbox.py serve           # serve the web page on http://localhost:8000 (--port N for another)
```

`grab` writes the same files as the web page into the current
directory (`-o DIR` to put them elsewhere, `-p PORT` to name the port). It
asks again by itself if a dump arrives damaged, stops with the reason if
the gauge gives its memory chip up on the way, keeps whatever did arrive
if the cable comes out half way, and works with a gauge still on the
previous firmware too - without the checksums, and it says so. Standard
library only: it is written to run on the `python3` that comes with
Apple's command line tools.

The `.csv` that `grab` and `parse` write is the gauge's own CSV plus the
records that only the chip image has (below); each time they say which
records those are. `show` on a `.txt` capture reads both the same way.

**The impact captures come with the chip image**, so no `e` or `E` has to be
typed to get them. `grab`, `parse`, `show` and `decode` list every capture
on the chip in the words the gauge's `e` uses, and write the waveforms next
to the log as `NAME-impacts.csv` (`decode --impacts FILE` names another
file) - the same text, character for character, that `E` prints: one row
per frame with the time from the trigger, lon, lat and vert g, roll, pitch
and yaw rate, each capture under three lines of notes that start with `#`.
A capture cut short by the power going is listed as `INCOMPLETE`, with the
rows it has. A chip of record layout 4 has no captures and none are looked
for. What the bytes mean is in [Impact captures](#impact-captures).

A file can hold more than one grab - a terminal's log file used twice, two
captures joined. The tools and the page use the newest log dump that passed
its check, with the status line and the `#HOST` lines that stand above it,
and say so when that is not the last dump in the file. A log and an image
that are not the same log (a format in between, another gauge) are kept
apart: nothing from the image is added, and the reason is given.

What `show` and the page say about a log, beyond the numbers:

* where the engine last turned, with the records up to there - and when
  the readings after it are only repeats (see "When the black box
  records");
* sessions by power-up. Two records next to each other in the numbering
  with the same session number are one power-up whatever the clock says:
  the gauge cannot set its own clock, so a step back in the time of day is
  the next day (it stayed powered past midnight, or for hours without
  recording);
* a record that does not fit where it stands. On a chip that has been
  formatted this is what a failed write leaves behind - the slot still
  holds an older log's record of the same number, and the gauge's own dump
  prints it. Two things give one away:
  * one to four records in a row between two records of one power-up,
    with another session number, a time that does not lie between theirs,
    or a time where they have none (or none where they have one). Four is
    the most one outage of the chip's bus can cost: a record is two
    writes, and at the eighth failed transfer in a row the gauge gives the
    chip up;
  * two records next to each other in the numbering of which the second
    cannot have been written after the first: the session number goes back
    or jumps by more than two, or it stays and only one of the two has a
    time. A jump of exactly two proves nothing - a power-up that lost its
    power between a record and its pointer, followed by one whose only
    write failed, uses up a session number and leaves no record - but an
    older log's record does the same far more easily, so both records are
    looked at. That is all there is to go by where one power-up ends and
    the next begins - and at the last record of the log, which after a
    crash is the one that matters most.

  Such a record is named and left out of the summary; the files keep it -
  the page's saved `.csv` too - and the note comes with its row (`show`) or
  its readings in words (the page). What the tools can and cannot tell:
  * **Which record is the old one is the likeliest reading of the log, not
    a proven one** - and a line under the notes says so. Each knot of
    suspect records is settled together with the three records on either
    side of it: every way of leaving one stretch of them out so that the
    rest can have been written one after the other is a reading of the
    log. If there is one such reading, the records it leaves out are the
    ones named; if there are several, the log does not say (below). The
    reading is the wrong way round - a good record named, the old ones
    kept - if five or more writes failed in a row there, which takes a bus
    that fails on and off, or if writes failed in two places a few records
    apart.
  * What a record is held against: from one record to the next a session
    number stays or goes up by one (by two where a power-up left no
    record), within one power-up the clock is set or it is not, and the
    gauge writes one record a second at most. And a record between two
    that keep step - a second or two on the clock for every number between
    them - is out of place if its time does not lie between theirs and is
    at least a quarter of an hour from both.
  * A clock that merely runs backwards is no proof: the records carry no
    date, and a gauge left powered writes the next record of the same
    power-up most of a day later. A record that only for that reason does
    not come between its neighbours is still named, because an older log's
    record looks the same - with the words "may not be this log's". On a
    gauge left powered for more than a day that note can be a false alarm.
  * Neither test says which record is the old one: an old record and the
    good records beside it point at each other. The tools do not settle
    that by how many records stand on either side. They go by what keeps
    step: records with one session number and the clock a second or two on
    for every number between them belong together - an old log's record
    does that with a record of this log by chance only.
  * Where nothing settles it - no clock, the two logs' clocks agreeing to
    the second, or the log ending before another record comes - every
    record involved is named, with the words that the log does not show
    which of them is out of place. All of them are left out of the summary,
    the good ones too.
  * Where the tools find no reading at all - the log is a handful of
    records, every one of them under suspicion and nothing to hold any of
    them against, or more writes failed in a row than the rule sees across
    - nothing is left out on that say-so. Two records next to each other
    that cannot both be this log's are then named as that - "cannot both
    be this log's as they stand" - and **both are kept**: read what
    follows with that in mind.
  * Where records are left out at the very end of the log, the closing
    words say so ("Mind the NOTE"): the log does not end where the summary
    has it end - the gauge wrote, or tried to write, after that. And where
    a record within the last dozen is named without being sure, or two that
    cannot both be this log's are kept there, the closing words point at
    that note too: if the records after it are an older log's as well, the
    log does not end where the summary says.
  * A time that is not a time - a spreadsheet has rewritten the cell -
    proves nothing and is held against no record; `9:05:00` is read as
    09:05:00.
  * Beyond the rule: an old record whose session number and time of day
    happen to fit - the same power-up number and a later time, say - cannot
    be told from a new one, as the last record of the log either. Old
    records where one power-up ends and the next begins are found only by
    their session number, or by a clock that is set where the log's is not.
    Five or more old records in a row are beyond it: they are missed, or
    the good records beside them are named in their place. So can a good
    record be where writes failed in two places within a few records of
    each other.

`decode` is the forensic one. The gauge's own CSV stops at the first record
it cannot read; the image keeps everything, and `decode` recovers what is
recoverable:

* records on the far side of a damaged one;
* **the record that was being written when the power went.** The gauge
  writes a record and then the pointer that makes it count. Cut the power
  between the two and the record is on the chip but not in the gauge's own
  dump - and the next record the gauge logs goes on top of it;
* with `--leftovers FILE`, records from before a format. A format restarts
  the numbering but does not wipe the ring: the old records last until new
  ones overwrite them. The new log starts again at slot 0 and works
  upward over whatever the old one had there - on a ring that had gone
  round, that is not its oldest part. Each old log comes out as a run of
  its own, with an empty line before the next; `show` and the page start a
  new session there, and the page keeps the empty lines when it saves the
  file again. Two old logs come out as one run where the numbers of
  one happen to run on into the other and neither the session number nor
  the clock speaks against it;
* a chip whose header or pointers are damaged, or that was last formatted
  by firmware with another record layout: the records that are still
  there are read all the same, and the report says that the gauge itself
  would show none of them. Where both layouts are ones this tool reads (4
  and 5), it goes by the header - by the log pointer, if the header does
  not read - and says when a log in the other one lies under it; `--layout
  N` reads that one instead.

One case it cannot always settle. Every log starts again at slot 0 with
record #1, so after a format the slot the next record goes to already holds
a record with exactly the number an uncounted last record would have - the
old log's. `decode` tells the two apart by what stands on either side
(record numbers, session numbers, the clock) and says on what evidence. The
record is taken for this log's when the log has been right round the ring -
nothing older with that number is left - or when it comes within 5 s of the
last record, in the same power-up, and does not run on into an old log
behind it. Where that is not enough it says so, prints the record, and
keeps it out of the CSV. The test leans on the time of day, so a
coincidence can fool it, either way. An old log's record that happens to
lie 0-5 s after the new log's last one, under the same session number,
with nothing following it within 5 s (the last of its power-up, or the
last before a pause in the recording), is taken for the record written as
the power went. And a record that really was cut off by the power loss is
taken for a leftover when it does not come within 5 s of the record before
it (the first of its power-up, or the first after a pause) and happens to
lie 0-5 s before the old record behind it, under that record's session
number.

It says exactly what it found and what it could not use. `decode` and
`parse` will not write over a file that already exists and holds something
else: `-o` names another file (`decode`) or folder (`parse`). `decode`
also refuses a `--leftovers` file that is the log's own file, and either
of them being the chip image. `grab` picks a free name by itself.

### Any serial terminal

Open the port (the speed setting does not matter), turn on the terminal's
log-to-file, press `i`, then `l`, wait for `log: dump done`, press `r`,
wait for `raw: dump done`. Then `python3 tools/blackbox.py parse
that-log.txt` checks it and writes the `.csv` and `.bin`. A capture with a
hole in it fails the check instead of passing for a log. The `i` line
carries the gauge's clock (`rtc=`): note the real time and date beside it,
because nothing else in a terminal's log says when it was taken.

* Mac: `pio device monitor`, or `screen /dev/cu.usbmodem*`.
* Android: a USB terminal app that handles CDC serial devices and can log
  to a file, e.g. "Serial USB Terminal" (its driver library lists the
  Teensy). Turn per-line timestamps off, or leave them at the start of the
  line - `parse` copes with that, not with lines broken in two.
* Linux: a terminal program, never `cat /dev/ttyACM0`. See the box.

Two things never to do:

* **Do not set the port to 134 baud.** The Teensy takes that as the request
  to reboot into its bootloader.
* **On a gauge with firmware from before this console, do not read the
  port on Linux with anything that leaves it in its default mode** (`cat`,
  `tail`, a bare `open()`). Linux opens a serial port with echo on: the
  kernel sends the gauge's own text back to it as keystrokes, the old
  console answered every one, and its help text spells out the format
  keys - the chip formats itself within seconds. (Terminal programs and
  both tools here switch echo off. macOS opens serial ports without echo,
  and Android apps do not go through a tty at all.) This firmware ignores
  bytes that arrive in a burst, which is what echo is - see "The serial
  console". If it has happened: stop, and do not let the gauge record. The
  old firmware cannot send the chip image, and what to do next depends on
  which record layout it wrote:
  * **Layout 5** (firmware with the IMU: its `l` rows have the `g_lon` to
    `impact` columns, 32 in all). Flash this firmware: it uses the same
    layout, mounts the chip as it finds it and erases nothing. Then
    `blackbox.py grab`, and `blackbox.py decode --leftovers old.csv` on the
    `.bin` gets back what has not been overwritten.
  * **Layout 4** (firmware from before the IMU: 28 columns). The same, with
    one step more: this firmware formats a layout-4 chip at its first
    power-up. So flash it, `blackbox.py grab` at once, and use
    `blackbox.py decode --layout 4 --leftovers old.csv` on the `.bin`.
    That costs 32 records of a ring that was full,
    and about one more for every second the gauge records before the grab
    (new records go over the start of the ring, which on a ring that had
    gone round is not its oldest part). If not one record may be lost, take
    the image straight off the chip instead ("If the gauge will not run").

### After a crash or a failure

1. **Power the gauge down** and leave it off until you are ready (see
   above). Above all, do not run the engine again first.
2. **Do not reflash first.** Firmware with a different record layout
   reformats the chip at boot. The old records are still on the chip (the
   ring is not wiped) but that firmware's `l` no longer shows them. (If it
   has happened: grab at once. "Memory map" says how to get them.)
3. Leave the gauge in the car's harness if you can. Plug the cable in and
   open the page or the tool **first**, then power the gauge and **grab
   straight away** - the image as well as the CSV. Web page or
   `blackbox.py grab`; a terminal if that is all you have.
4. Look at the summary before you unplug. The last session *in which the
   engine turned* should end at the time of the incident; sessions after
   it with the engine never turning are the gauge standing powered,
   this dump included (five minutes of records each, at most). If the
   harness or the engine computer's feed was cut, the gauge logged on for
   about half a minute with the last readings it had received (NO CAN does
   not keep the recorder going; another alarm that stayed up - FUEL LOW,
   say - does, for up to five minutes): both tools point at the last live
   record and count the
   repeats after it. Note the date and the gauge-vs-phone clock difference
   it reports - records carry a time of day, not a date.
5. Power the gauge down again.
6. **Keep the `.txt` and the `.bin`.** Copy them somewhere else. The impact
   captures are inside the `.bin`; the tools list them and write their
   waveforms out. Clear them on the gauge (`C`, `Y`) only once those files
   are safe: until then the two hardest hits stay on the chip, and a
   cleared capture cannot be read any more.

**The clock.** The gauge never sets its own clock. PJRC's Teensy Loader
sets it from the computer when it uploads firmware (so PJRC's documentation
says; not checked on this board), and the coin cell keeps it running. A
gauge whose clock was never set, or has lost its cell, logs records with no
time at all: the `time` column is empty, and the tools then order and
chart by record number. So check `rtc=` once on the bench - `unset` there
means a log that cannot be lined up with the ECU's.

### If the gauge will not run

The log is in U8 (FM24V10, SOIC-8) and survives without power. If the
board is beyond booting, read the chip with any 3.3 V I2C master: device
address 0x50 holds the first 64 KB and 0x51 the second, each with a
two-byte address and plain sequential reads. Save the 131072 bytes, lower
half first, and give the file to `blackbox.py decode`. Moving the chip to a
working gauge and pressing `r` works as well, with two cautions. That gauge
must run firmware with the same record layout (`layout=5` in its `i`
line): any other **formats the chip the moment it boots**. The fuel record
and the numbering are gone then; the records stay on the ring until new
ones overwrite them, and `blackbox.py decode --leftovers FILE` still reads
them out of the chip image (with `--layout 5` as well, if that gauge is one
of layout 4). And it will mount the chip and record onto it like any gauge
(on a bench: DIALFAIL after 2 s, then a record a second for five minutes),
so dump it at once.

## The serial console

One-character commands.

| key | does |
|---|---|
| `i` | one status line for programs: `#BBX INFO ...` |
| `l` | the log as **CSV**, oldest record first |
| `r` | the **whole chip, raw**, as hex lines |
| `f` | the 16 fuel slots (the persistence machinery, visible) |
| `e` | the impact captures, one summary each (see "Impact captures"). A slot that cannot be read is named, and the list then ends in `impacts: READ ERROR` and what to do |
| `E` | their waveforms as CSV: plain text for a terminal's log file, with no frame and no checksum. A read that fails in all its tries ends it with `impacts: dump ABORTED (read error)` |
| any key during a dump | abort it (`q` by convention; `q` with nothing running does nothing) |
| `C`, then `Y` within 5 s | clear the impact captures, and nothing else. `impacts: CLEAR FAILED` if a slot did not read back blank: what was not erased is still there (`e` lists it). The line says whether to send them again, or to switch the gauge off and on first |
| `X`, then `Y` within 5 s | **format**: erases the fuel record, the IMU level calibration and the impact captures, and restarts the log numbering (the old records stay on the ring until new ones overwrite them). Every write of it is read back: `FRAM: format complete` means the chip holds it, `FRAM: FORMAT FAILED` that it does not - the gauge then leaves the chip alone until the next power-up, which does the format again by itself (if the old log is still there instead, the first write never took: send the format again). Any other byte in between - a key, or noise - calls it off; CR and LF do not (`X`, Enter, `Y` formats). For bench use; a layout-version bump formats automatically |
| anything else | help |

`e`, `E` and `C` are these letters exactly; the others answer to either
case. `Y` only ever confirms the key sent straight before it.

**A key only counts if it comes alone**: no other byte within 50 ms before
or after it. CR and LF do not count as bytes for this, so a terminal that
sends whole lines works (`l`, Enter). Type at human speed and you will
never notice; a program must leave 100 ms or more between the keys it
sends. Anything that arrives in a burst is dropped whole - that is what
keeps a port left in echo mode (see above), a modem prober or a pasted
paragraph from typing commands. If the gauge is busy for a moment and two
bytes are waiting when it looks, it drops both: a slow moment can cost a
real key (press it again), it cannot turn noise into one.

Both dumps run a few records per superloop pass, so the gauge keeps working
while they run. New black-box records wait until the dump ends; fuel saves
continue. The dump only sends as fast as the other end takes the data, and
gives up on a reader that takes nothing for 5 s.

### The CSV

One row per record. Every cell is either a plain number, a time, empty, or
text that cannot be mistaken for a number - it imports into a spreadsheet
as it stands.

| column | meaning |
|---|---|
| `seq` | record number, counts up for ever (a format restarts it) |
| `session` | run number: goes up by one on each power-up that logs (0-255, then round again) |
| `time` | gauge clock, `HH:MM:SS`; empty if the clock was not set. Lines this log up with the ECU's own |
| `ecu_err` | rusEFI's last warning/error code |
| `rpm`, `oil_psi`, `oil_C`, `clt_C`, `map_kPa`, `tps` | as named (`tps` in %) |
| `lambda`, `lambda_tgt` | measured and target lambda; `0.00` = no reading |
| `batt_V` | system voltage as the ECU measures it |
| `inj_duty` | injector duty, % |
| `fuel_sender`, `fuel_calc` | tank level from the sender, and as calculated, % |
| `pack_A`, `cell_min_V`, `batt_C` | BMS: pack current (+ = discharge), lowest cell, hottest cell |
| `pdme_C`, `pdml_C`, `pdme_A`, `pdml_A` | each PDM's board temperature and total current; empty = that box was not reporting |
| `pdm_event`, `event_A` | a PDM output event since the previous record, as `PDME:PUMP:TRP` (box : load : TRP tripped / OPN open load / FLT fault), and its current; empty = none |
| `roof_sw` | roof switches as a number: 1 = SW1, 2 = SW2, 4 = SW3 ... 32 = SW6, added up |
| `g_lon`, `g_lat` | **average** g since the previous record, fore-aft (+ = speeding up) and sideways (+ = turning left), in steps of 0.02 g; empty = the IMU sent nothing |
| `g_peak` | the hardest hit since the previous record, total g, one decimal (coarse by design: steps of 0.4 g at 10 g, 1.4 g at 100 g); empty = the IMU sent nothing |
| `impact` | number of the latest impact capture when the record was written (its low byte: 1-255, then round again); empty = none since power-up, or erased since with `C` or `X` (or, rarely, not being stored: see "The non-blocking write path") |
| `alarm_hex` | the 40-bit alarm mask, `0x` and ten hex digits; bit n = `AlarmId` n in `vehicle_data.h`, counted from 0 - the catalogue's row n+1 (bit 0 = row 1, OIL LOW red) |
| `alarms` | the same as names joined by `+`. Several names occur twice in the catalogue, once red and once yellow (OIL LOW, CLT HOT ...) - the mask tells them apart. The PDM rows have no fixed text, so they print as their class - `(ENGINE)`, `(FAN)`, `(VISION)`, `(BODY)`, `(PDM)HOT`, `(PDM)CAN`; `pdm_event` says which load it was |

### Wire format, for tool writers

Lines a program needs start with `#BBX`. Everything else (`log: ...`,
`raw: ...`, the 1 Hz debug block, boot messages) is for people and may
appear between blocks at any time. Payload lines end in a bare LF.

```
i   ->  #BBX INFO proto=1 layout=5 recsize=44 capacity=2210 chip=131072 present=1 mounted=1
        records=61 nextseq=62 nextidx=61 session=3 logging=0 rtc=09:05:32 uptime=3
        held=0 offrec=0 offmax=300 standdown=no                                     (one line)

l   ->  log: scanning ring (send 'q' to abort)...
        log: 61 readable records, oldest first:
        #BBX CSV BEGIN rows=61
        seq,session,time,...                                  header   } payload
        1,1,14:20:03,0,2452,...                               61 rows  }
        #BBX CSV END rows=61 crc32=9559202D status=ok
        log: dump done

r   ->  raw: the whole chip as hex, 4096 lines (send 'q' to abort)
        #BBX RAW BEGIN size=131072 line=32
        00000:<64 hex digits>:<CCCC>                          4096 lines, in address order
        #BBX RAW END lines=4096 crc32=559CDB89 status=ok
        raw: dump done
```

* `INFO`: `proto` is this format's version. `records` is how many records
  the ring holds by the gauge's count; the CSV can have fewer rows when the
  history is broken by a damaged record - the image then has the rest.
  `session` is the number this power-up's records carry. `rtc` is the
  gauge's clock now, or `unset`. `uptime` is in seconds. `logging=1`: a
  record is being written every second or two. `offmax` is the
  five-minute limit in seconds, `offrec` how many of them are used up
  since the engine last turned, and `held=1` says that all of them are:
  nothing is recorded, whatever alarm is up, until the engine turns or the
  gauge is powered up again. Firmware from before the limit sends none of
  the three; a program must not expect them. `present=1 mounted=1`: the
  chip is in use. Any other pair means that there is nothing to dump until
  the next power-up. `present=0 mounted=0`: no chip answered at power-up.
  `present=0 mounted=1`: it was in use, and the gauge has given up on it
  since. `present=1 mounted=0`: the chip answers, and the gauge leaves it
  alone; `standdown` says why:
  `read` - it could not be read at power-up, and nothing on it was changed;
  `format` - a format did not complete (the next power-up does it again;
  `present` is often 0 as well by then, since a format mostly fails
  because the chip stops answering - it is a failed format all the same);
  `no` otherwise. Both tools say which. Firmware from before this sends no
  `standdown`, and for `present=1 mounted=0` without it the tools claim
  neither cause. Firmware older than this format answers `i` with its help text
  (`FRAM console: ...`).
* `status` is `ok`, `aborted` (a key was pressed), `read-error` (the chip
  did not answer, or a record no longer read as it had a moment before
  when the dump counted it - in three tries) or `stalled` (the reader took nothing for 5 s; this END
  line arrives when it starts reading again). **A capture is good only if
  status is `ok`, the count matches BEGIN and the CRC matches.** Otherwise
  throw it away and ask again.
* CSV `crc32`: CRC-32 as zlib computes it, over every payload byte - the
  header line and each row, each with its LF.
* RAW line: five hex digits of chip address, the 32 bytes at that address,
  then CRC-16/CCITT-FALSE (the same CRC the records use) over the three
  address bytes, most significant first, followed by the 32 data bytes.
  Each line vouches for itself, so good lines from two bad captures can be
  put together - but call the result an image of the chip only if its
  CRC-32 matches the END line of one of them. The gauge can write a record
  between two dumps, and lines from two states of the chip make an image
  of neither. RAW `crc32`: CRC-32 over the chip bytes themselves, in
  order.
* The gauge holds back its 1 Hz debug block while a dump runs, but other
  parts of the firmware can still print a line of their own between two
  payload lines. A reader must skip any line between BEGIN and END that
  does not match the payload shape (the checksum does not cover it), and
  look for `#BBX` anywhere in a line: the first thing a newly opened port
  delivers can be the cut-off tail of something old.
* Time a dump by its own lines, not by bytes arriving: if a key or an END
  line is lost, the debug block carries on once a second as if nothing
  had happened.
* **Keys: one at a time, 100 ms or more apart** (the rule above), and none
  while a dump runs unless to abort it. Never `X` or `Y`.
* An empty log is a CSV block like any other: `rows=0`, the header line,
  `crc32=AF2EE92F`.

**Record layout 4** (firmware from before the IMU, `layout=4 recsize=40
capacity=3251` in the INFO line): the same format with 28 columns - no
`g_lon`, `g_lat`, `g_peak`, `impact` - and a chip image whose ring runs to
the end of the chip in 40-byte records. Both tools still read its
captures, CSVs and images; the INFO line, the CSV's header and the chip's
own header say which layout a file is.

Firmware before this format (no `i`, no `r`): `l` prints
`log: N readable records, oldest first:`, the header, the rows and
`log: dump done` (for an empty log just `log: empty - nothing to dump`),
with the 1 Hz debug lines mixed in between rows and no check on any of it.
Its `time` is `--:--:--` when unset, `roof_sw` is two hex digits and
`alarm_hex` ten hex digits without the prefix. Both tools read it.

The 1 Hz `[FRAM]` debug line shows health at a glance:
`REC`/`idle` (gating verdict), `log 123/2210` (records in ring), `s2`
(session), `w=`/`err=`/`drop=` (write/error/queue-drop counters - the
latter two should sit at 0 forever).

## Impact captures

When the IMU's high-g channel stays at or above the trigger level
(`IMU_EVENT_TRIGGER_G`, 6 g to start with) for two samples in a row,
`motion.cpp` declares an impact and `fram_events.cpp` stores five seconds
around it: one second from before the trigger, four after. What triggers,
how to tune it and how to read captures out are in `IMU_SETUP.md`; this
section is the storage.

**One slot is one capture**, 4096 bytes:

```
+0      header, copy A    64 B
+64     header, copy B    64 B
+128    100 blocks x 39 B   the waveform, oldest first
+4028   unused              68 B
```

**A block** is 50 ms: 12 frames of (lon, lat, vert), one byte each, then
three attitude bytes for the end of the block (roll / 2 °, pitch °, yaw
rate / 4 °/s). A frame is four high-g samples (4.2 ms); per axis it keeps
the sample of largest size, so the decimation loses no peak. The bytes are
square-root companded: g = fullScale × (byte / 127)², signed, with the full
scale in the header. A decoded sample is within 0.35 g at 6 g and 1.4 g at
100 g. That is a waveform to look at; the exact peaks are in the header as
16-bit values.

**The header** (64 B, CRC'd): capture number, state (recording / complete),
blocks on the chip, black-box sequence number, session and RTC time at the
trigger, the geometry needed to decode the blocks (sample rate, decimation,
frames per block, full scale, where in the capture the trigger fell), the
trigger level, rpm and throttle, and the results: peak total acceleration
and where it occurred, per-axis peaks, time above the trigger level,
delta-v per axis, and the air time if the hit was a landing.

**Written as it happens.** The capture that matters most is the one that
ends with the power gone, so nothing waits for the end of the window:

- At the trigger both header copies are written, then the lead-in blocks
  already in RAM, three per tick.
- Each further block is written as it completes, 50 ms after the previous.
- Every 0.5 s one header copy is rewritten with the block count and the
  peaks so far. The two copies alternate, so the one being written when the
  power dies is never the only one.
- A last header marks the capture complete.

Reading back uses the same rule as the rest of the chip: of the two header
copies, the newest whose CRC passes wins. A capture cut short by the kill
switch lists as `INCOMPLETE` with the blocks it has, and has lost at most
the last half second.

**Which slot a new capture takes.** An empty one if there is one. Otherwise
the oldest capture, except that the `IMU_EVENT_KEEP_BIGGEST` (two) hardest
hits on the chip are never the victim. So the chip always holds the two
biggest hits it has ever seen and the six most recent others. The crash is
not pushed out by the bumps of the drive home. The keepers stay until the
captures are cleared (`C`, `Y`): do that after reading out anything worth
keeping.

Captures are numbered from 1 and the numbering continues across power
cycles. The same number goes out on CAN (`Lua: Gauge 8` in the ECU's log)
and, as its low byte, into every black-box record, so a capture can be
found in either log and the other way round.

If the FRAM is missing, impacts are still detected and reported on CAN; they
are just not kept.

## Testing without a gauge

`tools/sim` builds this firmware's own `fram_log.cpp` and `fram.cpp` (and
the impact-capture store and motion code they call) for the laptop,
against a modelled FM24V10 and USB port ("virtual gauge"). It
writes real chip images - drive ten minutes, raise an alarm, cut the power
in the middle of a record - and it can stand in for the gauge on a serial
port, which is how the tools are tested:

```
tools/sim/build.sh                                  # needs a C++17 compiler
tools/sim/build/sim --save car.bin clock:14:20:00 drive:600 alarm:30
tools/sim/build/sim --image car.bin key:l pump:3000 # what the gauge would print
python3 tools/tests/run_tests.py                    # the whole suite
node tools/tests/web/run.js --part 1/4              # a quarter of the page's tests; 1/4 to 4/4 at once are all of them
```

The steps a run can be made of are listed at the top of
`tools/sim/sim_main.cpp`: a drive, an alarm, a bare bench, a parked car
with an alarm up (`parked:N`), an engine computer that goes quiet
(`lost:N`) or stops sending just one of its messages (`nodash:N`), a PDM
event, an IMU that reads a steady g (`imu:LON,LAT`) and a hit hard enough
for an impact capture (`hit:G`), a LEVEL SET's result (`calsave:DEG`), a
write that fails or is cut off by a power loss, bus transfers that fail,
never end or come back a byte short at a chosen point of a power-up or of a
format (`--boot-fail`, `--boot-short`, `failafter:`, `failwrites:`,
`shortread:` - the fake bus driver models the real library's behaviour
after a timeout, as read from its source), a bus that is dead for so many
milliseconds (`--boot-down`), keys from the host.

The suite checks the tables `blackbox.py` copies against the firmware
source (the g columns against the firmware's own arithmetic, every value
their bytes can take), the decoder against the firmware's own CSV, torn
and damaged chips, damaged captures, a capture from the firmware before
the IMU, whole grabs over a pseudo-terminal with faults put on the wire,
the echo case on a real tty, and the web page in a headless browser with a
virtual gauge behind a fake USB port.

`test/host/run.sh` is the firmware's other PC-side test: the motion and
impact-capture code and the CAN frames, built a second way against its own
stand-ins (see `IMU_SETUP.md`).

## Bench checklist

1. Flash, open the monitor. Boot should print `FRAM: FM24V10 online`, then
   `FRAM: formatted` (first boot) or `FRAM: mounted - log resumes at ...`.
   `FRAM: WARNING ... could not be read at power-up` means the chip answered
   and then failed to read three times running: nothing on it was touched,
   and a bus that does that on the bench wants looking at before the car.
2. `f` should show empty slots; once CAN data arrives (or the sender seeds)
   watch `fuelSaves` climb, then `f` again - slots filling in rotation.
3. Kill power mid-run, reboot: boot prints
   `Fuel calc restored from FRAM: X gal` and the log resumes at the next
   sequence number. Do it ten times; the fuel number never regresses more
   than one second's burn.
4. Fake an alarm and watch the `[FRAM]` line flip to `REC` at 1 s cadence.
   Unplugging the mode dial does it: DIALFAIL after 2 s. (Unplugging the
   fuel sender does not - FUEL LOW is only raised by a sender reading that
   is trusted, or by the calculated level.) With the engine stopped the
   line must change from `REC` to `held` after five minutes, the record
   count must stop climbing, and `i` must then print `held=1 offrec=300`.
   (`held` stays, alarm or no alarm, until the engine turns.) Power off
   and on: it records again.
5. `python3 tools/blackbox.py grab` - it should report both dumps verified
   and show the session you just made. Then the same from the phone, over
   the cable you mean to carry.
