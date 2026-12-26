// ---------------------------------------------------------------------------
// Rally CAN Gauge - FRAM persistence implementation
// ---------------------------------------------------------------------------
// THE ONE PROBLEM THIS FILE IS SHAPED AROUND: the kill switch. Power can
// vanish between any two bytes, so nothing here ever overwrites the only
// copy of anything. The pattern, used three times over:
//
//   * records carry a SEQUENCE NUMBER (which copy is newest?) and a CRC
//     (is this copy complete?),
//   * consecutive writes land in DIFFERENT slots (fuel: 16 rotating slots,
//     log head pointer: 2 ping-pong slots, log: the ring itself),
//   * recovery = "read the candidates, keep the newest one whose CRC
//     passes." A record that was mid-write when power died just loses the
//     CRC lottery and the previous one wins - costing one second of data.
//
// ON-CHIP LAYOUT (addresses in config.h, byte-level detail in
// docs/FRAM_BLACKBOX.md):
//
//   0x00000  header       32 B   magic + version + geometry; sanity gate
//   0x00020  fuel ring    16 x 32 B  slot = seq % 16
//   0x00220  log head ptr  2 x 16 B  slot = seq % 2 - "where does the log
//                                    resume?", updated after every record
//   0x00240  IMU level cal 2 x 32 B  slot = seq % 2 - the LEVEL SET result
//   0x00400  black box    2210 x 44 B circular, up to the capture slots
//   0x18000  impact captures 8 x 4096 B  (fram_events.cpp owns these)
//
// WHY A HEAD POINTER RECORD AT ALL: the ring's write position must survive
// reboots or every boot would restart at index 0 and chew up the oldest
// data. The alternatives were (a) scan every record header at boot
// (over a second of I2C) or (b) binary-search the sequence discontinuity (clever,
// fragile around corrupt records). Spending 16 bytes per second on a
// pointer record makes recovery two reads and dead simple. F-RAM endurance
// makes the "same two slots, once a second, forever" pattern free.
//
// BLACK-BOX GATING: a record is written on the 1 s tick when the second is
// "worth remembering" - engine turning, or a yellow/red alarm active (CAN-
// link alarms excluded: they are up whenever the gauge is powered with the
// car off, and would use up the engine-off limit below at every power-up).
// Cadence
// is every LOG_NOMINAL_EVERY_S normally, every LOG_ALARM_EVERY_S while an
// alarm is up - the boring laps stretch the ring to ~74 min, the spicy parts
// get full resolution. After the trigger clears, logging runs LOG_GRACE_MS
// longer: the 30 s AFTER a stall or alarm is exactly the evidence a black
// box exists to keep.
//
// One limit on top of that: with the engine NOT turning, at most
// LOG_ENGINE_OFF_MAX_S seconds are recorded, whatever the alarms do. An
// alarm that stays up on a parked car - or on a gauge powered by itself to
// have its log taken - would otherwise write over the whole ring in under
// an hour. The count starts again when the engine turns, and at power-up.
//
// FIELD ENCODING: 8-bit scaled integers, chosen so range and resolution
// beat the sensors' own honesty (1 kPa, 0.1 V, 1 C at +40 offset, 0.01
// lambda, 10 mV/cell). A float per field would triple the record and halve
// the history for precision nobody would ever read back.
// ---------------------------------------------------------------------------

#include <Arduino.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "fram_log.h"
#include "fram.h"
#include "config.h"
#include "vehicle_data.h"
#include "alarms.h"    // alarmColor()/alarmName() for gating + CSV decode
#include "pdm.h"       // pdmDeviceFresh()/pdmVerdictName() for the PDM columns
#include "fuel_calc.h" // fuelCalcGetState() - the accumulators to persist
#include "motion.h"    // motionLogTake() - g since the previous record
#include "imu_codec.h" // the one-byte encoding of the peak
#include "fram_events.h" // the impact captures share the chip and the console

// --- record formats ---------------------------------------------------------------
// All little-endian (the Teensy's native order), packed so the in-memory
// struct IS the on-chip byte layout. Any change to any of these must bump
// FRAM_LAYOUT_VERSION: the header check will then treat the chip as foreign
// and reformat rather than misread old-layout records.

static const uint32_t FRAM_MAGIC          = ((uint32_t)'G' << 24) | ((uint32_t)'0' << 16)
                                          | ((uint32_t)'3' << 8) | (uint32_t)'E'; // "E30G"
// What the header says from the first write of a format to its last: "being
// formatted". Not a valid header to any firmware, so a chip left like this
// is formatted at the next power-up - and its formatCount says which format
// that is, so the count survives a format that had to be done twice. (Not
// if the power went inside one of the two header writes themselves, some
// 0.3 ms each: a torn header fails its CRC, nothing in it is believed, and
// the count starts at 1 again - as for any chip whose header is lost.)
static const uint32_t FRAM_MAGIC_FORMATTING = ~FRAM_MAGIC;
// v2: DIALFAIL joined the alarm catalog between NO CAN and BATTCOLD, which
// shifted the bit numbers of every alarm below it in LogRecord.alarmBits.
// v3: the ECU moved to rusEFI's broadcast - bytes 8-9 now hold rusEFI's last
// error code (it broadcasts no uptime) and the mixture bytes hold lambda
// x 100 instead of AFR x 10. Old chips reformat on first boot rather than
// decode old bytes under new meanings.
// v4 (Nov 2026): the alarm catalogue grew from 26 rows to 36 and was
// re-ordered, which a 32-bit mask cannot hold. The record grew from 32 to
// 40 bytes: a 40-bit alarm mask, both PDMs' board temperature and total
// current, the last PDM output event (which load, what happened, how many
// amps) and the roof switch states. Ring capacity fell from 4064 records
// to 3251.
// v5 (Nov 2026): the IMU. Each record gained four bytes (average lon/lat g,
// the hardest hit since the previous record, the latest impact capture's
// number) and the top 32 KB of the chip became the impact capture slots, so
// the ring holds 2210 records of 44 bytes. The level calibration got its own
// two slots in the bookkeeping area.
static const uint16_t FRAM_LAYOUT_VERSION = 5;

struct __attribute__((packed)) FramHeader          // 32 B at 0x0000
    {
    uint32_t magic;       // FRAM_MAGIC, else the chip is virgin/foreign
    uint16_t version;     // FRAM_LAYOUT_VERSION at format time
    uint16_t logRecSize;  // geometry snapshot: if a future firmware changes
    uint32_t logCapacity; // these, the mismatch is detectable
    uint32_t formatCount; // times this chip has been formatted (curiosity)
    uint8_t  pad[14];
    uint16_t crc;
    };
static_assert(sizeof(FramHeader) == 32, "header must be exactly 32 bytes");

struct __attribute__((packed)) FuelRecord          // 32 B x 16 slots at 0x0020
    {
    uint32_t seq;            // newest valid slot wins at boot
    double   remainingGal;   // the fuel_calc accumulators, verbatim - doubles
    double   burnedTotalGal; // so a restore is bit-exact (see fuel_calc.cpp
                             // for why these are doubles at all)
    uint8_t  flags;          // bit0: calcValid when saved (always 1 today)
    uint8_t  pad[9];
    uint16_t crc;
    };
static_assert(sizeof(FuelRecord) == 32, "fuel record must be exactly 32 bytes");

struct __attribute__((packed)) LogPtrRecord        // 16 B x 2 slots at 0x0220
    {
    uint32_t nextSeq;  // sequence number the NEXT log record will carry
    uint32_t nextIdx;  // ring index it will be written to
    uint8_t  session;  // session of the run that last logged (boot bumps it)
    uint8_t  pad[5];
    uint16_t crc;
    };
static_assert(sizeof(LogPtrRecord) == 16, "log pointer must be exactly 16 bytes");

struct __attribute__((packed)) ImuCalRecord        // 32 B x 2 slots at 0x0240
    {
    uint32_t seq;      // newest valid slot wins
    float    up[3];    // the direction of "up" measured by the LEVEL SET, in
                       // the gauge's nominal axes (motion.cpp turns it into
                       // the rotation that levels the readings)
    uint8_t  pad[14];
    uint16_t crc;
    };
static_assert(sizeof(ImuCalRecord) == 32, "IMU calibration record must be exactly 32 bytes");
static_assert(FRAM_ADDR_IMUCAL >= FRAM_ADDR_LOGPTR + 2 * sizeof(LogPtrRecord)
              && FRAM_ADDR_IMUCAL + 2 * sizeof(ImuCalRecord) <= FRAM_ADDR_LOG,
              "the IMU calibration slots must fit between the log pointer and the ring");

static const uint8_t LOG_ALARM_BYTES = 5; // 40 bits of alarm mask

// The peak-g byte is square-root companded over this range whatever full
// scale the sensor is set to, so the format does not move with a config
// change. 0.14 g steps at 1 g, 0.4 g at 10 g, 1.4 g at 100 g.
static const float  LOG_PEAK_FULL_SCALE_G = 320.0f;
static const int8_t LOG_G_NONE            = -128; // gLon50/gLat50: no IMU data

struct __attribute__((packed)) LogRecord           // 44 B, the black box entry
    {
    uint32_t seq;          // monotonic forever (never resets except format)
    uint8_t  session;      // which run this belongs to - splits the CSV
    uint8_t  hh, mm, ss;   // RTC wall clock (the key that lines this log up
                           // with the ECU's own log); 0xFF = clock not set
    uint16_t ecuLastError; // rusEFI's most recent warning/error code - what
                           // the ECU itself was complaining about
    uint16_t rpm;
    uint8_t  oilPressPsi;  // 1 psi/count
    uint8_t  oilTempC40;   // deg C + 40 (covers -40..+215)
    uint8_t  cltC40;       // deg C + 40
    uint8_t  mapKpa;       // 1 kPa/count
    uint8_t  tpsPct;       // %
    uint8_t  lambda100;    // measured lambda x 100 (0 = no reading)
    uint8_t  lambdaTgt100; // target lambda x 100
    uint8_t  battV10;      // volts x 10 (ECU-measured 12V system)
    uint8_t  injDutyPct;   // %
    uint8_t  fuelSendPct;  // slosh-filtered sender level, %
    uint8_t  fuelCalcPct;  // calculated fuel, %
    int8_t   packAmps;     // BMS pack current, 1 A, + = discharge, clamped
    uint8_t  cellMin100;   // (min cell V - 1.0) x 100 -> 1.00..3.55 V
    uint8_t  battMaxC40;   // hottest BMS cell, deg C + 40
    uint8_t  pdmTempC40[PDM_COUNT]; // PDM-E, PDM-L board temp, deg C + 40;
                                    // 0 = that box was not reporting
    uint8_t  pdmAmps[PDM_COUNT];    // PDM-E, PDM-L total current, 1 A/count
    uint8_t  pdmEvent;     // the last PDM output event since the previous
                           // record, 0 = none. bit 6 = box (0 PDM-E, 1 PDM-L),
                           // bits 5-2 = output (0 = output 1), bits 1-0 =
                           // verdict (1 TRP, 2 OPN, 3 FLT)
    uint8_t  pdmEventAmps; // amps for that event (pdm.cpp says which amps)
    uint8_t  roofBits;     // roof switches, bit 0 = SW1 on ... bit 5 = SW6 on
    uint8_t  alarmBits[LOG_ALARM_BYTES]; // bit n = AlarmId n active this
                                         // second (byte n/8, bit n%8)
    int8_t   gLon50;       // AVERAGE longitudinal g since the previous record,
                           // x 50 (0.02 g steps, +-2.5 g), + = speeding up.
                           // LOG_G_NONE = no IMU data in the interval
    int8_t   gLat50;       // average lateral g x 50, + = turning left. Next to
                           // the oil pressure byte this is the oil-surge
                           // detector: pressure sagging in long corners
    uint8_t  gPeak;        // hardest hit since the previous record (total
                           // acceleration), companded over LOG_PEAK_FULL_SCALE_G
    uint8_t  impactId;     // low byte of the latest impact capture's number
                           // (0 = none yet): finds the capture for this second
    uint16_t crc;
    };
static_assert(sizeof(LogRecord) == 44, "log record must be exactly 44 bytes");
static_assert(sizeof(LogRecord) <= FRAM_MAX_WRITE, "the FRAM write queue must hold a whole log record");
static_assert(offsetof(FramHeader, crc) == sizeof(FramHeader) - 2 && offsetof(FuelRecord, crc) == sizeof(FuelRecord) - 2
              && offsetof(LogPtrRecord, crc) == sizeof(LogPtrRecord) - 2 && offsetof(ImuCalRecord, crc) == sizeof(ImuCalRecord) - 2
              && offsetof(LogRecord, crc) == sizeof(LogRecord) - 2,
              "framReadRecord() takes the last two bytes of a record for its CRC");
static_assert(ALARM_COUNT <= LOG_ALARM_BYTES * 8, "alarmBits holds one bit per alarm - widen it before adding more");
static_assert(PDM_COUNT == 2 && PDM_MAX_OUTPUTS <= 16, "pdmEvent packs the box into 1 bit and the output into 4");

// Ring capacity: every 44-byte slot that fits between the bookkeeping area
// and the impact capture slots. (98304 - 1024) / 44 = 2210 records.
static const uint32_t LOG_CAPACITY = (FRAM_ADDR_EVENTS - FRAM_ADDR_LOG) / sizeof(LogRecord);

// --- module state -----------------------------------------------------------------

static bool     s_mounted;             // header verified, safe to write
static const char* s_notMountedWhy;    // the chip answers and is left alone until the next power-up: why
static const char* s_standDown = "no"; // ...and the status line's word for it: "read" (a read failed
                                       // at power-up: nothing on the chip was changed) or "format" (a
                                       // format did not complete: the chip is part old, part new)
static uint32_t s_logSeq  = 1;         // seq for the NEXT log record
static uint32_t s_logIdx;              // ring index for the NEXT log record
static uint8_t  s_session = 1;         // this boot's run number
static uint32_t s_fuelSeq = 1;         // seq for the NEXT fuel record
static uint32_t s_imuCalSeq = 1;       // seq for the NEXT IMU calibration record
static bool     s_imuCalSeqUnknown;    // ...which is not known: no record was found, and a slot could not be read

// Change detection for the fuel save: NAN never compares equal to anything,
// so the very first valid state always saves.
static double s_lastSavedRemaining = NAN;
static double s_lastSavedBurned    = NAN;

static uint32_t s_worthyUntilMs;       // black box records until millis() passes this ...
static bool     s_worthy;              // ... and this says whether it has: the deadline alone
                                       // would read as "not yet" again 24.8 days later
static uint8_t  s_ticksSinceRec = 255; // big, so the first worthy tick logs immediately
static uint32_t s_engineOffRecS;       // seconds recorded since the engine last turned
                                       // (or since boot): see LOG_ENGINE_OFF_MAX_S

// --- small helpers ----------------------------------------------------------------

static uint32_t logSlotAddr(uint32_t idx)  { return FRAM_ADDR_LOG + idx * sizeof(LogRecord); }
static uint32_t fuelSlotAddr(uint32_t seq) { return FRAM_ADDR_FUEL + (seq % FRAM_FUEL_SLOTS) * sizeof(FuelRecord); }
static uint32_t ptrSlotAddr(uint32_t seq)  { return FRAM_ADDR_LOGPTR + (seq % 2) * sizeof(LogPtrRecord); }
static uint32_t calSlotAddr(uint32_t seq)  { return FRAM_ADDR_IMUCAL + (seq % 2) * sizeof(ImuCalRecord); }

// Enqueue + pump until it's on the chip, then read it back: true only if the
// chip now holds these bytes. Boot/console use only - the 1 s tick never
// calls this (it fires and forgets via framWriteAsync).
static bool writeSync(uint32_t addr, const void* src, uint8_t len)
    {
    return framWriteChecked(addr, src, len);
    }

// Scaled-integer encoders. Everything clamps: a sensor spiking outside its
// encoding range must saturate, not wrap around into a plausible lie.
static uint8_t encU8(float v)    { return (uint8_t)constrain(v, 0.0f, 255.0f); }
static uint8_t encTempC(float c) { return encU8(c + 40.0f); }
static uint8_t encX10(float v)   { return encU8(v * 10.0f); }
static uint8_t encX100(float v)  { return encU8(v * 100.0f); }
static int8_t  encAmps(float a)  { return (int8_t)constrain(a, -127.0f, 127.0f); }
static uint8_t encCell(float v)  { return encU8((v - 1.0f) * 100.0f); }

// --- black-box gating -------------------------------------------------------------

// "Spicy": any yellow/red alarm EXCEPT the CAN-link rows. NO CAN / BATT CAN
// / PDMx CAN mean the data sources are gone - there is nothing worth
// recording, and a gauge powered with everything else off would spend its
// engine-off allowance (LOG_ENGINE_OFF_MAX_S) on them at every power-up.
static bool spicyAlarmActive()
    {
    for (uint8_t i = 0; i < ALARM_COUNT; i++)
        {
        if (!g_data.alarms.active[i]) continue;
        if (i == ALARM_NO_CAN || i == ALARM_BATT_CAN || i == ALARM_PDM_CAN) continue;
        if (alarmColor(i) >= ALARM_YELLOW) return true;
        }
    return false;
    }

static bool engineTurning()
    {
    return g_data.ecuOnline() && g_data.ecu.rpm > 0;
    }

// --- fuel record persistence ------------------------------------------------------

bool framFuelLoad(double& remainingGal, double& burnedTotalGal)
    {
    if (!s_mounted)
        return false;

    // Read all 16 slots, keep the newest one that is both intact (CRC) and
    // sane (a valid CRC on insane numbers would mean a firmware bug wrote
    // garbage - refuse it rather than gauge off a lie).
    bool found = false;
    FuelRecord best = {};
    for (uint8_t slot = 0; slot < FRAM_FUEL_SLOTS; slot++)
        {
        FuelRecord rec;
        // (read again if it fails: a newest slot that did not read would hand
        // the gauge an older fuel state, and the next save would land on it)
        if (framReadRecord(FRAM_ADDR_FUEL + slot * sizeof(FuelRecord), &rec, sizeof(rec)) != FRAM_READ_GOOD)
            continue;
        if (!(rec.flags & 0x01)) continue;
        if (!isfinite(rec.remainingGal) || rec.remainingGal < 0.0
            || rec.remainingGal > FUEL_TANK_GAL * 1.25) continue;
        if (!isfinite(rec.burnedTotalGal) || rec.burnedTotalGal < 0.0
            || rec.burnedTotalGal > 100000.0) continue;
        if (!found || rec.seq > best.seq) { best = rec; found = true; }
        }

    if (!found)
        return false;

    s_fuelSeq            = best.seq + 1;
    remainingGal         = best.remainingGal;
    burnedTotalGal       = best.burnedTotalGal;
    // Prime change detection so an unchanged value doesn't re-save at boot.
    s_lastSavedRemaining = best.remainingGal;
    s_lastSavedBurned    = best.burnedTotalGal;
    return true;
    }

static void fuelSaveTick()
    {
    double rem, burned;
    bool   valid;
    fuelCalcGetState(rem, burned, valid);
    if (!valid)
        return;
    // Bit-exact compare is the right test here: these are copies of the same
    // doubles, so "unchanged" means literally identical - and engine-off
    // means unchanged, which is what makes the bus go quiet in the pits.
    if (rem == s_lastSavedRemaining && burned == s_lastSavedBurned)
        return;

    FuelRecord rec    = {};
    rec.seq            = s_fuelSeq;
    rec.remainingGal   = rem;
    rec.burnedTotalGal = burned;
    rec.flags          = 0x01;
    rec.crc            = framCrc16(&rec, sizeof(rec) - 2);

    if (!framWriteAsync(fuelSlotAddr(s_fuelSeq), &rec, sizeof(rec)))
        return; // queue hiccup: don't advance, same state retries next second

    s_fuelSeq++;
    s_lastSavedRemaining = rem;
    s_lastSavedBurned    = burned;
    g_data.fram.fuelSaves++;
    }

// --- IMU level calibration --------------------------------------------------------
// Two ping-pong slots, the log pointer's scheme: a save always lands in the
// slot the previous save did not use, and a load takes the newest slot whose
// CRC and contents pass.

bool framImuCalLoad(float up[3])
    {
    if (!g_data.fram.present || !s_mounted)
        {
        // The caller's next line is "no level calibration", and the roll
        // screen will ask for a LEVEL SET. True of this power-up; of the
        // chip, nothing is known.
        Serial.println("IMU: the level calibration on the memory chip was not read - the chip is not in use in this power-up");
        return false;
        }

    bool         found = false;
    ImuCalRecord best  = {};
    // A slot that could not be READ is asked once more, after the other one:
    // by then the bus has had a moment, and "could not be read" must not be
    // taken for "holds nothing" (see framImuCalSave). What the first look
    // found stands - a second look can add a newer record, never take one
    // away. A look is six tries at most, short of the eight failures in a
    // row that make the gauge give the chip up (config.h asserts it), and
    // none of them count beyond it (framForgetErrors): these are the last
    // reads of a power-up, and a bus that is dead for a moment longer costs
    // this power-up its level calibration, never its black box.
    bool unread[2] = { true, true };
    for (uint8_t pass = 0; pass < 2; pass++)
        {
        framForgetErrors();
        for (uint8_t slot = 0; slot < 2; slot++)
            {
            if (!unread[slot]) continue;
            ImuCalRecord rec;
            const FramRead got = framReadRecord(FRAM_ADDR_IMUCAL + slot * sizeof(ImuCalRecord), &rec, sizeof(rec));
            if (got == FRAM_READ_FAILED) continue;
            unread[slot] = false;
            if (got != FRAM_READ_GOOD) continue;
            if (rec.seq == 0) continue;
            // A direction, so its length must be 1 - anything else is not ours.
            const float len2 = rec.up[0] * rec.up[0] + rec.up[1] * rec.up[1] + rec.up[2] * rec.up[2];
            if (!isfinite(len2) || len2 < 0.9f || len2 > 1.1f) continue;
            if (!found || rec.seq > best.seq) { best = rec; found = true; }
            }
        }
    framForgetErrors();
    const bool gap = unread[0] || unread[1];
    s_imuCalSeqUnknown = gap && !found;
    if (!found)
        {
        if (gap)
            Serial.println("IMU: WARNING the level calibration records could not be read at power-up. A LEVEL SET done "
                           "in this power-up holds until the gauge is switched off, and is not saved");
        return false;
        }
    if (gap)
        {
        // The record in hand may be the older of the two. It is used - the
        // mounting seldom changes between two LEVEL SETs - and said. (A LEVEL
        // SET now is saved all the same: it goes to the slot that could not
        // be read, under a number above the one in hand, and so outranks
        // whatever either slot held.)
        Serial.println("IMU: WARNING one of the two level calibration records could not be read at power-up - the "
                       "calibration in use may not be the latest. Switching the gauge off and on reads them again");
        }

    s_imuCalSeq = best.seq + 1;
    up[0] = best.up[0];
    up[1] = best.up[1];
    up[2] = best.up[2];
    return true;
    }

void framImuCalSave(const float up[3])
    {
    if (!g_data.fram.present || !s_mounted)
        {
        // No chip in use: the calibration lasts until the next power cycle.
        // Said aloud, because the roll screen has been asking for this LEVEL
        // SET ("NOT LEVEL") whatever the chip holds.
        Serial.println("IMU: level calibration NOT saved - the memory chip is not in use in this power-up. "
                       "It holds until the gauge is switched off; do the LEVEL SET again after the next power-up");
        return;
        }
    if (s_imuCalSeqUnknown)
        {
        // The slots could not be read at power-up, so the number a new record
        // has to outrank is not known. Saved under a guess, it would lose to
        // an older record at the next power-up - or land on the newest one.
        Serial.println("IMU: level calibration NOT saved - the chip's calibration records could not be read at power-up. "
                       "It holds until the gauge is switched off; do the LEVEL SET again after the next power-up");
        return;
        }

    ImuCalRecord rec = {};
    rec.seq   = s_imuCalSeq;
    rec.up[0] = up[0];
    rec.up[1] = up[1];
    rec.up[2] = up[2];
    rec.crc   = framCrc16(&rec, sizeof(rec) - 2);
    if (framWriteAsync(calSlotAddr(s_imuCalSeq), &rec, sizeof(rec)))
        s_imuCalSeq++;
    }

// --- the black box ----------------------------------------------------------------

static bool s_dumpSuspendsLog; // console dump in progress - hold new records

static void blackBoxTick()
    {
    // Update the "worth remembering" window.
    const bool turning = engineTurning();
    if (turning || spicyAlarmActive())
        {
        s_worthyUntilMs = millis() + LOG_GRACE_MS;
        s_worthy        = true;
        }
    else if (s_worthy && (int32_t)(millis() - s_worthyUntilMs) >= 0)
        {
        // Closed, and it stays closed. Asking the deadline again on every
        // tick would open the window by itself once millis() is 2^31 ms past
        // it - a gauge left powered for 25 days would start to record.
        s_worthy = false;
        }
    const bool inWindow = s_worthy;

    // The engine-off allowance. The window above stays open for as long as
    // a yellow or red alarm does, and a parked car can hold one up for
    // hours. Every second recorded with the engine not turning is counted;
    // when the count is full the recorder stops, alarm or no alarm, and
    // starts again when the engine turns. ("Not turning" is this module's
    // own test: no fresh rpm frame counts as not turning, so a gauge that
    // has lost the ECU is limited like a parked one - it cannot tell them
    // apart.)
    if (turning)
        s_engineOffRecS = 0;
    const bool spent = !turning && s_engineOffRecS >= LOG_ENGINE_OFF_MAX_S;
    g_data.fram.logHeld = spent;
    if (spent)
        {
        // A PDM event rides in "the next record written" (pdm.cpp). With
        // the recorder stopped that record may be hours away, at the next
        // engine start, and would put the trip at a time it did not happen.
        // What cannot be recorded now is not recorded later either.
        g_data.pdmEvent.pending = false;
        }

    g_data.fram.logging = inWindow && !spent && !s_dumpSuspendsLog;
    if (g_data.fram.logging && !turning)
        s_engineOffRecS++; // this second counts, whether or not a record falls on it
    g_data.fram.logEngineOffS = s_engineOffRecS;
    if (!g_data.fram.logging)
        {
        // Whenever recording starts again - the engine turns after a hold, a
        // new alarm, the end of a dump - its first second is recorded, not
        // the second after it.
        s_ticksSinceRec = 255;
        // The g fields mean "since the previous record". While nothing is
        // being recorded, keep emptying the accumulators so the first record
        // of the next run does not carry a door slammed an hour ago.
        motionLogTake();
        return;
        }

    // Cadence: full rate while an alarm is up, relaxed when nominal.
    const uint8_t everyN = spicyAlarmActive() ? LOG_ALARM_EVERY_S : LOG_NOMINAL_EVERY_S;
    if (s_ticksSinceRec < 254) s_ticksSinceRec++; // saturate, don't wrap
    if (s_ticksSinceRec < everyN)
        return;

    const EcuData&  e = g_data.ecu;
    const BmsData&  m = g_data.bms;
    const FuelData& f = g_data.fuel;

    LogRecord rec   = {};
    rec.seq          = s_logSeq;
    rec.session      = s_session;
    rec.hh           = g_data.board.clockValid ? g_data.board.hh : 0xFF;
    rec.mm           = g_data.board.clockValid ? g_data.board.mm : 0xFF;
    rec.ss           = g_data.board.clockValid ? g_data.board.ss : 0xFF;
    rec.ecuLastError = e.lastError;
    rec.rpm          = e.rpm;
    rec.oilPressPsi  = encU8(e.oilPressPsi);
    rec.oilTempC40   = encTempC(e.oilTempC);
    rec.cltC40       = encTempC(e.cltC);
    rec.mapKpa       = encU8(e.mapKpa);
    rec.tpsPct       = encU8(e.tpsPct);
    rec.lambda100    = encX100(e.lambda);
    rec.lambdaTgt100 = encX100(e.lambdaTarget);
    rec.battV10      = encX10(e.battVolts);
    rec.injDutyPct   = encU8(e.injDutyPct);
    rec.fuelSendPct  = encU8(f.levelPct);
    rec.fuelCalcPct  = encU8(f.calcPct);
    rec.packAmps     = encAmps(m.packAmps);
    rec.cellMin100   = encCell(m.minCellVolts);
    rec.battMaxC40   = encTempC(m.maxCellTempC);
    for (uint8_t box = 0; box < PDM_COUNT; box++)
        {
        // 0 in the temperature byte doubles as "box silent", so a live box
        // never encodes below 1 (a real -40 C board is not a case this car
        // will meet).
        if (!pdmDeviceFresh(box)) continue; // rec is zeroed: both bytes stay 0
        const uint8_t t = encTempC(g_data.pdm[box].boardTempC);
        rec.pdmTempC40[box] = t ? t : 1;
        rec.pdmAmps[box]    = encU8(g_data.pdm[box].totalAmps);
        }
    PdmEventData& ev = g_data.pdmEvent;
    if (ev.pending)
        {
        rec.pdmEvent     = (uint8_t)(((ev.pdm & 0x01) << 6) | ((ev.output & 0x0F) << 2)
                                     | (ev.verdict & 0x03));
        rec.pdmEventAmps = encU8(ev.amps);
        }
    rec.roofBits = g_data.sw.roofBits;
    for (uint8_t i = 0; i < ALARM_COUNT; i++)
        if (g_data.alarms.active[i])
            rec.alarmBits[i / 8] |= (uint8_t)(1u << (i % 8));
    const MotionLogSample g = motionLogTake(); // everything since the previous record
    rec.gLon50   = g.valid ? (int8_t)lroundf(constrain(g.lonMeanG * 50.0f, -127.0f, 127.0f)) : LOG_G_NONE;
    rec.gLat50   = g.valid ? (int8_t)lroundf(constrain(g.latMeanG * 50.0f, -127.0f, 127.0f)) : LOG_G_NONE;
    rec.gPeak    = g.valid ? imuCompandU(g.peakG, LOG_PEAK_FULL_SCALE_G) : 0;
    // (0 for an impact with no capture to its number: one that is not being
    // stored because the store is off for this power-up, or whose capture a
    // clear or a format has erased since. The number may be one that another
    // capture bears already, or will)
    rec.impactId = framEventsHolds(g_data.imu.event.id) ? (uint8_t)g_data.imu.event.id : 0;
    rec.crc = framCrc16(&rec, sizeof(rec) - 2);

    if (!framWriteAsync(logSlotAddr(s_logIdx), &rec, sizeof(rec)))
        return; // queue full (shouldn't happen) - retry next tick. (The g
                // interval was consumed above: that retry's g fields cover
                // one second less. Accepted.)

    ev.pending = false; // the event went into the queue with this record
    s_logSeq++;
    s_logIdx = (s_logIdx + 1) % LOG_CAPACITY;
    s_ticksSinceRec = 0;
    if (g_data.fram.logRecords < LOG_CAPACITY) g_data.fram.logRecords++;
    g_data.fram.logSeq = s_logSeq;

    // The head pointer follows its record into the queue. If power dies
    // between the two, next boot's pointer is one behind and the record
    // above gets overwritten - one second of log, the accepted loss.
    LogPtrRecord ptr = {};
    ptr.nextSeq = s_logSeq;
    ptr.nextIdx = s_logIdx;
    ptr.session = s_session;
    ptr.crc     = framCrc16(&ptr, sizeof(ptr) - 2);
    framWriteAsync(ptrSlotAddr(ptr.nextSeq), &ptr, sizeof(ptr));
    }

// --- mount / format ---------------------------------------------------------------

// True only if every write of it was read back from the chip as written. A
// format that only half happened is worse than none: an old log pointer that
// stayed brings the old log back at the next power-up, and an old fuel slot
// that stayed outranks every fuel record written after it.
static bool formatChip(uint32_t formatCount)
    {
    Serial.println("FRAM: formatting (header, fuel slots, log pointer, IMU level calibration, impact captures)...");

    // The header is struck out first and written last. Between the two the
    // chip has no valid header, so a format that stops half-way - the bus
    // fails, the power goes - is done again by the next power-up. (Written
    // first, it made a half-formatted chip look finished: mounted as it was,
    // with the old log pointer or old fuel records still on it.) The first
    // write that fails ends it: nothing after it could make the format good,
    // and each try on a chip that has stopped taking writes costs time.
    FramHeader h   = {};
    h.magic        = FRAM_MAGIC_FORMATTING;
    h.formatCount  = formatCount;
    h.crc          = framCrc16(&h, sizeof(h) - 2);
    bool ok = writeSync(FRAM_ADDR_HEADER, &h, sizeof(h));

    // Blank the fuel slots so stale records can't win the seq race. The log
    // ring itself is NOT wiped (127 KB): resetting the head pointer makes
    // old records unreachable - the dump walks sequence continuity backward
    // from the head, and the fresh sequence numbering never matches them.
    uint8_t zeros[sizeof(FuelRecord)] = {};
    for (uint8_t slot = 0; ok && slot < FRAM_FUEL_SLOTS; slot++)
        ok = writeSync(FRAM_ADDR_FUEL + slot * sizeof(FuelRecord), zeros, sizeof(zeros));

    LogPtrRecord ptr = {};
    ptr.nextSeq = 1;
    ptr.nextIdx = 0;
    ptr.session = 0; // the first run to log will call itself session 1
    ptr.crc     = framCrc16(&ptr, sizeof(ptr) - 2);
    ok = ok && writeSync(ptrSlotAddr(0), &ptr, sizeof(ptr)); // seq 0 -> slot 0
    ok = ok && writeSync(ptrSlotAddr(1), &ptr, sizeof(ptr)); // both slots start valid

    // The IMU's level calibration and the impact captures go with the rest:
    // after a format the chip holds nothing from before.
    const uint8_t noCal[sizeof(ImuCalRecord)] = {};
    for (uint8_t slot = 0; ok && slot < 2; slot++)
        ok = writeSync(FRAM_ADDR_IMUCAL + slot * sizeof(ImuCalRecord), noCal, sizeof(noCal));
    ok = ok && framEventsFormat();

    h.magic        = FRAM_MAGIC;
    h.version      = FRAM_LAYOUT_VERSION;
    h.logRecSize   = sizeof(LogRecord);
    h.logCapacity  = LOG_CAPACITY;
    h.crc          = framCrc16(&h, sizeof(h) - 2);
    ok = ok && writeSync(FRAM_ADDR_HEADER, &h, sizeof(h));

    s_logSeq  = 1;
    s_logIdx  = 0;
    s_session = 1;
    s_fuelSeq = 1;
    s_imuCalSeq = 1;
    s_imuCalSeqUnknown = false;
    s_lastSavedRemaining = NAN; // force the next valid fuel state to save
    s_lastSavedBurned    = NAN;
    g_data.fram.logRecords = 0;
    g_data.fram.logSeq     = 1;
    g_data.fram.session    = 1;
    return ok;
    }

// The chip is there and is not to be used until the next power-up: nothing
// reads it, nothing writes it, and the console says why. The gauge runs as
// it does with no chip - fuel seeds from the sender, no black box.
static void standDown(const char* why, const char* word)
    {
    s_mounted              = false;
    s_notMountedWhy        = why;
    s_standDown            = word;
    g_data.fram.mounted    = false;
    g_data.fram.logRecords = 0;
    g_data.fram.logging    = false;
    g_data.fram.logHeld    = false;
    framEventsStandDown(); // the impact captures live on the same chip
    Serial.printf("FRAM: WARNING %s. No black box and no fuel memory until the gauge is switched off and on again\n", why);
    // (nothing can be written to say so later, and the next power-up cannot tell)
    Serial.println("FRAM: the fuel figure on the chip is not kept up meanwhile - if the next power-up restores it, "
                   "it is the one saved before this power-up, with none of this run's fuel taken off");
    }

void framLogInit()
    {
    g_data.fram.logCapacity = LOG_CAPACITY;
    if (!g_data.fram.present)
        return; // framInit already announced the bad news

    FramHeader h;
    const FramRead header = framReadRecord(FRAM_ADDR_HEADER, &h, sizeof(h));
    if (header == FRAM_READ_FAILED)
        {
        // The chip answered the probe a moment ago and now cannot be read,
        // try after try. That says nothing about what it holds - and the one
        // thing not to do with a chip that cannot be read is to write to it.
        // (A failed read used to count as "no valid header", and that as a
        // virgin chip: one glitch on the bus at power-up formatted it - on
        // the very power-up meant to read the black box out.)
        standDown("the chip could not be read at power-up and is left as it is", "read");
        return;
        }
    const bool headerOk = header == FRAM_READ_GOOD
                       && h.magic == FRAM_MAGIC
                       && h.version == FRAM_LAYOUT_VERSION
                       && h.logRecSize == sizeof(LogRecord)
                       && h.logCapacity == LOG_CAPACITY;
    s_mounted = true; // needed so format/mount below may write
    if (!headerOk)
        {
        // Virgin chip, or a layout change made the old contents unreadable -
        // or a format that was begun and did not get to its last write.
        const bool again = header == FRAM_READ_GOOD && h.magic == FRAM_MAGIC_FORMATTING;
        if (again)
            Serial.println("FRAM: the last format was not finished - doing it again");
        if (!formatChip(again ? h.formatCount : 1))
            {
            standDown("the format could not be completed (writes did not read back)", "format");
            return;
            }
        Serial.printf("FRAM: formatted - log holds %lu records (%lu min at 1 rec/%lus)\n",
                      (unsigned long)LOG_CAPACITY,
                      (unsigned long)(LOG_CAPACITY * LOG_NOMINAL_EVERY_S / 60),
                      (unsigned long)LOG_NOMINAL_EVERY_S);
        }
    else
        {
        // Recover the log head: two pointer slots, newest valid one wins.
        LogPtrRecord best  = {};
        bool         found = false;
        for (uint8_t slot = 0; slot < 2; slot++)
            {
            LogPtrRecord p;
            const FramRead got = framReadRecord(FRAM_ADDR_LOGPTR + slot * sizeof(LogPtrRecord), &p, sizeof(p));
            if (got == FRAM_READ_FAILED)
                {
                // Which slot is the newer one is exactly what cannot be told
                // now. Going by the other one alone puts the head one record
                // back whenever this was the newer: the last record written
                // is then missing from a dump, and the next write lands on it.
                standDown("the log pointer could not be read at power-up; the chip is left as it is", "read");
                return;
                }
            if (got != FRAM_READ_GOOD) continue; // damaged: power went as it was written - the other slot stands
            if (p.nextIdx >= LOG_CAPACITY || p.nextSeq == 0) continue;
            if (!found || p.nextSeq > best.nextSeq) { best = p; found = true; }
            }
        if (found)
            {
            s_logSeq  = best.nextSeq;
            s_logIdx  = best.nextIdx;
            s_session = best.session + 1; // ptr only advances when records are
                                          // written, so idle power cycles don't
                                          // burn session numbers
            g_data.fram.logRecords = min(s_logSeq - 1, LOG_CAPACITY);
            }
        else
            {
            // Both pointer slots corrupt: pathological (each write alternates
            // slots and is CRC-checked). Restart the numbering; old records
            // become unreachable but the chip stays usable.
            Serial.println("FRAM: WARNING both log pointers corrupt - restarting log");
            if (!formatChip(h.formatCount + 1))
                {
                standDown("the format could not be completed (writes did not read back)", "format");
                return;
                }
            }
        g_data.fram.logSeq  = s_logSeq;
        g_data.fram.session = s_session;
        Serial.printf("FRAM: mounted - log resumes at seq %lu (%lu/%lu records), session %u\n",
                      (unsigned long)s_logSeq, (unsigned long)g_data.fram.logRecords,
                      (unsigned long)LOG_CAPACITY, s_session);
        }
    g_data.fram.mounted = true;
    framEventsMount(); // what the impact capture slots hold, and the next capture id
    }

void framLogTick1s()
    {
    if (!g_data.fram.present || !s_mounted)
        return;
    fuelSaveTick();
    blackBoxTick();
    }

// --- serial console + chunked dumps -----------------------------------------------
// Two dumps share one state machine, pumped from framLogPoll() a few chip
// reads per superloop pass, so the 20 ms tick (and the watchdog feed inside
// it) never waits on thousands of I2C reads:
//
//   'l'  THE LOG AS CSV, oldest record first - what a person wants to read.
//        COUNTING: walk BACKWARD from the head while records are intact and
//          the sequence numbers run contiguously - that finds where readable
//          history begins (and stops cold at pre-format garbage, which can't
//          match the current numbering).
//        PRINTING: walk forward from that start, decode each record to CSV.
//
//   'r'  THE WHOLE CHIP, RAW, as hex lines - what a crash investigation
//        wants. The CSV is this firmware's view of the log; the image keeps
//        everything: the header, the fuel ring, both pointers, and any record
//        the CSV walk cannot reach (behind a corrupt one, left from before a
//        format, written an instant before the power died). It also still
//        reads when a later firmware no longer understands the layout.
//        tools/blackbox.py turns an image back into the CSV.
//
// New black-box records are held off during a dump so the ring can't
// overwrite the tail out from under the walk (fuel saves continue - fuel
// beats forensics, and so does an impact capture in progress).
//
// The impact captures have a list and a dump of their own ('e', 'E':
// fram_events.cpp), plain text for a person at a terminal. A program takes
// them with the rest of the chip: they are the top 32 KB of the 'r' image.
//
// BUILT TO BE GRABBED BY A PROGRAM as well as read by a person - the reader
// may be a phone at the side of a stage. Three things make a capture
// something you can trust:
//
//   * MARKER LINES. Everything a program needs starts with "#BBX": a BEGIN
//     line, the payload, then an END line carrying a count, a CRC-32 of the
//     payload and a status word. The chatty "log: ..." lines stay, for
//     people.
//   * PACING. The USB port's transmit buffer is finite, and a write that
//     does not fit BLOCKS the superloop for up to 120 ms and then throws the
//     bytes away (Teensy core, usb_serial_write). So a payload line is only
//     sent when Serial.availableForWrite() says it fits; otherwise the dump
//     waits its turn. A reader that falls behind slows the dump down instead
//     of punching holes in it; one that stops for DUMP_STALL_MS ends it, so
//     a forgotten dump cannot hold the black box off for ever. (Its END
//     line waits until the port drains - sent sooner it would be the very
//     write that blocks.)
//   * QUIET. main.cpp skips its 1 Hz debug snapshot while
//     framLogDumpActive(). Other modules may still print a line of their
//     own (audio, a fuel fill): it lands between two payload lines, a reader
//     skips whatever is not payload, and the checksum does not cover it.
//
// The wire format, for anyone writing a tool: docs/FRAM_BLACKBOX.md.

enum DumpPhase : uint8_t { DUMP_IDLE = 0, DUMP_COUNTING, DUMP_PRINTING, DUMP_RAW };
static DumpPhase     s_dumpPhase;
static uint32_t      s_dumpStep;     // records examined/printed (raw: lines sent) so far this phase
static uint32_t      s_dumpCount;    // COUNTING's answer: readable records
static bool          s_dumpBegun;    // the BEGIN marker has gone out
static uint32_t      s_dumpCrc;      // CRC-32 of the payload sent so far
static elapsedMillis s_dumpQuietMs;  // time since the dump last made progress
static DumpPhase     s_dumpStalled;  // a dump given up on a silent reader still owes
                                     // its END line: which dump it was (else DUMP_IDLE)

static const uint8_t  DUMP_RECS_PER_PASS = 4;    // ~4 x 0.33 ms of I2C per pass, max
static const uint8_t  RAW_LINE_BYTES     = 32;   // chip bytes per hex line. Every record on the
                                                 // chip starts on a multiple of this or is read
                                                 // whole anyway, and the 64 KB page boundary
                                                 // falls between two lines
static const uint32_t RAW_LINES          = FRAM_SIZE_BYTES / RAW_LINE_BYTES;
static const uint32_t DUMP_STALL_MS      = 5000; // reader silent this long: give up
static const uint8_t  CONSOLE_PROTO      = 1;    // bump when a "#BBX" line changes meaning
static const uint32_t KEY_ALONE_MS       = 50;   // a key counts only if no other byte came
                                                 // this long before it AND after it
static const uint8_t  KEYS_PER_PASS      = 64;   // console bytes read per superloop pass
static const uint32_t FORMAT_ARM_MS      = 5000; // 'Y' must follow 'X' within this

static const char CSV_HEADER[] =
    "seq,session,time,ecu_err,rpm,oil_psi,oil_C,clt_C,map_kPa,tps,"
    "lambda,lambda_tgt,batt_V,inj_duty,fuel_sender,fuel_calc,"
    "pack_A,cell_min_V,batt_C,pdme_C,pdml_C,pdme_A,pdml_A,"
    "pdm_event,event_A,roof_sw,g_lon,g_lat,g_peak,impact,alarm_hex,alarms\n";

// The longest thing sent in one go: a CSV row with every alarm up. Its fixed
// columns come to under 175 characters at their widest; the names column can
// reach ALARM_COUNT names of 8 characters and their '+' signs.
static const size_t DUMP_NAMES_MAX = ALARM_COUNT * 9 + 4;
static const size_t DUMP_LINE_MAX  = 184 + DUMP_NAMES_MAX;
static_assert(sizeof(CSV_HEADER) + 80 <= DUMP_LINE_MAX, "the CSV intro (two short lines + header) must fit one paced send");
static_assert(DUMP_LINE_MAX <= 2048, "a paced send must fit one of the core's USB transmit buffers");
static_assert(FRAM_SIZE_BYTES % RAW_LINE_BYTES == 0, "the raw dump sends whole lines");

static bool     s_formatArmed;   // 'X' was the last key...
static uint32_t s_formatArmedMs; // ...at this time; 'Y' within FORMAT_ARM_MS formats
static char     s_keyHeld;       // a key waiting out KEY_ALONE_MS to prove it came alone (0 = none)
static uint32_t s_keyAtMs;       // when the last byte that was not a line end was read
static bool     s_keysWaiting;   // the last pass stopped at KEYS_PER_PASS with bytes still queued

// CRC-32 as zlib, PNG and Ethernet compute it (reflected, polynomial
// 0xEDB88320), so the other end checks a capture with one library call -
// Python's zlib.crc32(), for one. Bit-at-a-time like framCrc16(): a full CSV
// dump is ~400 KB, a few milliseconds of this spread over several seconds.
// Feed it 0 to start and its own result to continue.
static uint32_t crc32Update(uint32_t crc, const void* data, size_t len)
    {
    const uint8_t* p = (const uint8_t*)data;
    crc = ~crc;
    while (len--)
        {
        crc ^= *p++;
        for (uint8_t bit = 0; bit < 8; bit++)
            crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320u : (crc >> 1);
        }
    return ~crc;
    }

bool framLogDumpActive()
    {
    return s_dumpPhase != DUMP_IDLE || framEventsDumping();
    }

// Room for one more paced send, right now? (The Teensy core answers in whole
// 2048-byte buffers, so in practice this asks "is a buffer free".)
static bool dumpRoom()
    {
    return Serial.availableForWrite() >= (int)DUMP_LINE_MAX;
    }

// Send one CSV payload line - it already ends in '\n' - and fold it into the
// CRC. Only ever called after dumpRoom() said yes.
static void dumpSendCsv(const char* line, size_t len)
    {
    s_dumpCrc = crc32Update(s_dumpCrc, line, len);
    Serial.write((const uint8_t*)line, len);
    s_dumpQuietMs = 0;
    }

static void dumpBegin(DumpPhase phase)
    {
    s_dumpPhase        = phase;
    s_dumpStep         = 0;
    s_dumpCount        = 0;
    s_dumpBegun        = false;
    s_dumpCrc          = 0;
    s_dumpQuietMs      = 0;
    s_dumpStalled      = DUMP_IDLE; // a new dump supersedes an END line still owed
    s_dumpSuspendsLog  = true;
    }

// The END marker a program is waiting for, then the plain-language line, for
// a dump that was in 'phase'. 'status' is "ok" only for a complete dump;
// anything else tells the reader to throw the capture away and ask again.
static void dumpPrintEnd(DumpPhase phase, const char* status, const char* why)
    {
    if (phase == DUMP_RAW)
        Serial.printf("#BBX RAW END lines=%lu crc32=%08lX status=%s\nraw: dump %s\n",
                      (unsigned long)s_dumpStep, (unsigned long)s_dumpCrc, status, why);
    else
        Serial.printf("#BBX CSV END rows=%lu crc32=%08lX status=%s\nlog: dump %s\n",
                      (unsigned long)((phase == DUMP_PRINTING) ? s_dumpStep : 0),
                      (unsigned long)s_dumpCrc, status, why);
    }

// End whichever dump is running and say so.
static void dumpStop(const char* status, const char* why)
    {
    dumpPrintEnd(s_dumpPhase, status, why);
    s_dumpPhase       = DUMP_IDLE;
    s_dumpSuspendsLog = false;
    }

// One backward step of the COUNTING walk. COUNT_DONE once the start of
// readable history is found (a record that is missing, corrupt, or from a
// different numbering era breaks the chain). A read that FAILS is a
// different thing and must not be mistaken for that: the bus hiccuped, and
// calling it "history starts here" would hand back a short dump that looks
// complete.
enum CountStep : uint8_t { COUNT_MORE = 0, COUNT_DONE, COUNT_READ_ERROR };

static CountStep dumpCountStep()
    {
    if (s_dumpStep >= LOG_CAPACITY || s_dumpStep >= s_logSeq - 1)
        return COUNT_DONE; // walked the whole ring / reached record #1

    const uint32_t idx      = (s_logIdx + LOG_CAPACITY - 1 - s_dumpStep) % LOG_CAPACITY;
    const uint32_t expected = s_logSeq - 1 - s_dumpStep;
    LogRecord      rec;
    // Tried again if the transfer fails, and looked at twice if the bytes do
    // not add up: one bad transfer must not end the dump, and one flipped
    // bit must not pass for the place where history starts.
    const FramRead got = framReadRecord(logSlotAddr(idx), &rec, sizeof(rec));
    if (got == FRAM_READ_FAILED)
        return COUNT_READ_ERROR;
    if (got != FRAM_READ_GOOD || rec.seq != expected)
        return COUNT_DONE;

    s_dumpStep++;
    return COUNT_MORE;
    }

// One record, decoded to its CSV row (newline included). Returns the length.
static size_t formatCsvRow(const LogRecord& r, char* line, size_t size)
    {
    // Every cell is written so a spreadsheet import cannot misread it: no
    // cell starts with '-', '+' or '=' unless it is a number, and nothing
    // that is not a number can pass for one.
    char clock[12] = ""; // "hh:mm:ss" - sized for the full uint8 range so a
                         // corrupt-but-CRC-valid byte can't truncate it.
                         // Clock not set: an EMPTY cell (a row of dashes
                         // reads as a broken formula in a spreadsheet).
    if (r.hh != 0xFF) snprintf(clock, sizeof(clock), "%02u:%02u:%02u", r.hh, r.mm, r.ss);

    // Decode the alarm bitmask into names: "OIL LOW+FUEL LOW". The PDM
    // rows' text is composed at run time and says which load is in trouble
    // NOW - which may not be the one that was in trouble when this record
    // was written. History gets the catalogue's fixed class name instead,
    // "(ENGINE)"; the pdm_event column is the record of which load it was.
    char names[DUMP_NAMES_MAX] = "";
    for (uint8_t i = 0; i < ALARM_COUNT; i++)
        {
        if (!(r.alarmBits[i / 8] & (1u << (i % 8)))) continue;
        char one[10];
        strncpy(one, alarmCatalogName(i), 9);
        one[9] = 0;
        for (int8_t t = strlen(one) - 1; t >= 0 && one[t] == ' '; t--) one[t] = 0;
        if (names[0]) strlcat(names, "+", sizeof(names));
        strlcat(names, one, sizeof(names));
        }

    // PDM columns: a silent box prints empty temperature/current cells;
    // the event prints as "PDME:PUMP:TRP" or stays empty.
    char pdmT[PDM_COUNT][6], pdmA[PDM_COUNT][6];
    for (uint8_t box = 0; box < PDM_COUNT; box++)
        {
        pdmT[box][0] = pdmA[box][0] = 0;
        if (r.pdmTempC40[box] == 0) continue;
        snprintf(pdmT[box], sizeof(pdmT[box]), "%d", (int)r.pdmTempC40[box] - 40);
        snprintf(pdmA[box], sizeof(pdmA[box]), "%u", r.pdmAmps[box]);
        }
    char event[16] = "", eventA[6] = "";
    if (r.pdmEvent & 0x03)
        {
        const uint8_t box = (r.pdmEvent >> 6) & 0x01;
        const uint8_t out = (r.pdmEvent >> 2) & 0x0F;
        snprintf(event, sizeof(event), "%s:%.4s:%s", pdmName(box),
                 (out < PDM_MAX_OUTPUTS) ? PDM_OUTPUTS[box][out].tag : "????",
                 pdmVerdictName(r.pdmEvent & 0x03));
        snprintf(eventA, sizeof(eventA), "%u", r.pdmEventAmps);
        }

    // IMU columns: average lon/lat g over the record's interval and the
    // hardest hit in it - all three empty when the IMU sent nothing - and
    // the number (low byte) of the latest impact capture, empty while there
    // is none; 'e' on the console lists the captures.
    char gLon[8] = "", gLat[8] = "", gPeak[8] = "", impact[6] = "";
    if (r.gLon50 != LOG_G_NONE)
        {
        snprintf(gLon,  sizeof(gLon),  "%.2f", r.gLon50 / 50.0f);
        snprintf(gLat,  sizeof(gLat),  "%.2f", r.gLat50 / 50.0f);
        snprintf(gPeak, sizeof(gPeak), "%.1f", imuExpandU(r.gPeak, LOG_PEAK_FULL_SCALE_G));
        }
    if (r.impactId) snprintf(impact, sizeof(impact), "%u", r.impactId);

    const int n = snprintf(line, size,
                           "%lu,%u,%s,%u,%u,%u,%d,%d,%u,%u,%.2f,%.2f,%.1f,%u,%u,%u,%d,%.2f,%d,"
                           "%s,%s,%s,%s,%s,%s,%u,%s,%s,%s,%s,0x%02X%02X%02X%02X%02X,%s\n",
                           (unsigned long)r.seq, r.session, clock, r.ecuLastError, r.rpm,
                           r.oilPressPsi, (int)r.oilTempC40 - 40, (int)r.cltC40 - 40,
                           r.mapKpa, r.tpsPct,
                           r.lambda100 / 100.0f, r.lambdaTgt100 / 100.0f, r.battV10 / 10.0f,
                           r.injDutyPct, r.fuelSendPct, r.fuelCalcPct,
                           (int)r.packAmps, 1.0f + r.cellMin100 / 100.0f,
                           (int)r.battMaxC40 - 40,
                           pdmT[PDM_E], pdmT[PDM_L], pdmA[PDM_E], pdmA[PDM_L],
                           event, eventA, r.roofBits, gLon, gLat, gPeak, impact,
                           r.alarmBits[4], r.alarmBits[3], r.alarmBits[2],
                           r.alarmBits[1], r.alarmBits[0], names);
    if (n < 0) return 0;
    if ((size_t)n >= size) // cannot happen (see DUMP_LINE_MAX); if it ever does, keep the row a row
        {
        line[size - 2] = '\n';
        return size - 1;
        }
    return (size_t)n;
    }

// One step of the PRINTING phase: the intro, a row, or the end.
static void csvStep()
    {
    if (!s_dumpBegun)
        {
        // The plain line goes first on purpose: if an earlier, unpaced print
        // was cut short by a full buffer, its stump joins THAT line and the
        // marker still starts a line of its own.
        Serial.printf("log: %lu readable records, oldest first:\n#BBX CSV BEGIN rows=%lu\n",
                      (unsigned long)s_dumpCount, (unsigned long)s_dumpCount);
        dumpSendCsv(CSV_HEADER, sizeof(CSV_HEADER) - 1);
        s_dumpBegun = true;
        return;
        }
    if (s_dumpStep >= s_dumpCount)
        {
        dumpStop("ok", (s_dumpCount == 0 && g_data.fram.logRecords != 0)
                           ? "done (no contiguous history)" : "done");
        return;
        }

    const uint32_t idx = (s_logIdx + LOG_CAPACITY - s_dumpCount + s_dumpStep) % LOG_CAPACITY;
    LogRecord      r;
    // COUNTING vouched for this record a moment ago - its CRC, its number -
    // and nothing has written to the log since: the recorder waits while a
    // dump runs. If it reads differently now, the bus handed over a bad byte,
    // and a row built from that would go out under a checksum that says "ok".
    // So it is read again, up to three tries, before the dump is given up.
    if (framReadRecord(logSlotAddr(idx), &r, sizeof(r)) != FRAM_READ_GOOD
        || r.seq != s_logSeq - s_dumpCount + s_dumpStep)
        {
        dumpStop("read-error", "ABORTED (read error)");
        return;
        }
    char line[DUMP_LINE_MAX];
    dumpSendCsv(line, formatCsvRow(r, line, sizeof(line)));
    s_dumpStep++;
    }

// One step of the raw dump: the intro, one line of chip, or the end.
//
//   AAAAA:<32 bytes as 64 hex digits>:CCCC
//
// AAAAA is the chip address of the first byte. CCCC is framCrc16() over the
// address (3 bytes, big-endian) followed by the 32 data bytes, so every line
// vouches for itself: lines from two patchy captures can be merged, and a
// line that is cut short or spliced to another cannot pass for good data.
// The END marker's CRC-32 covers the chip bytes themselves, in order.
static void rawStep()
    {
    if (!s_dumpBegun)
        {
        Serial.printf("raw: the whole chip as hex, %lu lines (send 'q' to abort)\n"
                      "#BBX RAW BEGIN size=%lu line=%u\n",
                      (unsigned long)RAW_LINES, (unsigned long)FRAM_SIZE_BYTES, RAW_LINE_BYTES);
        s_dumpBegun   = true;
        s_dumpQuietMs = 0;
        return;
        }
    if (s_dumpStep >= RAW_LINES)
        {
        dumpStop("ok", "done");
        return;
        }

    const uint32_t addr = s_dumpStep * RAW_LINE_BYTES;
    uint8_t        raw[3 + RAW_LINE_BYTES]; // address + data: what the line CRC covers
    raw[0] = (uint8_t)(addr >> 16);
    raw[1] = (uint8_t)(addr >> 8);
    raw[2] = (uint8_t)addr;
    if (!framReadSure(addr, &raw[3], RAW_LINE_BYTES)) // (three tries: one bad transfer in 4096 must not cost the image)
        {
        dumpStop("read-error", "ABORTED (read error)");
        return;
        }
    s_dumpCrc = crc32Update(s_dumpCrc, &raw[3], RAW_LINE_BYTES);

    static const char HEX_DIGITS[] = "0123456789ABCDEF";
    char   line[5 + 1 + 2 * RAW_LINE_BYTES + 1 + 4 + 2];
    size_t n = (size_t)snprintf(line, sizeof(line), "%05lX:", (unsigned long)addr);
    for (uint8_t i = 0; i < RAW_LINE_BYTES; i++)
        {
        line[n++] = HEX_DIGITS[raw[3 + i] >> 4];
        line[n++] = HEX_DIGITS[raw[3 + i] & 0x0F];
        }
    n += (size_t)snprintf(&line[n], sizeof(line) - n, ":%04X\n", framCrc16(raw, sizeof(raw)));
    Serial.write((const uint8_t*)line, n);
    s_dumpQuietMs = 0;
    s_dumpStep++;
    }

static void dumpPump()
    {
    // New records wait while a dump runs, so a reader that has stopped
    // taking bytes (phone asleep, cable out) must not be waited on for ever.
    // Give up and let the black box record again - but say nothing yet: the
    // port is full, and a write into a full port is the one thing here that
    // would stall the superloop (and then be thrown away). framLogPoll()
    // sends the END line once there is room for it.
    if (s_dumpQuietMs > DUMP_STALL_MS)
        {
        s_dumpStalled     = s_dumpPhase;
        s_dumpPhase       = DUMP_IDLE;
        s_dumpSuspendsLog = false;
        return;
        }

    for (uint8_t n = 0; n < DUMP_RECS_PER_PASS && s_dumpPhase != DUMP_IDLE; n++)
        {
        if (s_dumpPhase == DUMP_COUNTING)
            {
            s_dumpQuietMs = 0; // reading the chip, not waiting on anyone
            const CountStep step = dumpCountStep();
            if (step == COUNT_MORE)
                continue;
            if (step == COUNT_READ_ERROR)
                {
                dumpStop("read-error", "ABORTED (read error)");
                return;
                }
            s_dumpCount = s_dumpStep;
            s_dumpPhase = DUMP_PRINTING;
            s_dumpStep  = 0;
            continue;
            }

        // Everything from here on sends, and sends only when it fits.
        if (!dumpRoom())
            return;
        if (s_dumpPhase == DUMP_RAW) rawStep();
        else                         csvStep();
        }
    }

static void printFuelSlots()
    {
    Serial.println("fuel slots (slot: seq remaining/burned):");
    for (uint8_t slot = 0; slot < FRAM_FUEL_SLOTS; slot++)
        {
        FuelRecord rec;
        // (read as the power-up reads it: one flipped bit must not list a
        // slot that holds a record as empty)
        const FramRead got = framReadRecord(FRAM_ADDR_FUEL + slot * sizeof(FuelRecord), &rec, sizeof(rec));
        if (got == FRAM_READ_FAILED)
            { Serial.printf("  %2u: read error\n", slot); continue; }
        if (got != FRAM_READ_GOOD)
            { Serial.printf("  %2u: empty/invalid\n", slot); continue; }
        Serial.printf("  %2u: seq %-8lu %7.3f gal remaining, %8.3f burned%s\n",
                      slot, (unsigned long)rec.seq,
                      rec.remainingGal, rec.burnedTotalGal,
                      (rec.seq + 1 == s_fuelSeq) ? "  <- newest" : "");
        }
    Serial.printf("next fuel seq %lu -> slot %lu\n",
                  (unsigned long)s_fuelSeq, (unsigned long)(s_fuelSeq % FRAM_FUEL_SLOTS));
    }

// One line of status a program can parse - what a grab tool asks first. It
// says which dialect this firmware speaks (older firmware answers 'i' with
// the help text instead), how much there is to fetch, and what the gauge's
// clock reads right now: records carry a time of day but no date, so the
// difference between this and the reader's own clock is what lines the log
// up with the ECU's.
static void printInfo()
    {
    const FramData& fr = g_data.fram;
    char clock[12];
    if (g_data.board.clockValid)
        snprintf(clock, sizeof(clock), "%02u:%02u:%02u",
                 g_data.board.hh, g_data.board.mm, g_data.board.ss);
    else
        strcpy(clock, "unset");
    Serial.printf("#BBX INFO proto=%u layout=%u recsize=%u capacity=%lu chip=%lu present=%u mounted=%u "
                  "records=%lu nextseq=%lu nextidx=%lu session=%u logging=%u rtc=%s uptime=%lu "
                  "held=%u offrec=%lu offmax=%lu standdown=%s\n",
                  CONSOLE_PROTO, FRAM_LAYOUT_VERSION, (unsigned)sizeof(LogRecord),
                  (unsigned long)LOG_CAPACITY, (unsigned long)FRAM_SIZE_BYTES,
                  fr.present, s_mounted,
                  (unsigned long)fr.logRecords, (unsigned long)s_logSeq, (unsigned long)s_logIdx,
                  s_session, fr.logging, clock, (unsigned long)(millis() / 1000),
                  fr.logHeld, (unsigned long)fr.logEngineOffS, (unsigned long)LOG_ENGINE_OFF_MAX_S,
                  s_standDown);
    }

static void printHelp()
    {
    Serial.println("FRAM console:  l = dump black box as CSV   r = dump the whole chip (raw hex)");
    Serial.println("               f = show fuel slots   i = status line   q = abort a dump");
    framEventsConsoleHelp();
    Serial.println("               X then Y = FORMAT (erases everything on the chip)");
    Serial.println("               one key at a time - keys sent in a burst are ignored");
    }

// One key, already known to have come alone (see framLogPoll).
static void consoleKey(char c)
    {
    // FORMAT is two keys, 'X' then 'Y', with nothing in between: every key
    // spends the arming, whatever it is. Clearing the impact captures is
    // 'C' then 'Y' on the same terms (fram_events.cpp keeps that arming),
    // so 'Y' only ever confirms the key sent straight before it.
    const bool armed = s_formatArmed && millis() - s_formatArmedMs < FORMAT_ARM_MS;
    s_formatArmed = false;
    if (c != 'Y')
        framEventsDisarmClear();

    if (s_dumpPhase != DUMP_IDLE) // any key aborts a running dump
        {
        dumpStop("aborted", "ABORTED");
        return;
        }
    if (framEventsDumping()) // ... the impact captures' one too
        {
        framEventsDumpAbort("ABORTED");
        return;
        }
    if (c == 'q' || c == 'Q') // "abort" with nothing running: nothing to say
        return;
    if (c == 'i' || c == 'I') // answers even with no chip: that is news too
        {
        printInfo();
        return;
        }
    if (!g_data.fram.present || !s_mounted)
        {
        if (s_notMountedWhy)
            Serial.printf("FRAM: not available - %s%s. Switch the gauge off and on, then try again\n", s_notMountedWhy,
                          g_data.fram.present ? "" : " - and the chip has since stopped answering");
        else if (s_mounted)
            // In use at power-up, and given up on since (fram.cpp). Not "no
            // chip": the log is on it, and the next power-up tries it again.
            Serial.printf("FRAM: not available - the chip has stopped answering (%u failed transfers in a row) and is "
                          "given up on until the gauge is switched off and on again\n", FRAM_MAX_CONSEC_ERRS);
        else
            Serial.println("FRAM: not available");
        return;
        }

    if (c == 'Y' && framEventsConfirmClear()) // 'C' came before it: the captures are cleared
        return;
    if (framEventsConsoleKey(c)) // e / E / C: the impact captures
        return;

    switch (c)
        {
        case 'l': case 'L':
            dumpBegin(DUMP_COUNTING);
            Serial.println(g_data.fram.logRecords ? "log: scanning ring (send 'q' to abort)..."
                                                  : "log: empty - nothing to dump");
            break;
        case 'r': case 'R': dumpBegin(DUMP_RAW); break;
        case 'f': case 'F': printFuelSlots();    break;
        case 'X':
            s_formatArmed   = true;
            s_formatArmedMs = millis();
            Serial.println("FORMAT ARMED: send 'Y' within 5 s to erase the FRAM");
            break;
        case 'Y':
            if (armed)
                {
                FramHeader h;
                uint32_t   count = 1;
                if (framReadRecord(FRAM_ADDR_HEADER, &h, sizeof(h)) == FRAM_READ_GOOD && h.magic == FRAM_MAGIC)
                    count = h.formatCount + 1;
                if (formatChip(count))
                    Serial.println("FRAM: format complete");
                else
                    {
                    // Half a format is not a chip to go on writing to: what
                    // the gauge now believes and what the chip holds differ.
                    standDown("the format could not be completed (writes did not read back)", "format");
                    Serial.println("FRAM: FORMAT FAILED - switch the gauge off and on. It then formats the chip by itself; "
                                   "if the old log is still there instead, send X then Y again");
                    }
                }
            else Serial.println("format not armed (send 'X' first)");
            break;
        default: printHelp(); break;
        }
    }

void framLogPoll()
    {
    if (s_dumpPhase != DUMP_IDLE)
        dumpPump();
    else if (s_dumpStalled != DUMP_IDLE && dumpRoom())
        {
        // The reader is taking bytes again: now it can be told what happened.
        dumpPrintEnd(s_dumpStalled, "stalled", "ABORTED (reader stopped taking data)");
        s_dumpStalled = DUMP_IDLE;
        }
    framEventsDumpPump(); // the impact captures' own dump ('E'), a block per pass

    // A KEY ONLY COUNTS IF IT COMES ALONE: no other byte within KEY_ALONE_MS
    // before it or after it (CR and LF aside, so a terminal that sends whole
    // lines still works). The reason is the tty at the far end. On Linux a
    // port opens with ECHO on, and a program that does not switch it to raw
    // mode - "cat /dev/ttyACM0" is enough - has the kernel send every line
    // this gauge prints straight back as if it had been typed. Taking keys
    // as they came, each echoed letter was answered with more text (the
    // help alone is 200 bytes per unknown key), the loop below never ran
    // dry, and - because the help names the format keys and the "FORMAT
    // ARMED" line repeats one of them - the chip was erased within seconds
    // of the port being opened. (tools/tests plays this through on a real
    // tty.) Echo comes back a line at a time; a person or a grab tool sends
    // one byte and waits. So a byte on the heels of another marks both as
    // noise, and a single key is acted on KEY_ALONE_MS late.
    //
    // KEYS_PER_PASS is the second half: whatever the host sends, this
    // function takes a bounded bite and the superloop goes on. The rest
    // waits in the USB receive buffers, which is what slows the sender down.
    //
    // All this loop can know is when a byte was READ, not when it arrived,
    // and the superloop is not always quick. So "alone" is judged the careful
    // way round: a byte also fails if the one before it is still waiting out
    // its 50 ms (the two may have arrived together and been read a slow pass
    // apart - then both go), or if the last pass left bytes in the queue (it
    // is the next piece of that burst, however long ago that pass was). A
    // slow pass can cost a real key; it cannot turn noise into one. And any
    // byte that fails calls off an armed FORMAT, like a key would.
    for (uint8_t n = 0; n < KEYS_PER_PASS && Serial.available(); n++)
        {
        const char c = Serial.read();
        if (c == '\r' || c == '\n') continue;
        const uint32_t now   = millis();
        const bool     alone = !s_keysWaiting && !s_keyHeld && (now - s_keyAtMs >= KEY_ALONE_MS);
        s_keysWaiting = false;
        s_keyHeld     = alone ? c : 0;
        if (!alone)
            {
            s_formatArmed = false;
            framEventsDisarmClear();
            }
        s_keyAtMs = now;
        }
    s_keysWaiting = Serial.available() > 0;
    if (s_keyHeld && millis() - s_keyAtMs >= KEY_ALONE_MS)
        {
        const char c = s_keyHeld;
        s_keyHeld = 0;
        consoleKey(c);
        }
    }
