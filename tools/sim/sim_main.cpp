// ---------------------------------------------------------------------------
// Rally CAN Gauge - "virtual gauge": the real black-box code on a laptop
// ---------------------------------------------------------------------------
// This program links the gauge's own src/fram_log.cpp and src/fram.cpp (plus
// the alarm/PDM tables they print from, and the impact-capture store and
// motion code the recorder calls) against the stand-ins in fake/, and plays
// the part of main.cpp's superloop around them. Two uses:
//
//   1. Making chip images. Each run is ONE power cycle: load an image (or
//      start from a blank chip), boot, play a list of steps - drive for ten
//      minutes, raise an alarm, cut the power - and save the image. Run it
//      again on the saved image for the next power cycle. Because the
//      records are written by the firmware's own code, the images are the
//      real thing, byte for byte.
//
//   2. Being a gauge on a serial port. The "serve" step turns stdin/stdout
//      into the USB port: the host tools' tests point it at a pseudo-
//      terminal and talk to it exactly as they would to a Teensy.
//
// Everything but "serve" is deterministic: time is a counter
// (fake/Arduino.h), the "sensor values" are fixed formulas of it, and
// nothing reads the wall clock.
//
//   sim [--image in.bin] [--save out.bin] [--no-debug] [--boot-fail SKIP:N[:hang]] [--boot-flip N]
//       [--boot-short SKIP:N] [--boot-down SKIP:MS] step...
//
//   --boot-fail SKIP:N   at power-up, N I2C transfers fail after the first
//             SKIP have gone through. A read is two transfers (the address,
//             then the data), and power-up reads in this order: the probe,
//             the header, log pointer slot 0, log pointer slot 1 - so 2:1
//             fails the header read once, and 6:1 the read of pointer slot 1.
//             They end in an error (a NACK: the chip did not answer); with
//             :hang after it they never end at all (a wedged bus), and the
//             firmware has to time out and reset the bus. Given more than
//             once, each further stretch counts its SKIP from the end of
//             the one before
//   --boot-flip N   the Nth read at power-up arrives with one bit flipped
//             (1 is the probe, 2 the header, 3 and 4 the log pointer slots)
//   --boot-short SKIP:N   at power-up, N reads come one byte short with no
//             error, after the first SKIP have gone through (1:1 is the
//             header once, 1:2 the header twice running)
//
//   --boot-down SKIP:MS   at power-up the bus is dead for MS ms, beginning
//             with the transfer after the first SKIP: every transfer in
//             that time fails. The time is the gauge's own: the pauses the
//             firmware makes between tries are what uses it up
//
//   clock:HH:MM:SS  set the RTC          clock:unset   RTC never set
//   idle:N    N seconds powered, ECU talking, engine stopped, no alarms
//   drive:N   N seconds of nominal running (records every 2 s)
//   alarm:N   N seconds running with OIL LOW up (records every second)
//   bench:N   N seconds as on a bare bench: no CAN, dial and sender open
//   parked:N  N seconds powered in the car with the engine stopped, the ECU
//             talking and FUEL LOW up: an alarm that stays, engine off
//   lost:N    N seconds after the ECU went quiet (a cut harness, a dead feed):
//             its last values stay as they were, NO CAN comes up after 3 s
//   nodash:N  N seconds running with ONE of the ECU's messages missing (the
//             target-AFR broadcast): the rpm is live, and NO CAN is up all
//             the same after 3 s - the firmware raises it for any of them
//   event:BOX:OUT:VERDICT:AMPS   a PDM output event for the next record
//   imu:LON,LAT[,UP]  the IMU is alive from here on and reads this steady
//             acceleration in g (forward, to the left, up; UP is 1 if left
//             out), so the records get their g columns      imu:off  it stops
//   hit:G[:MS]  a vertical hit of G g on top of that for MS ms (10 if left
//             out), starting with the next sample: 6 g or more starts an
//             impact capture, which takes 4 more seconds to complete
//   key:TEXT  the host sends these bytes     pump:MS  run the loop MS ms
//   stall:MS  MS ms go by with the loop not running (one slow pass)
//             (the console only takes a key that comes alone: one character
//             per key step, and a pump of 100 ms or more after it)
//   host:N    the host takes N bytes per loop pass (0 = stopped reading)
//   txbuf:N   size of the modelled USB transmit buffer (0 = unlimited)
//   txexact   report transmit room to the byte (stricter than the Teensy)
//   fail:N    the next N I2C transfers fail
//   failafter:SKIP:N   ...the N after the next SKIP (to pick one transfer out
//             of a format); failafter:SKIP:N:hang - they never end (see
//             --boot-fail)
//   shortread:SKIP:N   N reads come one byte short, after the next SKIP
//   calsave[:DEG]  what a finished LEVEL SET does to the chip: the level
//             calibration is saved (the gesture itself is not simulated), for
//             a gauge mounted DEG degrees nose-up (0 if left out)
//   failwrites:N[:SKIP]  the next N writes to the chip fail, while reads
//             work - the N after the next SKIP, if that is given
//   flipread:N    the Nth read from now arrives with one bit flipped
//   tear:N    the next log record write stops after N bytes and the power is
//             gone: nothing later reaches the chip (44, the size of a record =
//             it lands whole and its pointer update is what is lost)
//   tearptr:N, tearfuel:N   the same for the next log pointer / fuel slot write
//   serve[:SPEED]  be a serial port on stdin/stdout until it closes; gauge
//             time then runs with the wall clock, SPEED times as fast
//
// Whatever the "host" received goes to stdout; notes go to stderr.
// ---------------------------------------------------------------------------

#include <Arduino.h>
#include <imx_rt1060/imx_rt1060_i2c_driver.h>

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <time.h>
#include <unistd.h>

#include <string>
#include <vector>

#include "config.h"
#include "vehicle_data.h"
#include "alarms.h"
#include "fram.h"
#include "fram_log.h"
#include "fuel_calc.h"
#ifndef SIM_LEGACY
#include "fram_events.h"
#include "imu.h"
#include "motion.h"
#endif

// --- the globals the stand-in headers declare -------------------------------------

uint32_t   g_simMillis = 1000; // not 0: a timestamp of 0 means "never heard"
uint32_t   g_simWaitedMs = 0;  // see delay() in fake/Arduino.h
SimSerial  Serial;
SimSerial  Serial7;
SimFramBus Master;

// --- fuel_calc.cpp's part ---------------------------------------------------------
// The logger only asks fuel_calc for the two accumulators; these stand in.

static double s_fuelRemaining = 9.5;
static double s_fuelBurned    = 120.0;
static bool   s_fuelValid     = false;

void fuelCalcGetState(double& remainingGal, double& burnedTotalGal, bool& valid)
    {
    remainingGal   = s_fuelRemaining;
    burnedTotalGal = s_fuelBurned;
    valid          = s_fuelValid;
    }

// --- the pretend car --------------------------------------------------------------

enum Profile : uint8_t { PROFILE_IDLE = 0, PROFILE_DRIVE, PROFILE_ALARM, PROFILE_BENCH, PROFILE_LOST, PROFILE_PARKED,
                         PROFILE_NODASH };

static Profile  s_profile      = PROFILE_IDLE;
static bool     s_debugPrint   = true;   // the 1 Hz snapshot main.cpp prints
static bool     s_clockSet     = true;
static uint32_t s_clockSecs    = 9 * 3600; // seconds since midnight
static uint32_t s_runSecs;               // seconds simulated since boot
static uint32_t s_lostAt;                // s_runSecs when the ECU went quiet (PROFILE_LOST), or one message did (PROFILE_NODASH)
static bool     s_lostBlind;             // NO CAN was up already when the ECU went quiet: it stays up
static uint32_t s_eventAlarmSecs;        // a PDM event keeps its alarm row up this long

static size_t   s_hostRate     = (size_t)-1; // bytes the host takes per pass
static std::string s_hostGot;            // everything the host has received
static int      s_serveFd      = -1;     // >= 0: write host bytes here as they come

// Deterministic wobble: a triangle wave of the given period and amplitude.
static float wobble(uint32_t t, uint32_t period, float amplitude)
    {
    const uint32_t phase = t % period;
    const float    x     = (float)phase / (float)period;              // 0..1
    return amplitude * ((x < 0.5f) ? (4.0f * x - 1.0f) : (3.0f - 4.0f * x)); // -a..+a
    }

static void stampEcuFresh()
    {
    for (uint8_t f = 0; f < ECU_F_COUNT; f++)
        g_data.ecu.frameLastRxMs[f] = millis();
    }

static void stampPdmFresh(uint8_t box)
    {
    for (uint8_t row = 0; row < PDM_FRAME_COUNT; row++)
        g_data.pdm[box].frameLastRxMs[row] = millis();
    }

// Paint g_data the way the input modules would for this second.
static void applyProfile()
    {
    const uint32_t t = s_runSecs;
    EcuData&  e = g_data.ecu;
    BmsData&  m = g_data.bms;
    FuelData& f = g_data.fuel;

    for (uint8_t i = 0; i < ALARM_COUNT; i++)
        g_data.alarms.active[i] = false;

    if (s_profile == PROFILE_BENCH)
        {
        // Nothing but 12 V: every link alarm, plus the gauge's own analog
        // inputs reading open. The link rows do not make the black box
        // record; DIALFAIL does.
        e.rpm = 0;
        g_data.alarms.active[ALARM_NO_CAN]    = true;
        g_data.alarms.active[ALARM_PDM_CAN]   = true;
        g_data.alarms.active[ALARM_BATT_CAN]  = true;
        g_data.alarms.active[ALARM_DIAL_FAIL] = true;
        f.levelPct = 0.0f;
        return;
        }

    if (s_profile == PROFILE_LOST)
        {
        // The ECU has gone quiet and nothing else has. Its frames stop being
        // stamped fresh; what it last said stays in g_data exactly as the real
        // CAN code leaves it (nothing ever clears ecu.rpm), and the black box
        // goes on logging those values. NO CAN needs 3 s of silence to come up
        // (its setMs in alarms.cpp); alarms fed by ECU data gate themselves off.
        stampPdmFresh(PDM_E);
        stampPdmFresh(PDM_L);
        g_data.bms.frameLastRxMs[BMS_F_PACK] = millis();
        g_data.alarms.active[ALARM_NO_CAN] = s_lostBlind || (t - s_lostAt) >= 3;
        return;
        }

    if (s_profile == PROFILE_NODASH)
        {
        // Every rusEFI frame arrives; the MS dash frame with the AFR target does
        // not. ecuOnline() (the rpm frame) holds, ecuDataComplete() does not,
        // and that is what NO CAN watches (alarms.cpp, condNoCan; setMs 3 s).
        const uint32_t afrSeen = g_data.ecu.frameLastRxMs[ECU_F_AFR_TARGET];
        stampEcuFresh();
        g_data.ecu.frameLastRxMs[ECU_F_AFR_TARGET] = afrSeen;
        g_data.alarms.active[ALARM_NO_CAN] = (t - s_lostAt) >= 3;
        }
    else
        stampEcuFresh();
    stampPdmFresh(PDM_E);
    if (t % 97 < 90) stampPdmFresh(PDM_L); // PDM-L drops out now and then
    g_data.bms.frameLastRxMs[BMS_F_PACK] = millis();

    const bool running = (s_profile != PROFILE_IDLE && s_profile != PROFILE_PARKED);
    e.rpm          = running ? (uint16_t)(3600.0f + wobble(t, 23, 2400.0f)) : 0;
    e.oilPressPsi  = running ? 52.0f + wobble(t, 23, 14.0f) : 0.0f;
    e.oilTempC     = 104.0f + wobble(t, 301, 9.0f);
    e.cltC         = 88.0f + wobble(t, 211, 5.0f);
    e.mapKpa       = running ? 68.0f + wobble(t, 17, 30.0f) : 99.0f;
    e.tpsPct       = running ? 45.0f + wobble(t, 17, 40.0f) : 0.0f;
    e.lambda       = running ? 0.88f + wobble(t, 13, 0.04f) : 0.0f;
    e.lambdaTarget = 0.88f;
    e.battVolts    = running ? 13.9f + wobble(t, 41, 0.2f) : 12.4f;
    e.injDutyPct   = running ? 30.0f + wobble(t, 17, 22.0f) : 0.0f;
    e.lastError    = (t % 600 > 590) ? 6042 : 0;

    m.packAmps     = running ? -8.0f + wobble(t, 29, 20.0f) : 3.0f;
    m.minCellVolts = 3.28f + wobble(t, 127, 0.03f);
    m.maxCellTempC = 27.0f + wobble(t, 401, 6.0f);

    g_data.pdm[PDM_E].boardTempC = 44.0f + wobble(t, 307, 8.0f);
    g_data.pdm[PDM_E].totalAmps  = running ? 31.0f + wobble(t, 19, 9.0f) : 4.0f;
    g_data.pdm[PDM_L].boardTempC = 36.0f + wobble(t, 509, 5.0f);
    g_data.pdm[PDM_L].totalAmps  = 12.0f + wobble(t, 37, 6.0f);

    g_data.sw.roofBits = (uint8_t)((t / 120) % 4); // a switch flips every two minutes

    if (running)
        {
        s_fuelValid      = true;
        s_fuelRemaining -= 0.0009;  // ~3.2 gal/h
        s_fuelBurned    += 0.0009;
        if (s_fuelRemaining < 0.0) s_fuelRemaining = 0.0;
        }
    f.calcPct  = (float)(s_fuelRemaining / FUEL_TANK_GAL * 100.0);
    f.levelPct = f.calcPct + wobble(t, 53, 3.0f);

    if (s_profile == PROFILE_ALARM)
        {
        e.oilPressPsi = 6.0f + wobble(t, 5, 2.0f);
        g_data.alarms.active[ALARM_OIL_LOW_CRIT] = true;
        if (t % 9 < 5) g_data.alarms.active[ALARM_CLT_HOT_WARN] = true;
        }
    if (s_profile == PROFILE_PARKED)
        g_data.alarms.active[ALARM_FUEL_LOW] = true; // yellow, and it stays: the recorder's engine-off limit is what stops it
    if (e.cltC < 85.0f) g_data.alarms.active[ALARM_CLT_COLD] = true; // blue: never triggers logging

    if (s_eventAlarmSecs)
        {
        s_eventAlarmSecs--;
        g_data.alarms.active[ALARM_ENGINE_PWR_TRIP] = true;
        }
    }

static void showClock()
    {
    g_data.board.clockValid = s_clockSet;
    g_data.board.hh = (uint8_t)(s_clockSecs / 3600);
    g_data.board.mm = (uint8_t)(s_clockSecs / 60 % 60);
    g_data.board.ss = (uint8_t)(s_clockSecs % 60);
    }

static void advanceClock()
    {
    s_clockSecs = (s_clockSecs + 1) % 86400;
    showClock();
    }

// A cut-down likeness of main.cpp's debugPrint(): the same line shapes (a
// bracketed tag, or seven spaces of continuation), so a host parser meets
// what it will meet on the car. The numbers are illustrative.
static void debugPrintLikeness()
    {
    const EcuData& e = g_data.ecu;
    Serial.printf("[ECU ] %s rpm=%u map=%.1fkPa clt=%.0fC iat=%.0fC batt=%.2fV lam=%.3f(tgt %.3f) trim=%+.1f%%\n",
                  g_data.ecuOnline() ? "OK     " : "OFFLINE", e.rpm, e.mapKpa, e.cltC, 31.0f,
                  e.battVolts, e.lambda, e.lambdaTarget, 0.4f);
    Serial.printf("       oilP=%.1fpsi oilT=%.0fC tps=%.1f%% pedal=%.1f%% pw=%.2fms duty=%.1f%% adv=%.1fdeg st=0x%02X warn=%u err=%u\n",
                  e.oilPressPsi, e.oilTempC, e.tpsPct, -1.0f, 3.2f, e.injDutyPct, 27.5f, 0x06, 0u, e.lastError);
    Serial.printf("[BMS ] %s %.2fV %+.1fA soc=%u%% cells %.3f-%.3fV (d=%.3f) temp %.1f..%.1fC avg=%.1fC\n",
                  g_data.bmsOnline() ? "ONLINE " : "OFFLINE", 13.2f, g_data.bms.packAmps, 78u,
                  g_data.bms.minCellVolts, 3.31f, 0.02f, 24.0f, g_data.bms.maxCellTempC, 25.5f);
    Serial.printf("[FUEL] sender %.1fohm (fast %.1f) = %.0f%% raw=%u | calc %.2fgal = %.0f%% burn %.2fgph used %.2fgal | ecu %.2fg/s (~%.2fgph)\n",
                  44.0f, 43.6f, g_data.fuel.levelPct, 2011u, s_fuelRemaining, g_data.fuel.calcPct,
                  3.2f, s_fuelBurned, 2.4f, 3.06f);
    Serial.printf("[PDME] ONLINE  RUN %.0fA %.1fV %.1fC ext=yes frames=%lu | 5:PUMP=On/8A\n",
                  g_data.pdm[PDM_E].totalAmps, 13.8f, g_data.pdm[PDM_E].boardTempC,
                  (unsigned long)(s_runSecs * 60));
    Serial.printf("[SW  ] rotary=0=NORMAL (held %lus, 100ohm raw=412) roof=%u%u0000 lamps: head=0 brights=0 turnL=0 turnR=0\n",
                  (unsigned long)s_runSecs, g_data.sw.roofBits & 1, (g_data.sw.roofBits >> 1) & 1);
    Serial.printf("[BRD ] cpu=%.1fC clock=", 51.3f);
    if (g_data.board.clockValid) Serial.printf("%02u:%02u:%02u\n", g_data.board.hh, g_data.board.mm, g_data.board.ss);
    else                         Serial.printf("--:--:-- (RTC not set)\n");
    Serial.printf("[SCRN] draw max %luus, skipped=%lu\n", 2140ul, 0ul);

    const FramData& fr = g_data.fram;
    if (fr.present)
        Serial.printf("[FRAM] %s log %lu/%lu s%u seq=%lu fuelSaves=%lu w=%lu err=%lu drop=%lu\n",
                      fr.logging ? "REC " : fr.logHeld ? "held" : "idle",
                      (unsigned long)fr.logRecords, (unsigned long)fr.logCapacity,
                      fr.session, (unsigned long)fr.logSeq,
                      (unsigned long)fr.fuelSaves, (unsigned long)fr.writesDone,
                      (unsigned long)fr.writeErrors, (unsigned long)fr.dropped);
    else
        Serial.printf("[FRAM] MISSING (persistence + black box disabled)\n");

    bool any = false;
    for (uint8_t i = 0; i < ALARM_COUNT; i++) any = any || g_data.alarms.active[i];
    if (!any) { Serial.printf("[ALRM] NOMINAL\n"); return; }
    Serial.printf("[ALRM] active:");
    for (uint8_t i = 0; i < ALARM_COUNT; i++)
        if (g_data.alarms.active[i]) Serial.printf(" %s/P%u", alarmName(i), alarmPriority(i));
    Serial.printf("\n");
    }

// --- the host on the other end of the cable ---------------------------------------

static void hostTake()
    {
    size_t n = Serial.tx.size();
    if (n > s_hostRate) n = s_hostRate;
    if (n == 0) return;

    if (s_serveFd >= 0)
        {
        // A real reader: hand over what it will take right now and keep the
        // rest in the "transmit buffer", so a slow reader shows up to the
        // firmware as availableForWrite() running low - as on the Teensy.
        const ssize_t w = write(s_serveFd, Serial.tx.data(), n);
        if (w > 0) Serial.tx.erase(0, (size_t)w);
        return;
        }
    s_hostGot.append(Serial.tx, 0, n);
    Serial.tx.erase(0, n);
    }

// --- imu.cpp's part ---------------------------------------------------------------
// The real one drains the IMU chip's FIFO into motion.cpp. Here the samples
// are made up: a steady acceleration in the car's axes, and a short hit on
// top of it when a step asks for one.

#ifndef SIM_LEGACY
static bool     s_imuOn;
static float    s_imuVeh[3] = { 0.0f, 0.0f, 1.0f }; // forward, left, up - g
static float    s_hitG;                             // a hit of this size...
static uint32_t s_hitSamples;                       // ...for this many more high-g samples
static uint32_t s_imuPhase;                         // IMU_HG_RATE_HZ samples in 1000 passes
static uint32_t s_imuSample;

static int16_t imuCounts(float g, float perCount)
    {
    const float c = roundf(g / perCount);
    return (int16_t)(c > 32767.0f ? 32767.0f : c < -32768.0f ? -32768.0f : c);
    }

static void imuPumpLikeness()
    {
    if (!s_imuOn)
        return;
    s_imuPhase += IMU_HG_RATE_HZ;
    while (s_imuPhase >= 1000)
        {
        s_imuPhase -= 1000;
        float up = s_imuVeh[2];
        if (s_hitSamples) { up += s_hitG; s_hitSamples--; }
        // The mounting config.h describes: the chip's X points backward, its Y
        // to the right, its Z up.
        const float sensor[3] = { -s_imuVeh[0], -s_imuVeh[1], up };
        int16_t hg[3];
        for (int i = 0; i < 3; i++) hg[i] = imuCounts(sensor[i], IMU_HG_G_PER_COUNT);
        motionFeedHighG(hg);
        if (++s_imuSample % (IMU_HG_RATE_HZ / IMU_LG_RATE_HZ) == 0)
            {
            int16_t lg[3];
            const int16_t gyro[3] = { 0, 0, 0 };
            for (int i = 0; i < 3; i++) // the low-g channel stops at 16 g
                lg[i] = imuCounts(sensor[i] > 16.0f ? 16.0f : sensor[i] < -16.0f ? -16.0f : sensor[i], IMU_LG_G_PER_COUNT);
            motionFeedLowG(lg);
            motionFeedGyro(gyro);
            }
        }
    g_data.imu.present    = true;
    g_data.imu.lastDataMs = millis();
    }
#endif

// --- main.cpp's superloop, the parts that matter here -----------------------------

static elapsedMillis s_sinceSlow;
#ifndef SIM_LEGACY
static elapsedMillis s_sinceFast;
#endif

static void loopPass()
    {
    framPump();
    framLogPoll();
#ifndef SIM_LEGACY
    imuPumpLikeness();

    if (s_sinceFast >= TICK_FAST_MS)
        {
        s_sinceFast -= TICK_FAST_MS;
        if (s_sinceFast >= TICK_FAST_MS) s_sinceFast = 0;
        motionUpdate();   // IMU samples so far -> g_data.imu
        framEventsTick(); // an impact capture in progress -> the FRAM, block by block
        }
#endif

    if (s_sinceSlow >= TICK_SLOW_MS)
        {
        s_sinceSlow -= TICK_SLOW_MS;
        if (s_sinceSlow >= TICK_SLOW_MS) s_sinceSlow = 0;   // fell behind: skip, don't burst (as main.cpp)
        s_runSecs++;
        advanceClock();
        applyProfile();
        framLogTick1s();
#ifdef SIM_LEGACY
        if (s_debugPrint) debugPrintLikeness();
#else
        if (s_debugPrint && !framLogDumpActive()) debugPrintLikeness();
#endif
        }

    hostTake();
    g_simMillis += 1; // one pass = one millisecond of gauge time
    }

static void runMs(uint32_t ms)
    {
    for (uint32_t i = 0; i < ms; i++) loopPass();
    }

static void serve(uint32_t speed)
    {
    // stdin is the host's transmit line, stdout its receive line. Both are
    // made non-blocking: the "gauge" must keep looping whatever the host does.
    fcntl(STDIN_FILENO, F_SETFL, fcntl(STDIN_FILENO, F_GETFL) | O_NONBLOCK);
    fcntl(STDOUT_FILENO, F_SETFL, fcntl(STDOUT_FILENO, F_GETFL) | O_NONBLOCK);
    s_serveFd = STDOUT_FILENO;
    if (Serial.txLimit == 0) Serial.txLimit = 8192;

    // Gauge time follows the wall clock here (times SPEED), however often
    // poll() returns: the console judges keys by how far apart they arrive,
    // so two bytes a host sends 10 ms apart must be 10 ms apart in here too.
    struct timespec t0;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    uint64_t passes = 0;

    for (;;)
        {
        struct pollfd pfd = { STDIN_FILENO, POLLIN, 0 };
        poll(&pfd, 1, 1);
        if (pfd.revents & (POLLIN | POLLHUP | POLLERR))
            {
            char          buf[256];
            const ssize_t n = read(STDIN_FILENO, buf, sizeof(buf));
            if (n > 0) Serial.rx.append(buf, (size_t)n);
            else if (n == 0 || (errno != EAGAIN && errno != EINTR)) break; // host went away
            }
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        const uint64_t due = (uint64_t)((now.tv_sec - t0.tv_sec) * 1000
                                        + (now.tv_nsec - t0.tv_nsec) / 1000000) * speed;
        while (passes < due) { loopPass(); passes++; }
        }
    }

// --- one power cycle --------------------------------------------------------------

static bool loadFile(const char* path, uint8_t* dst, size_t len)
    {
    FILE* fp = fopen(path, "rb");
    if (!fp) return false;
    const size_t n = fread(dst, 1, len, fp);
    fclose(fp);
    return n == len;
    }

static bool saveFile(const char* path, const uint8_t* src, size_t len)
    {
    FILE* fp = fopen(path, "wb");
    if (!fp) return false;
    const size_t n = fwrite(src, 1, len, fp);
    fclose(fp);
    return n == len;
    }

int main(int argc, char** argv)
    {
    const char*              imageIn  = nullptr;
    const char*              imageOut = nullptr;
    std::vector<std::string> steps;

    for (int i = 1; i < argc; i++)
        {
        const std::string a = argv[i];
        if (a == "--image" && i + 1 < argc)      imageIn = argv[++i];
        else if (a == "--save" && i + 1 < argc)  imageOut = argv[++i];
        else if (a == "--no-debug")              s_debugPrint = false;
        else if (a == "--boot-flip" && i + 1 < argc) Master.flipRead = (uint32_t)strtoul(argv[++i], nullptr, 10);
        else if (a == "--boot-fail" && i + 1 < argc)
            {
            unsigned skip, count;
            char     kind[8] = "";
            const int got = sscanf(argv[++i], "%u:%u:%7s", &skip, &count, kind);
            if (got < 2 || (got == 3 && strcmp(kind, "hang") != 0))
                { fprintf(stderr, "sim: bad --boot-fail '%s' (SKIP:N or SKIP:N:hang)\n", argv[i]); return 2; }
            Master.failLater(skip, count, got == 3); // given twice: the second stretch follows the first
            }
        else if (a == "--boot-down" && i + 1 < argc)
            {
            unsigned skip, ms;
            if (sscanf(argv[++i], "%u:%u", &skip, &ms) != 2)
                { fprintf(stderr, "sim: bad --boot-down '%s' (SKIP:MS)\n", argv[i]); return 2; }
            Master.downSkip = skip;
            Master.downMs   = ms;
            }
        else if (a == "--boot-short" && i + 1 < argc)
            {
            unsigned skip, count;
            if (sscanf(argv[++i], "%u:%u", &skip, &count) != 2)
                { fprintf(stderr, "sim: bad --boot-short '%s' (SKIP:N)\n", argv[i]); return 2; }
            Master.shortSkip = skip;
            Master.shortNext = count;
            }
        else                                     steps.push_back(a);
        }

    if (imageIn && !loadFile(imageIn, Master.mem, sizeof(Master.mem)))
        {
        fprintf(stderr, "sim: cannot read a %u-byte image from %s\n",
                (unsigned)sizeof(Master.mem), imageIn);
        return 2;
        }

    // setup(), as far as the FRAM is concerned (main.cpp's order).
    Serial.println("\n=== Rally CAN Gauge ===");
    advanceClock();
    framInit();
    framLogInit();
    double rem, burned;
    if (framFuelLoad(rem, burned)) // what fuelCalcInit() does with the record
        {
        s_fuelRemaining = rem;
        s_fuelBurned    = burned;
        s_fuelValid     = true;
        Serial.printf("Fuel calc restored from FRAM: %.2f gal\n", rem);
        }
#ifndef SIM_LEGACY
    motionInit(); // restores the level calibration - must follow framLogInit
#endif
    alarmsInit(); // gives the run-time alarm names their placeholder text

    for (const std::string& step : steps)
        {
        const size_t      colon = step.find(':');
        const std::string verb  = step.substr(0, colon);
        const std::string arg   = (colon == std::string::npos) ? "" : step.substr(colon + 1);
        const uint32_t    num   = (uint32_t)strtoul(arg.c_str(), nullptr, 10);

        if (verb == "idle")       { s_profile = PROFILE_IDLE;  runMs(num * 1000); }
        else if (verb == "drive") { s_profile = PROFILE_DRIVE; runMs(num * 1000); }
        else if (verb == "alarm") { s_profile = PROFILE_ALARM; runMs(num * 1000); }
        else if (verb == "bench") { s_profile = PROFILE_BENCH; runMs(num * 1000); }
        else if (verb == "parked") { s_profile = PROFILE_PARKED; runMs(num * 1000); }
        else if (verb == "lost")
            {
            s_lostBlind = g_data.alarms.active[ALARM_NO_CAN];
            s_profile   = PROFILE_LOST;
            s_lostAt    = s_runSecs;
            runMs(num * 1000);
            }
        else if (verb == "nodash") { s_profile = PROFILE_NODASH; s_lostAt = s_runSecs; runMs(num * 1000); }
        else if (verb == "pump")  { runMs(num); }
        else if (verb == "stall") { g_simMillis += num; } // gauge time passes, the superloop does not run: one slow pass
        else if (verb == "key")   { Serial.rx += arg; }
        else if (verb == "host")  { s_hostRate = arg.empty() ? (size_t)-1 : (size_t)num; }
        else if (verb == "txbuf") { Serial.txLimit = num; }
        else if (verb == "txexact") { Serial.txExact = true; }
        else if (verb == "fail")  { Master.failSkip = 0; Master.failNext = num; Master.failHang = false; }
        else if (verb == "failwrites")
            {
            unsigned count, skip = 0;
            if (sscanf(arg.c_str(), "%u:%u", &count, &skip) < 1)
                { fprintf(stderr, "sim: bad failwrites '%s' (N or N:SKIP)\n", arg.c_str()); return 2; }
            Master.failWrites     = count;
            Master.failWritesSkip = skip;
            }
        else if (verb == "flipread")   { Master.flipRead = num; }
        else if (verb == "failafter")
            {
            unsigned skip, count;
            char     kind[8] = "";
            const int got = sscanf(arg.c_str(), "%u:%u:%7s", &skip, &count, kind);
            if (got < 2 || (got == 3 && strcmp(kind, "hang") != 0))
                { fprintf(stderr, "sim: bad failafter '%s' (SKIP:N or SKIP:N:hang)\n", arg.c_str()); return 2; }
            Master.failSkip = skip;
            Master.failNext = count;
            Master.failHang = got == 3;
            }
        else if (verb == "calsave")
            {
            const float deg   = arg.empty() ? 0.0f : (float)atof(arg.c_str());
            const float up[3] = { sinf(deg * 0.01745329f), 0.0f, cosf(deg * 0.01745329f) };
            framImuCalSave(up);
            }
        else if (verb == "shortread")
            {
            unsigned skip, count;
            if (sscanf(arg.c_str(), "%u:%u", &skip, &count) != 2)
                { fprintf(stderr, "sim: bad shortread '%s' (SKIP:N)\n", arg.c_str()); return 2; }
            Master.shortSkip = skip;
            Master.shortNext = count;
            }
        else if (verb == "tear" || verb == "tearptr" || verb == "tearfuel")
            {
            // Which write dies is chosen by where it lands (the memory map in config.h).
            Master.tearNextWriteAt = num;
            Master.tearLo = (verb == "tear") ? FRAM_ADDR_LOG : (verb == "tearptr") ? FRAM_ADDR_LOGPTR : FRAM_ADDR_FUEL;
            Master.tearHi = (verb == "tear") ? FRAM_ADDR_EVENTS : (verb == "tearptr") ? FRAM_ADDR_IMUCAL : FRAM_ADDR_LOGPTR;
            }
        else if (verb == "serve") { serve(num ? num : 1); }
        else if (verb == "clock")
            {
            unsigned hh, mm, ss;
            if (arg == "unset") s_clockSet = false;
            else if (sscanf(arg.c_str(), "%u:%u:%u", &hh, &mm, &ss) == 3)
                { s_clockSet = true; s_clockSecs = hh * 3600 + mm * 60 + ss; }
            else { fprintf(stderr, "sim: bad clock '%s'\n", arg.c_str()); return 2; }
            showClock();
            }
        else if (verb == "event")
            {
            unsigned box, out, verdict, amps;
            if (sscanf(arg.c_str(), "%u:%u:%u:%u", &box, &out, &verdict, &amps) != 4)
                { fprintf(stderr, "sim: bad event '%s'\n", arg.c_str()); return 2; }
            g_data.pdmEvent.pending = true;
            g_data.pdmEvent.pdm     = (uint8_t)box;
            g_data.pdmEvent.output  = (uint8_t)out;
            g_data.pdmEvent.verdict = (uint8_t)verdict;
            g_data.pdmEvent.amps    = (float)amps;
            s_eventAlarmSecs        = 5;
            }
#ifndef SIM_LEGACY
        else if (verb == "imu")
            {
            float lon, lat, up = 1.0f;
            if (arg == "off")
                {
                s_imuOn = false;
                g_data.imu.present = false; // as imu.cpp does when the chip stops answering
                motionOnDataGap();
                }
            else if (sscanf(arg.c_str(), "%f,%f,%f", &lon, &lat, &up) >= 2)
                {
                s_imuOn = true;
                s_imuVeh[0] = lon; s_imuVeh[1] = lat; s_imuVeh[2] = up;
                }
            else { fprintf(stderr, "sim: bad imu '%s'\n", arg.c_str()); return 2; }
            }
        else if (verb == "hit")
            {
            float g; unsigned ms = 10;
            if (sscanf(arg.c_str(), "%f:%u", &g, &ms) < 1)
                { fprintf(stderr, "sim: bad hit '%s'\n", arg.c_str()); return 2; }
            s_hitG       = g;
            s_hitSamples = (uint32_t)ms * IMU_HG_RATE_HZ / 1000;
            }
#endif
        else
            {
            fprintf(stderr, "sim: unknown step '%s'\n", step.c_str());
            return 2;
            }
        }

    // Let anything still queued reach the chip and the host, then report.
    if (s_serveFd < 0)
        {
        s_hostRate = (size_t)-1;
        runMs(5);
        fwrite(s_hostGot.data(), 1, s_hostGot.size(), stdout);
        }
    if (imageOut && !saveFile(imageOut, Master.mem, sizeof(Master.mem)))
        {
        fprintf(stderr, "sim: cannot write %s\n", imageOut);
        return 2;
        }
    fprintf(stderr, "sim: %lu s run, log %lu/%lu, session %u, next seq %lu, tx overruns %lu, i2c transfers %lu, waited %lu ms, "
                    "turned away %lu\n",
            (unsigned long)s_runSecs, (unsigned long)g_data.fram.logRecords,
            (unsigned long)g_data.fram.logCapacity, g_data.fram.session,
            (unsigned long)g_data.fram.logSeq, (unsigned long)Serial.txOverruns,
            (unsigned long)Master.transfers, (unsigned long)g_simWaitedMs, (unsigned long)Master.turnedAway);
    return 0;
    }
