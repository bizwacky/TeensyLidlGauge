// PC-side test of what the gauge transmits: the real can_bus.cpp on a
// modelled CAN bus (fake/FlexCAN_T4.h). Two questions:
//
//   * do the IMU frames carry what docs/IMU_SETUP.md says, where it says?
//   * can they ever hold up the roof-switch frames - the car's light
//     switches? Their ids lose every arbitration, but they share the CAN
//     controller's transmit mailboxes with the switch frames, so a bus that
//     never lets them out must not let them pile up (can_bus.cpp,
//     sendIfIdle()).
#include <Arduino.h>
#include <map>
#include "config.h"
#include "vehicle_data.h"
#include "can_bus.h"
#include <FlexCAN_T4.h>

uint32_t g_fakeMillis = 1;
HardwareSerial Serial, Serial7;

static int s_checks, s_fails;
#define CHECK(cond) do { s_checks++; if (!(cond)) { s_fails++; printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } } while (0)

static int u16(const CAN_message_t& m, int i) { return m.buf[i] | (m.buf[i + 1] << 8); }
static int s16(const CAN_message_t& m, int i) { return (int16_t)u16(m, i); }

enum Fault { NONE, FLOOD, NOBODY_LISTENING };

struct Result
    {
    double worstGapMs = 0;  // longest silence of the switch frame
    double toggleMs   = -1; // light switch thrown -> on the bus
    double lastMs     = 0;  // when the last switch frame went out
    std::map<uint32_t, int>           count;
    std::map<uint32_t, CAN_message_t> last;
    };

// Four seconds of bus in 0.25 ms frame slots, about 30 % busy with other
// nodes' traffic. The fault lasts from 1 s to 3 s; the light switch is thrown
// at 2 s, in the middle of it.
static Result run(Fault fault, uint32_t floodId = 0)
    {
    Serial.quiet = true; canBusInit(); Serial.quiet = false;
    g_data.sw.roofBits = 0;
    Result r;
    const uint32_t start = g_fakeMillis;
    for (int slot = 0; slot < 16000; slot++)
        {
        const double t = slot * 0.25;
        g_fakeMillis = start + (uint32_t)t;
        if (slot % 80 == 0)   canBusTick20ms();
        if (slot == 8000)     g_data.sw.roofBits = 0x01; // just after a tick: the worst moment
        if (slot % 4000 == 0) canBusTick1s();

        const bool broken = fault != NONE && t >= 1000 && t < 3000;
        uint32_t   other  = (slot % 10 < 3) ? ((slot % 20 < 10) ? MS_DASH_BASE_ID : RUSEFI_CAN_BASE_ID) : 0;
        if (broken && fault == FLOOD) other = floodId;

        CAN_message_t m;
        if (!fakeCanSlot(other, !(broken && fault == NOBODY_LISTENING), m)) continue;
        r.count[m.id]++;
        r.last[m.id] = m;
        if (m.id != GAUGE_ID_SWITCHES) continue;
        if (r.count[m.id] > 1 && t - r.lastMs > r.worstGapMs) r.worstGapMs = t - r.lastMs;
        r.lastMs = t;
        if (r.toggleMs < 0 && t >= 2000 && (m.buf[0] & 0x01)) r.toggleMs = t - 2000;
        }
    g_fakeMillis = start + 4000;
    return r;
    }

int main()
    {
    ImuData& u = g_data.imu;
    u.present = true; u.lastDataMs = 1;
    u.peakG = 41.27f; u.peakLonG = -22.0f; u.peakLatG = 6.01f; u.peakVertG = 34.0f;
    u.lonG = -0.812f; u.latG = 0.455f; u.vertG = 1.003f; u.yawRateDps = -31.4f;
    u.rollDeg = -33.4f; u.pitchDeg = 12.5f; u.lastAirMs = 420; u.jumpCount = 3;
    u.levelCal = true; u.hgTrimmed = true; u.lastLandG = 9.0f;
    u.event.id = 258; u.event.peakG = 23.3f;
    u.event.dvLonMps = -3.0f; u.event.dvLatMps = 0.0f; u.event.dvVertMps = 4.0f; // |dv| = 5.0

    printf("--- frame contents and rates\n");
    Result r = run(NONE);
    const CAN_message_t& a = r.last[0x6A0];
    CHECK(u16(a, 0) == 4127 && s16(a, 2) == -2200 && s16(a, 4) == 601 && s16(a, 6) == 3400);
    const CAN_message_t& b = r.last[0x6A1];
    CHECK(s16(b, 0) == -812 && s16(b, 2) == 455 && s16(b, 4) == 1003 && s16(b, 6) == -314);
    const CAN_message_t& c = r.last[0x6A2];
    CHECK(s16(c, 0) == -334 && s16(c, 2) == 125 && u16(c, 4) == 420 && c.buf[6] == 3);
    CHECK((c.buf[7] & 0x06) == 0x06);              // level-calibrated, trim settled
    const CAN_message_t& d = r.last[0x6A3];
    CHECK(u16(d, 0) == 258 && u16(d, 2) == 2330 && u16(d, 4) == 500 && u16(d, 6) == 900);
    // 25 + 25 + 10 + 5 a second for four seconds: nothing is dropped on a healthy bus
    CHECK(r.count[0x6A0] == 100 && r.count[0x6A1] == 100 && r.count[0x6A2] == 40 && r.count[0x6A3] == 20);
    CHECK(r.worstGapMs < 125 && r.toggleMs >= 0 && r.toggleMs < 45);

    printf("--- another node floods the bus for 2 s\n");
    // Ids the switch frame (0x4C0) outranks and the IMU frames do not: the
    // PDMs must keep hearing the light switches as if nothing were wrong.
    for (uint32_t id : { (uint32_t)0x4C2, MS_DASH_BASE_ID, RUSEFI_CAN_BASE_ID })
        {
        r = run(FLOOD, id);
        printf("  flood at 0x%03X: longest switch-frame silence %.0f ms, light switch on the bus after %.0f ms\n",
               (unsigned)id, r.worstGapMs, r.toggleMs);
        CHECK(r.worstGapMs < 125);                 // the PDMs give up on it at 500
        CHECK(r.toggleMs >= 0 && r.toggleMs < 45);
        }

    printf("--- nobody on the bus for 2 s, then it comes back\n");
    r = run(NOBODY_LISTENING);
    CHECK(r.toggleMs >= 1000 && r.toggleMs < 1125); // within a period of the bus returning at 3 s
    CHECK(r.lastMs > 3850);                          // and still going at the end

    printf("%d checks, %d failed\n", s_checks, s_fails);
    return s_fails ? 1 : 0;
    }
