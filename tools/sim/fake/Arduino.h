// ---------------------------------------------------------------------------
// Rally CAN Gauge - host-side stand-in for <Arduino.h>
// ---------------------------------------------------------------------------
// tools/sim builds the gauge's REAL black-box code (src/fram_log.cpp,
// src/fram.cpp and the tables it leans on) as an ordinary program on a
// laptop, so the console dump can be exercised - and the host tools tested
// against it - without a gauge on the desk. This header supplies the small
// slice of the Arduino/Teensy API those files touch. It is NOT a general
// Arduino emulation: when a newly compiled source file needs something that
// is missing here, add exactly that.
//
// Time is simulated: millis() returns a counter the test driver advances
// (sim_main.cpp), so runs are deterministic and a "one hour" scenario takes
// milliseconds.
// ---------------------------------------------------------------------------

#pragma once

#include <math.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <type_traits>

// --- simulated clock --------------------------------------------------------------

extern uint32_t g_simMillis; // advanced by the test driver only

inline uint32_t millis() { return g_simMillis; }
extern uint32_t g_simWaitedMs; // what the firmware asked to wait in all (pauses between tries on the bus)
inline void     delay(uint32_t ms) { g_simWaitedMs += ms; } // no time passes here: it is only counted
inline uint32_t micros() { return g_simMillis * 1000u; }

// The Teensy core's self-incrementing counters, reduced to what is used.
class elapsedMillis
    {
    uint32_t start_;
public:
    elapsedMillis() : start_(millis()) {}
    elapsedMillis(uint32_t v) : start_(millis() - v) {}
    operator uint32_t() const { return millis() - start_; }
    elapsedMillis& operator=(uint32_t v) { start_ = millis() - v; return *this; }
    elapsedMillis& operator-=(uint32_t v) { start_ += v; return *this; }
    elapsedMillis& operator+=(uint32_t v) { start_ -= v; return *this; }
    };

// --- the handful of core helpers the sources use ----------------------------------

#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))

template <class A, class B>
constexpr typename std::common_type<A, B>::type min(A a, B b) { return a < b ? a : b; }
template <class A, class B>
constexpr typename std::common_type<A, B>::type max(A a, B b) { return a > b ? a : b; }

// --- serial ports -----------------------------------------------------------------
// One class stands in for both the USB port (Serial) and the hardware UARTs.
// Output is collected in a buffer the test driver drains like a USB host
// would; input is a queue the driver fills. txLimit models the core's
// transmit buffer, and a write that does not fit is counted in txOverruns -
// on the real core that write would block for up to 120 ms and then throw
// the bytes away, so the tests insist the count stays at zero for anything
// that claims to be paced. availableForWrite() answers the way the Teensy 4
// core does (usb_serial_write_buffer_free): in whole 2048-byte buffers, at
// most three of them. txExact switches to a byte-exact answer, which is
// stricter than the hardware and catches a send larger than the room that
// was checked for.

class SimSerial
    {
public:
    std::string tx;              // bytes "on the wire", not yet taken by the host
    std::string rx;              // bytes the host has sent, not yet read
    size_t      txLimit    = 0;  // 0 = unlimited (no host pacing modelled)
    uint32_t    txOverruns = 0;  // writes that would have blocked/dropped
    bool        dropOnOverrun = false; // true: discard the overflow like the core
    bool        txExact    = false; // availableForWrite() to the byte (see above)

    void   begin(uint32_t) {}
    void   flush() {}
    int    available() { return (int)rx.size(); }
    int    read()
        {
        if (rx.empty()) return -1;
        const uint8_t c = (uint8_t)rx[0];
        rx.erase(0, 1);
        return c;
        }
    int    availableForWrite()
        {
        if (txLimit == 0) return 3 * 2048;
        const size_t room = (tx.size() >= txLimit) ? 0 : txLimit - tx.size();
        if (txExact) return (int)room;
        const size_t whole = room / 2048;
        return (int)((whole > 3 ? 3 : whole) * 2048);
        }
    size_t write(const uint8_t* p, size_t n)
        {
        if (txLimit && tx.size() + n > txLimit)
            {
            txOverruns++;
            if (dropOnOverrun)
                {
                const size_t room = (tx.size() >= txLimit) ? 0 : txLimit - tx.size();
                tx.append((const char*)p, room);
                return room;
                }
            }
        tx.append((const char*)p, n);
        return n;
        }
    size_t write(uint8_t c) { return write(&c, 1); }
    size_t print(const char* s) { return write((const uint8_t*)s, strlen(s)); }
    size_t print(char c) { return write((uint8_t)c); }
    size_t println(const char* s) { size_t n = print(s); return n + print("\r\n"); }
    size_t println() { return print("\r\n"); }
    int    printf(const char* fmt, ...) __attribute__((format(printf, 2, 3)))
        {
        char    buf[1024];
        va_list ap;
        va_start(ap, fmt);
        int n = vsnprintf(buf, sizeof(buf), fmt, ap);
        va_end(ap);
        if (n < 0) return n;
        if (n >= (int)sizeof(buf)) n = sizeof(buf) - 1;
        write((const uint8_t*)buf, (size_t)n);
        return n;
        }
    };

typedef SimSerial HardwareSerial;
extern SimSerial Serial;
extern SimSerial Serial7;
