// ---------------------------------------------------------------------------
// Rally CAN Gauge - host-side stand-in for teensy4_i2c's bus master, with an
// FM24V10 on the other end
// ---------------------------------------------------------------------------
// src/fram.cpp drives the real library's `Master` object. This one keeps the
// same five calls and answers them the way the chip does on the wire, so the
// REAL driver - its page bit, its queue, its drain-before-read rule - is
// what the tests run, not a shortcut around it:
//
//   * the chip answers on 0x50 (lower 64 KB) and 0x51 (upper 64 KB); any
//     other address NACKs,
//   * a write is two address bytes, then data; the 17-bit address counter
//     auto-increments and wraps at the end of the chip,
//   * a read streams from wherever the counter points.
//
// A transfer "takes" one poll: finished() says no once, then yes - enough to
// send the driver down its not-finished-yet path every time.
//
// The real library's own bookkeeping is modelled as far as src/fram.cpp can
// run into it (read from teensy4_i2c 2.0.0-beta.2, imx_rt1060_i2c_driver.cpp):
//
//   * a transfer that never finishes leaves the library "busy". begin()
//     resets the peripheral and NOT that: the next request is turned away
//     (has_error(), nothing on the bus), and being turned away is what makes
//     the library usable again. A retry after a timeout therefore never
//     reached the chip - until fram.cpp's busReset() learned to spend an
//     empty request on it.
//   * a read can end one byte short with no error (the library drops the
//     last byte if its interrupt routine first runs after the STOP).
//     get_bytes_transferred() is the only place that shows.
//
// Fault injection for tests:
//   failNext         that many following transfers end in an error (a NACK),
//                    as a chip that has stopped answering would.
//   failSkip         ...but only after that many more transfers have gone
//                    through: this is how a test picks ONE transfer out of
//                    the power-up sequence, or out of a format.
//   failHang         ...and they do not end in an error: they never end at
//                    all (a wedged bus), so fram.cpp has to time out. While
//                    it waits, every look at finished() counts as 1 ms of
//                    gauge time - nothing else moves the clock inside its
//                    wait loops.
//   failLater()      one more such stretch, to follow the one above: its
//                    failSkip counts from where that one ends. This is how a
//                    test fails the same read twice with good reads between.
//   downMs           the bus is dead (every transfer ends in a NACK) for
//                    that many ms, beginning with the transfer after
//                    downSkip more. An outage has a length in time, not in
//                    transfers, and here time is the gauge's clock plus what
//                    the firmware has waited between tries: this is how a
//                    test tells a firmware that waits an outage out from one
//                    that counts itself to the end of the chip.
//   shortNext        that many following reads of data come one byte short
//   shortSkip        ...after that many more reads have gone through
//   flipRead         the Nth read of data from now (1 = the next) arrives
//                    with one bit flipped and no error: I2C has no check on
//                    its data bytes.
//   failWrites       that many following writes of DATA end in an error and
//                    store nothing, while every read works: what it takes to
//                    see a write fail and its read-back succeed.
//   failWritesSkip   ...after that many more writes of data have gone
//                    through: this is how a clear or a format is stopped at
//                    one slot and not at its first.
//   tearNextWriteAt  the next write that starts inside [tearLo, tearHi)
//                    stores only that many data bytes and the power is then
//                    "gone": every later write is thrown away. F-RAM commits
//                    each byte as it is clocked in, so this is exactly what
//                    a kill switch mid-record leaves behind. The address
//                    window picks WHICH write dies: a log record, the log
//                    pointer or a fuel slot (they follow each other within
//                    one second).
// ---------------------------------------------------------------------------

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

extern uint32_t g_simMillis;   // fake/Arduino.h: the gauge's clock
extern uint32_t g_simWaitedMs; // ...and what the firmware asked delay() for: no clock moves there, it is counted

class SimFramBus
    {
public:
    static const uint32_t CHIP_BYTES = 131072;
    static const uint32_t NO_TEAR    = 0xFFFFFFFF;

    uint8_t  mem[CHIP_BYTES];
    uint32_t counter    = 0;     // the chip's 17-bit address counter
    uint32_t failNext   = 0;     // fault injection: fail this many transfers
    uint32_t failSkip   = 0;     // ...after letting this many through first
    uint32_t failWrites = 0;     // fault injection: fail this many data writes
    uint32_t failWritesSkip = 0; // ...after letting this many through first
    uint32_t flipRead   = 0;     // fault injection: flip a bit in the Nth read from now
    bool     failHang   = false; // fault injection: failNext transfers never finish (see above)
    uint32_t downMs     = 0;     // fault injection: the bus is dead for this many ms (see above)
    uint32_t downSkip   = 0;     // ...from the transfer after this many more
    uint32_t shortNext  = 0;     // fault injection: this many reads come one byte short
    uint32_t shortSkip  = 0;     // ...after letting this many through first
    uint32_t tearNextWriteAt = NO_TEAR; // fault injection: see above
    uint32_t tearLo     = 0;     // ...only a write starting in [tearLo, tearHi)
    uint32_t tearHi     = CHIP_BYTES;
    bool     powerDead  = false; // a torn write happened: nothing more is stored
    uint32_t transfers  = 0;     // transfers that went onto the bus (either direction)
    uint32_t turnedAway = 0;     // requests the library refused because it still counted itself busy
    uint32_t bytesRead  = 0;

    SimFramBus() { memset(mem, 0xFF, sizeof(mem)); }

    // Fail `count` transfers after the next `skip` - at once if nothing is
    // planned, else after the stretches already planned.
    void failLater(uint32_t skip, uint32_t count, bool hang)
        {
        if (failNext == 0 && nLater_ == 0) { failSkip = skip; failNext = count; failHang = hang; return; }
        if (nLater_ < sizeof(later_) / sizeof(later_[0]))
            later_[nLater_++] = { skip, count, hang };
        }

    void begin(uint32_t) { pending_ = false; } // the peripheral is reset; hung_ and error_ are the library's own, and stay
    bool finished()
        {
        if (hung_)
            {
            g_simMillis += 1; // the caller is waiting on a transfer that cannot finish
            return false;
            }
        if (!pending_) return true;
        pending_ = false; // one poll of "still clocking", then done
        return false;
        }
    bool   has_error() { return error_; }
    size_t get_bytes_transferred() { return moved_; }

    void write_async(uint8_t address, const uint8_t* buffer, size_t n, bool /*send_stop*/)
        {
        if (!start(address)) return;
        moved_ = n;
        if (n > 2 && failWrites)
            {
            if (failWritesSkip) failWritesSkip--;
            else                { failWrites--; error_ = true; return; }
            }
        if (n < 2 || powerDead)
            return;
        counter = ((uint32_t)(address & 1) << 16) | ((uint32_t)buffer[0] << 8) | buffer[1];
        size_t stored = n - 2;
        if (stored > 0 && tearNextWriteAt != NO_TEAR && counter >= tearLo && counter < tearHi)
            {
            if (stored > tearNextWriteAt) stored = tearNextWriteAt;
            tearNextWriteAt = NO_TEAR;
            powerDead       = true;
            }
        for (size_t i = 0; i < stored; i++)
            {
            mem[counter] = buffer[2 + i];
            counter = (counter + 1) % CHIP_BYTES;
            }
        }

    void read_async(uint8_t address, uint8_t* buffer, size_t n, bool /*send_stop*/)
        {
        if (!start(address)) return;
        size_t deliver = n;
        if (shortSkip)                { shortSkip--; }
        else if (shortNext && n > 0)  { shortNext--; deliver = n - 1; } // the chip sent it; the library dropped it
        for (size_t i = 0; i < n; i++)
            {
            if (i < deliver) buffer[i] = mem[counter];
            counter = (counter + 1) % CHIP_BYTES;
            }
        moved_ = deliver;
        bytesRead += n;
        if (flipRead && --flipRead == 0 && n)
            buffer[n / 2] ^= 0x10;
        }

private:
    bool   pending_ = false;
    bool   error_   = false;
    bool   hung_    = false; // the library's state: a transfer began and will never be seen to end
    bool     down_      = false; // a downMs outage is running...
    uint32_t downUntil_ = 0;     // ...until then
    size_t moved_   = 0;
    struct Stretch { uint32_t skip, count; bool hang; };
    Stretch later_[8];
    uint32_t nLater_ = 0;

    bool start(uint8_t address)
        {
        moved_ = 0;
        if (hung_)
            {
            // The library's start(): "transaction still in progress" - abort,
            // master_not_ready, back to idle. Nothing reaches the bus.
            hung_  = false;
            error_ = true;
            turnedAway++;
            return false;
            }
        pending_ = true;
        transfers++;
        error_ = (address != 0x50 && address != 0x51);
        if (down_ || downMs)
            {
            const uint32_t now = g_simMillis + g_simWaitedMs;
            if (!down_)
                {
                if (downSkip) downSkip--;
                else          { down_ = true; downUntil_ = now + downMs; downMs = 0; }
                }
            if (down_)
                {
                if ((int32_t)(now - downUntil_) < 0) { error_ = true; return false; }
                down_ = false;
                }
            }
        if (failSkip)      failSkip--;
        else if (failNext)
            {
            const bool hang = failHang;
            if (--failNext == 0 && nLater_)
                {
                failSkip = later_[0].skip; failNext = later_[0].count; failHang = later_[0].hang;
                for (uint32_t i = 1; i < nLater_; i++) later_[i - 1] = later_[i];
                nLater_--;
                }
            if (hang) { hung_ = true; pending_ = false; return false; }
            error_ = true;
            }
        return !error_;
        }
    };

extern SimFramBus Master;
