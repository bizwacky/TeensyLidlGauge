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
// Fault injection for tests:
//   failNext         that many following transfers end in an error (a NACK),
//                    as a chip that has stopped answering would.
//   failSkip         ...but only after that many more transfers have gone
//                    through: this is how a test picks ONE transfer out of
//                    the power-up sequence, or out of a format.
//   flipRead         the Nth read of data from now (1 = the next) arrives
//                    with one bit flipped and no error: I2C has no check on
//                    its data bytes.
//   failWrites       that many following writes of DATA end in an error and
//                    store nothing, while every read works: what it takes to
//                    see a write fail and its read-back succeed.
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
    uint32_t flipRead   = 0;     // fault injection: flip a bit in the Nth read from now
    uint32_t tearNextWriteAt = NO_TEAR; // fault injection: see above
    uint32_t tearLo     = 0;     // ...only a write starting in [tearLo, tearHi)
    uint32_t tearHi     = CHIP_BYTES;
    bool     powerDead  = false; // a torn write happened: nothing more is stored
    uint32_t transfers  = 0;     // completed transfers (either direction)
    uint32_t bytesRead  = 0;

    SimFramBus() { memset(mem, 0xFF, sizeof(mem)); }

    void begin(uint32_t) { pending_ = false; error_ = false; }
    bool finished()
        {
        if (!pending_) return true;
        pending_ = false; // one poll of "still clocking", then done
        return false;
        }
    bool has_error() { return error_; }

    void write_async(uint8_t address, const uint8_t* buffer, size_t n, bool /*send_stop*/)
        {
        if (!start(address)) return;
        if (n > 2 && failWrites) { failWrites--; error_ = true; return; }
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
        for (size_t i = 0; i < n; i++)
            {
            buffer[i] = mem[counter];
            counter = (counter + 1) % CHIP_BYTES;
            }
        bytesRead += n;
        if (flipRead && --flipRead == 0 && n)
            buffer[n / 2] ^= 0x10;
        }

private:
    bool pending_ = false;
    bool error_   = false;

    bool start(uint8_t address)
        {
        pending_ = true;
        transfers++;
        error_ = (address != 0x50 && address != 0x51);
        if (failSkip)      failSkip--;
        else if (failNext) { failNext--; error_ = true; }
        return !error_;
        }
    };

extern SimFramBus Master;
