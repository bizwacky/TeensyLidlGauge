// ---------------------------------------------------------------------------
// Rally CAN Gauge - FM24V10 F-RAM driver (non-blocking I2C)
// ---------------------------------------------------------------------------
// The low-level layer: moving bytes to/from the chip. What goes WHERE (record
// formats, the memory map, when to write) lives one floor up in fram_log.cpp
// - this file knows nothing about fuel or logging.
//
// WHY NON-BLOCKING: an I2C bus at 1 MHz moves roughly one byte per 9 us, so
// a 32-byte record plus addressing costs ~0.3 ms of BUS time. Done with the
// stock Wire library that is 0.3 ms of CPU time too - Wire spins in a loop
// until the last bit is clocked out. This driver instead uses the
// teensy4_i2c library, which runs the Teensy 4's I2C peripheral from
// interrupts: we hand it a buffer, it clocks bytes out in hardware while
// loop() keeps running, exactly like the display DMA and the WS2812Serial
// LEDs. The superloop's cost for a write is a memcpy into the queue (~1 us).
//
// THE WRITE QUEUE: only one transfer can own the bus at a time, but one tick
// may want several writes (log record + head pointer + fuel record, and the
// blocks of an impact capture while one is being recorded). Writes
// are therefore queued - framWriteAsync() copies the payload and returns
// immediately - and framPump(), called every superloop pass, starts the next
// transfer whenever the bus is idle. Copying (rather than keeping a pointer)
// costs a memcpy of the record but means callers can hand over stack variables
// and forget them - no "buffer must outlive the transfer" bugs.
//
// READS ARE BLOCKING, deliberately: reads only happen at boot (recovering
// state) and from the serial console (dumping the log), where simplicity
// beats latency. framRead() first drains the write queue so operations never
// reorder, then does an addressed read (~9 us per byte + 30 us setup).
//
// FAILURE POLICY: an absent or dead chip must never take the gauge down.
// Every entry point checks g_data.fram.present and quietly no-ops when the
// chip is gone; after FRAM_MAX_CONSEC_ERRS consecutive failed transfers the
// driver declares the chip absent (once, with a serial message). The gauge
// then runs exactly as it did before FRAM existed - fuel seeds from the
// sender, no black box.
// ---------------------------------------------------------------------------

#pragma once

#include <Arduino.h>

// Bring up the I2C bus and probe the chip. Call once from setup(), before
// framLogInit(). Returns true if the chip answered; the result also lands in
// g_data.fram.present.
bool framInit();

// Advance the write queue: reap the finished transfer (if any) and start the
// next queued one. Call EVERY superloop pass - costs well under 1 us when
// idle. This is the engine that makes "non-blocking" true.
void framPump();

// Queue an asynchronous write of len bytes (max FRAM_MAX_WRITE) to a chip
// address. Copies the data and returns immediately; the bytes hit the chip
// within a few ms. Returns false (and counts a drop) if the queue is full or
// the chip is absent.
bool framWriteAsync(uint32_t addr, const void* src, uint8_t len);

// Blocking read of len bytes. Drains the write queue first, so a read issued
// after a write is guaranteed to see that write's data. Boot + console use
// only - never call this on the fast tick. Returns false on any bus error,
// and on a read the bus driver ended without one but short of len bytes.
bool framRead(uint32_t addr, void* dst, size_t len);

// The same, tried up to FRAM_READ_TRIES times: for the reads at power-up,
// where "this could not be read" would otherwise be taken for "this is
// empty" - and acted on. False only if every try failed.
bool framReadSure(uint32_t addr, void* dst, size_t len);

// Read a record that ends in its CRC-16 (every record format here does), for
// a decision about what the chip holds. The difference between the last two
// answers is the point. A record that is damaged, or was never written,
// calls for one thing (a virgin chip gets formatted, an empty slot is
// skipped); a chip that did not answer calls for another: hands off - what
// it holds is as good as it ever was, and nothing may be written on the
// strength of a read that did not happen.
//   FRAM_READ_GOOD     the record is in dst, and its CRC holds
//   FRAM_READ_DAMAGED  the chip holds something else there: it gave the same
//                      bytes twice (in any two of the tries), and they do
//                      not add up
//   FRAM_READ_FAILED   no telling: the transfers failed, or what came back
//                      differed in every try
// len is at most FRAM_MAX_WRITE. Boot and console use only.
enum FramRead : uint8_t { FRAM_READ_GOOD, FRAM_READ_DAMAGED, FRAM_READ_FAILED };
FramRead framReadRecord(uint32_t addr, void* dst, uint8_t len);

// How many more transfers may fail in a row before the chip is given up on
// (FRAM_MAX_CONSEC_ERRS). For a caller that would like a second look at
// something it could not read, where nothing else is about to use the bus:
// worth taking only if that look cannot be the one that ends it. A record
// lost to one power-up is cheap beside a gauge that runs the rest of it
// without its chip.
uint8_t framErrorsToSpare();

// True when no transfer is running and the queue is empty.
bool framIdle();

// How many more writes the queue will take right now (0 when the chip is
// absent). A caller with a lot to write - an impact capture - paces itself
// on this and leaves room for the once-a-second records.
uint8_t framQueueFree();

// Queue a write and pump until it is on the chip. Boot and console use only
// (formatting): it blocks for the transfer, up to 50 ms on a wedged bus.
// True means the transfer was SENT - not that the chip took it (a transfer
// that ends in an error is counted, and the caller here is not told).
bool framWriteSync(uint32_t addr, const void* src, uint8_t len);

// The same, then read back and compared, up to FRAM_WRITE_TRIES times: true
// only if the chip now holds exactly these bytes. Boot and console use only.
bool framWriteChecked(uint32_t addr, const void* src, uint8_t len);

// CRC-16/CCITT (poly 0x1021, init 0xFFFF) - the integrity check every record
// format in fram_log.cpp appends. Lives here so record writers and readers
// share one implementation. ~1 us per 32-byte record at 600 MHz.
uint16_t framCrc16(const void* data, size_t len);
