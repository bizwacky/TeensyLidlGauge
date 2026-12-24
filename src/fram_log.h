// ---------------------------------------------------------------------------
// Rally CAN Gauge - FRAM persistence: fuel record + black-box flight recorder
// ---------------------------------------------------------------------------
// What the FRAM stores and when. Two customers share the chip:
//
//   1. THE FUEL RECORD - the calculated-fuel accumulators (gallons remaining
//      + lifetime gallons burned), saved every second they change and read
//      back at boot, so the injector-integration estimate survives the kill
//      switch. fuel_calc.cpp calls framFuelLoad() at init; the sender
//      bootstrap it always had remains the fallback for a blank/corrupt/
//      missing FRAM.
//
//   2. THE BLACK BOX - a circular log of one 40-byte snapshot per second-ish
//      (all gauge fields + active warnings), the emergency backup for when
//      the ECU's own log is lost with the car in a hedge. ~2 hours of nominal
//      running fits; details and gating in fram_log.cpp, sizes/cadence in
//      config.h, on-chip layout in docs/FRAM_BLACKBOX.md.
//
// Also owns the little serial console (the only serial INPUT in the
// firmware): press 'h' in the monitor for help - dump the log as CSV, dump
// the whole chip as hex, show the fuel slots, format the chip. The dumps are
// framed and paced so a program can grab them as well as a person can read
// them: tools/blackbox.py on a laptop, docs/blackbox/ in a phone's browser.
// ---------------------------------------------------------------------------

#pragma once

#include <Arduino.h>

// Mount the chip: verify the format header (formatting a virgin chip),
// recover the log head + session counter. Call from setup() after framInit();
// safe to call when the chip is absent (everything downstream no-ops).
void framLogInit();

// Fetch the persisted fuel record. Returns true and fills the accumulators
// only if a slot with a valid CRC and sane values exists. Called by
// fuelCalcInit() - which falls back to its sender bootstrap on false.
bool framFuelLoad(double& remainingGal, double& burnedTotalGal);

// The 1 s tick: save the fuel record if it changed, and append a black-box
// record if the gating says this second is worth remembering.
void framLogTick1s();

// Every superloop pass: the serial console + the chunked dump pump (a dump
// reads/prints a few records per pass so the tick never stalls).
void framLogPoll();

// True while a console dump is being sent. main.cpp holds its 1 Hz debug
// snapshot back for those few seconds, so the dump arrives as one clean
// block instead of having status lines scattered through it.
bool framLogDumpActive();
