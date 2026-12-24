// Stand-in for the Time library: a fixed wall clock.
#pragma once
static inline int second() { return 9; }
static inline int minute() { return 3; }
static inline int hour()   { return 14; }
static inline int day()    { return 24; }
static inline int month()  { return 12; }
static inline int year()   { return 2026; }
