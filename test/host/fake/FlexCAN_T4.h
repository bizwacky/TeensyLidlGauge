// Stand-in for FlexCAN_T4, for PC-side builds of can_bus.cpp. It models the
// transmit side as the library drives it on this board (receive FIFO on, 16
// mailboxes): eight hardware mailboxes, MB8..MB15, handed out first come,
// first served by write(); behind them a 16-entry software queue that a
// finishing mailbox refills itself from. fakeCanSlot() is the wire: one frame
// time, won by the lowest id anyone offers.
#pragma once
#include <Arduino.h>
#include <deque>

typedef enum CAN_DEV_TABLE { CAN3 = (uint32_t)0x401D8000 } CAN_DEV_TABLE;
enum { RX_SIZE_256 = 256, TX_SIZE_16 = 16 };

typedef struct CAN_message_t
    {
    uint32_t id = 0;
    struct { bool extended = 0; } flags;
    uint8_t len = 8;
    uint8_t buf[8] = { 0 };
    } CAN_message_t;

#define FLEXCAN_MB_CODE_TX_INACTIVE (8)
#define FLEXCAN_MB_CODE_TX_ONCE     (0x0C)
#define FLEXCAN_get_code(cs)        (((cs) & 0x0F000000UL) >> 24)
#define FLEXCANb_MBn_CS(b, n)       (g_fakeMbCs[n])

static const uint8_t FAKE_FIRST_TX_MB = 8, FAKE_MB_COUNT = 16;
inline uint32_t                  g_fakeMbCs[FAKE_MB_COUNT];
inline CAN_message_t             g_fakeMbMsg[FAKE_MB_COUNT];
inline std::deque<CAN_message_t> g_fakeTxQueue;

// One frame time on the wire. otherId = what the rest of the bus offers in
// this slot (0 = nothing). acked = false: nobody is listening, so nothing
// ever completes. Returns true, and the frame, if one of the gauge's won.
inline bool fakeCanSlot(uint32_t otherId, bool acked, CAN_message_t& sent)
    {
    int best = -1;
    for (int i = FAKE_FIRST_TX_MB; i < FAKE_MB_COUNT; i++)
        if (FLEXCAN_get_code(g_fakeMbCs[i]) == FLEXCAN_MB_CODE_TX_ONCE
            && (best < 0 || g_fakeMbMsg[i].id < g_fakeMbMsg[best].id)) best = i;
    if (!acked || best < 0 || (otherId && otherId < g_fakeMbMsg[best].id)) return false;

    sent = g_fakeMbMsg[best];
    g_fakeMbCs[best] = (uint32_t)FLEXCAN_MB_CODE_TX_INACTIVE << 24;
    if (!g_fakeTxQueue.empty()) // the transmit interrupt: next one, please
        {
        g_fakeMbMsg[best] = g_fakeTxQueue.front();
        g_fakeTxQueue.pop_front();
        g_fakeMbCs[best] = (uint32_t)FLEXCAN_MB_CODE_TX_ONCE << 24;
        }
    return true;
    }

template <CAN_DEV_TABLE BUS, int RX, int TX> class FlexCAN_T4
    {
public:
    void begin()
        {
        for (uint32_t& cs : g_fakeMbCs) cs = (uint32_t)FLEXCAN_MB_CODE_TX_INACTIVE << 24;
        g_fakeTxQueue.clear();
        }
    void setBaudRate(uint32_t) {}
    void setMaxMB(uint8_t) {}
    void enableFIFO(bool = true) {}
    void enableFIFOInterrupt(bool = true) {}
    void onReceive(void (*)(const CAN_message_t&)) {}
    uint32_t getTXQueueCount() { return (uint32_t)g_fakeTxQueue.size(); }
    uint64_t events() { return 0; }

    int write(const CAN_message_t& msg)
        {
        for (int i = FAKE_FIRST_TX_MB; i < FAKE_MB_COUNT; i++)
            if (FLEXCAN_get_code(g_fakeMbCs[i]) == FLEXCAN_MB_CODE_TX_INACTIVE)
                {
                g_fakeMbCs[i]  = (uint32_t)FLEXCAN_MB_CODE_TX_ONCE << 24;
                g_fakeMbMsg[i] = msg;
                return 1;
                }
        if ((int)g_fakeTxQueue.size() >= TX) return 0; // full: the NEW frame is lost
        g_fakeTxQueue.push_back(msg);
        return -1;
        }
    };
