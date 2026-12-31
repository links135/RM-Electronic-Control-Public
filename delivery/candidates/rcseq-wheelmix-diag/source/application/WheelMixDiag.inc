/* Diagnostic-only capture. CPU-owned CCM, never passed to DMA. */
#define MIX_CAP 840u
#define MIX_STEP 1u
typedef struct {
    uint32_t cycle, tick, dwt, feedback_tick[4];
    float target[4];
    int16_t x, y, w, rpm[4], current[4], pid_rpm[4];
    uint8_t valid, policy;
} WheelMixRow;
typedef char WheelMixRowSize[(sizeof(WheelMixRow) == 76u) ? 1 : -1];
typedef struct {
    uint32_t magic, run, state, count, max_cycles, stride;
    WheelMixRow rows[MIX_CAP];
} WheelMixLog;
volatile WheelMixLog g_wheelmix __attribute__((section("WHEELMIX_CCM")));
volatile uint32_t g_wheelmix_request;
static volatile WheelMixRow *mix_row;
static uint32_t mix_cycle;

extern uint8_t Handover_WheelMixFeedback(int16_t rpm[4], uint32_t stamp[4]);

static void WheelMix_Begin(uint8_t legacy_busy)
{
    mix_row = 0;
    ++mix_cycle;
    uint32_t req = g_wheelmix_request;
    if (req != 0u) {
        g_wheelmix_request = 0;
        if (req == 2u && g_wheelmix.state == 1u) {
            __DMB();
            g_wheelmix.state = g_wheelmix.count ? 2u : 3u;
        } else if (req == 3u && g_wheelmix.state >= 2u) {
            g_wheelmix.state = 0u;
        } else if (req == 1u && g_wheelmix.state == 0u && !legacy_busy) {
            CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
            DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
            g_wheelmix.magic = 0x32584D57u;
            ++g_wheelmix.run;
            g_wheelmix.count = 0;
            g_wheelmix.max_cycles = 0;
            g_wheelmix.stride = MIX_STEP;
            g_wheelmix.state = 1u;
        }
    }
    if (g_wheelmix.state != 1u) return;
    if (legacy_busy) {
        __DMB();
        g_wheelmix.state = 3u;
        return;
    }
    mix_row = &g_wheelmix.rows[g_wheelmix.count];
}

static void WheelMix_Commit(const float target[4],
                            int16_t i0, int16_t i1, int16_t i2, int16_t i3,
                            uint8_t policy, uint8_t tuner)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t stamp[4];
    int16_t rpm[4];
    uint8_t seen = Handover_WheelMixFeedback(rpm, stamp);
    uint32_t now = HAL_GetTick();
    for (uint8_t i = 0; i < 4u; ++i) {
        mix_row->target[i] = target[i];
        mix_row->rpm[i] = rpm[i];
        mix_row->pid_rpm[i] = tuner ? 0 : (int16_t)PIDChassisSpeed[i].ActualValue;
        mix_row->feedback_tick[i] = stamp[i];
        if (now - stamp[i] > HO_WHEEL_AGE_MS) seen &= ~(1u << i);
    }
    mix_row->current[0] = i0;
    mix_row->current[1] = i1;
    mix_row->current[2] = i2;
    mix_row->current[3] = i3;
    mix_row->tick = now;
    mix_row->dwt = start;
    mix_row->cycle = mix_cycle;
    mix_row->policy = policy | (tuner ? 0x80u : 0u);
    mix_row->valid = seen & 15u;
    __DMB();
    ++g_wheelmix.count;
    uint32_t cost = DWT->CYCCNT - start;
    if (cost > g_wheelmix.max_cycles) g_wheelmix.max_cycles = cost;
    if (g_wheelmix.count == MIX_CAP) {
        __DMB();
        g_wheelmix.state = 2u;
    }
}
