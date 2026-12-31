#ifndef CHASSIS_STOP_INTEGRAL_H
#define CHASSIS_STOP_INTEGRAL_H

#include <stdint.h>

#define STOP_TAPER_HIGH_RPM 120.0f
#define STOP_TAPER_ZERO_RPM 20.0f

typedef struct {
    uint32_t sequence[4];
    uint8_t known, pending, latched;
} StopIntegralState;

/* One eligible near-zero sample clears I for that cycle. A second distinct
 * near-zero CAN feedback latches the clear until this brake episode ends. */
static inline uint8_t StopIntegral_Update(StopIntegralState *state,
                                          const float rpm[4], const uint32_t seq[4],
                                          uint8_t valid, float scale[4])
{
    uint8_t limited = 0;
    for (uint8_t i = 0; i < 4u; ++i) {
        uint8_t bit = (uint8_t)(1u << i);
        float speed = rpm[i] < 0.0f ? -rpm[i] : rpm[i];
        if (!(valid & bit)) {
            state->known &= (uint8_t)~bit;
            state->pending &= (uint8_t)~bit;
            continue;
        }
        if (!(state->known & bit) || state->sequence[i] != seq[i]) {
            uint8_t consecutive = (state->known & bit) &&
                                  seq[i] - state->sequence[i] == 1u;
            state->known |= bit;
            state->sequence[i] = seq[i];
            if (speed <= STOP_TAPER_ZERO_RPM) {
                if (consecutive && (state->pending & bit)) state->latched |= bit;
                state->pending |= bit;
            } else {
                state->pending &= (uint8_t)~bit;
            }
        }
        if (state->latched & bit) {
            scale[i] = 0.0f;
            limited |= bit;
        } else if (speed < STOP_TAPER_HIGH_RPM) {
            scale[i] = speed <= STOP_TAPER_ZERO_RPM ? 0.0f :
                       (speed - STOP_TAPER_ZERO_RPM) /
                       (STOP_TAPER_HIGH_RPM - STOP_TAPER_ZERO_RPM);
            limited |= bit;
        }
    }
    return limited;
}
#endif
