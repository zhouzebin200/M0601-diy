#include <stdint.h>
/* Called only after stock CRC, unicast ID and velocity mode checks.
 * Legacy 0x64: preserve clamp followed by scaling. Extended frames keep
 * bytes 2:3 zero so that an unmodified speed-mode motor sees stop. */
int16_t velocity_q5(const uint8_t *p) {
    int rpm = (int16_t)((p[2]<<8) | p[3]);
    if (p[8]==0xd5
#ifdef FEEDBACK_Q5
        || p[8]==0xd6
#endif
    ) {
        int q = (int16_t)((p[4]<<8) | p[5]);
        if (rpm || p[7] || q < -160*32 || q > 160*32) return 0;
        return q;
    }
    if (rpm > 1000) rpm=1000;
    if (rpm < -1000) rpm=-1000;
    return rpm*32;
}
