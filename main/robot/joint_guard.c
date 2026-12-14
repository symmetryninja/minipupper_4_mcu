/* joint_guard.c - keeps every leg's knee linkage short of over-centre.
 * See joint_guard.h for the why and the frame. No ESP-IDF in here. */
#include "joint_guard.h"

#include <math.h>
#include <string.h>

/* Servo index (0-based) of each leg's hip and knee, and which way the leg's
 * servos face: the right legs +1, the left legs -1 (SK_SIGN). */
static const int HIP[JG_LEGS] = { 1, 4, 7, 10 };
static const int KNEE[JG_LEGS] = { 2, 5, 8, 11 };
static const float SIDE[JG_LEGS] = { +1.0f, -1.0f, +1.0f, -1.0f };

float jg_knee_hip_deg(int leg, const float joint_deg[12])
{
    return SIDE[leg] * (joint_deg[KNEE[leg]] - joint_deg[HIP[leg]]);
}

float jg_soften(float d, float lo, float hi, float w)
{
    if (!(w > 0.0f)) return d < lo ? lo : (d > hi ? hi : d);
    const float top = hi - w, bottom = lo + w;
    if (d > top)    return top + w * tanhf((d - top) / w);
    if (d < bottom) return bottom - w * tanhf((bottom - d) / w);
    return d;
}

unsigned jg_check_frame(const jg_config_t *cfg, float joint_deg[12],
                        jg_leg_stats_t stats[JG_LEGS])
{
    if (cfg->mode == JG_OFF) return 0;
    unsigned past = 0;
    for (int leg = 0; leg < JG_LEGS; ++leg) {
        const float lo = cfg->lo_deg[leg], hi = cfg->hi_deg[leg];
        const float d = jg_knee_hip_deg(leg, joint_deg);
        const float over = d < lo ? lo - d : (d > hi ? d - hi : 0.0f);
        if (over > 0.0f) {
            past |= 1u << leg;
            if (stats) {
                stats[leg].frames++;
                if (over > stats[leg].worst_deg) stats[leg].worst_deg = over;
            }
        }
        if (cfg->mode != JG_CLAMP) continue;
        const float sent = jg_soften(d, lo, hi, cfg->soft_deg);
        /* d = s * (knee - hip), so the knee that gives d = sent is */
        if (sent != d) joint_deg[KNEE[leg]] = joint_deg[HIP[leg]] + SIDE[leg] * sent;
    }
    return past;
}

int jg_config_valid(const jg_config_t *cfg)
{
    if (!(cfg->mode >= JG_OFF && cfg->mode <= JG_CLAMP)) return 0;
    for (int leg = 0; leg < JG_LEGS; ++leg) {
        /* written so that NaN fails every test */
        if (!(cfg->lo_deg[leg] >= JG_FOLD_MIN_DEG && cfg->lo_deg[leg] < 0.0f &&
              cfg->hi_deg[leg] > 0.0f && cfg->hi_deg[leg] <= JG_OPEN_MAX_DEG &&
              cfg->soft_deg >= 0.0f && cfg->soft_deg <= JG_SOFT_MAX_DEG &&
              cfg->soft_deg < -cfg->lo_deg[leg] && cfg->soft_deg < cfg->hi_deg[leg]))
            return 0;
    }
    return 1;
}

static const char *const MODE_NAMES[] = { "off", "report", "clamp" };

const char *jg_mode_name(jg_mode_t mode)
{
    return (mode >= JG_OFF && mode <= JG_CLAMP) ? MODE_NAMES[mode] : "off";
}

int jg_mode_from_name(const char *name)
{
    if (!name) return -1;
    for (int i = 0; i <= JG_CLAMP; ++i) {
        if (strcmp(name, MODE_NAMES[i]) == 0) return i;
    }
    return -1;
}
