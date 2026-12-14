/* joint_guard.h - keeps every leg's knee linkage short of over-centre.
 *
 * WHY
 *   The knee servo sits on the body and turns the calf through a four-bar
 *   linkage, so what bends the knee is the DIFFERENCE between the knee and hip
 *   servos, not the knee servo alone (stanford_kinematics.cc:
 *   knee = hip - (pi - beta)). The gaits, the built-in moves, Move and Lua
 *   skills and the Pi link all write hips and knees independently. A pair that
 *   takes the difference past the linkage's range pushes it over centre, where
 *   it locks and the servos stall against each other until someone frees the
 *   leg by hand. The RL runner already keeps its targets inside the knee
 *   coupling (policy_core.c, pol_bounds_clamp); this does the same for every
 *   other frame flush() sends to the driver boards.
 *
 * WHAT IT MEASURES
 *   Per leg, the knee-hip difference in degrees from the calibrated stand:
 *
 *       d = s * ((knee - knee_offset) - (hip - hip_offset))
 *
 *   s = +1 for the right legs and -1 for the left, whose servos face the
 *   other way (SK_SIGN in stanford_kinematics.cc). d = 0 in the stand,
 *   d > 0 opens the knee (straighter leg), d < 0 folds it.
 *
 * WHAT IT DOES
 *   JG_REPORT counts the frames where d leaves [lo, hi], and by how much, and
 *   changes nothing: run each move once and read the counts to see which ones
 *   would hit the linkage. JG_CLAMP also keeps the knee target inside the
 *   limits. The hip is left alone, so the thigh goes where it was told and
 *   only the calf stops short.
 *
 *   The stop is soft: d passes unchanged until it is soft_deg from a limit,
 *   then eases towards the limit (jg_soften) and never passes it. A move
 *   that asks for too much keeps its shape and runs out of travel gradually,
 *   instead of the servo slamming to a stop that a landing then loads.
 *
 *   Pure C, no ESP-IDF: the host tests (tools/host_tests) run it as is.
 */
#ifndef JOINT_GUARD_H
#define JOINT_GUARD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define JG_LEGS 4                       /* FR, FL, RR, RL */

typedef enum {
    JG_OFF = 0,                         /* nothing checked                     */
    JG_REPORT = 1,                      /* count frames past a limit, change nothing */
    JG_CLAMP = 2,                       /* count them and hold the knee at the limit */
} jg_mode_t;

/* Per leg, because the linkages differ: on one SKU1 the four legs' ranges were
 * each about 120 deg wide but sat up to 37 deg apart. Measure them (the
 * linkage's screw stops) on the robot; see docs/NEW_BOARD_BRINGUP.md. */
typedef struct {
    jg_mode_t mode;
    float lo_deg[JG_LEGS];              /* most folded each leg may go, d (< 0) */
    float hi_deg[JG_LEGS];              /* most open, d (> 0)                  */
    float soft_deg;                     /* width of the easing band inside each limit; 0 = hard */
} jg_config_t;

typedef struct {
    uint32_t frames;                    /* frames with d past a limit          */
    float worst_deg;                    /* furthest past a limit, deg (> 0)    */
} jg_leg_stats_t;

/* Checks one outgoing frame. joint_deg[i] is servo i + 1 in degrees from the
 * calibrated stand (calibration offset removed), servo order as robot.h
 * (FR abd, hip, knee, FL ..., RR ..., RL ...). In JG_CLAMP every knee within
 * soft_deg of a limit, or past it, is changed in place. stats may be NULL; it
 * counts what was asked for, not what was sent. Returns a bit per leg that
 * was asked past a limit (bit 0 = FR), whatever the mode except JG_OFF. */
unsigned jg_check_frame(const jg_config_t *cfg, float joint_deg[12],
                        jg_leg_stats_t stats[JG_LEGS]);

/* The soft stop on one d: d itself while it is more than w inside [lo, hi],
 * then a tanh easing that meets it with the same slope and tends to the limit
 * (asked for the limit itself, it gives limit - 0.24 w). w <= 0: a plain
 * clamp. Monotonic, so a move still goes the way it was asked to. */
float jg_soften(float d, float lo, float hi, float w);

/* d for one leg (0..3) of a frame laid out as above. */
float jg_knee_hip_deg(int leg, const float joint_deg[12]);

/* 1 when cfg is usable: a known mode, on every leg lo_deg in
 * [JG_FOLD_MIN_DEG, 0) and hi_deg in (0, JG_OPEN_MAX_DEG], and soft_deg in
 * [0, JG_SOFT_MAX_DEG] and narrower than every leg's distance from the stand
 * to a limit, so the stand itself is never eased. Anything else would let a typo disable the guard or
 * clamp every frame, so the setters refuse it. */
#define JG_FOLD_MIN_DEG (-90.0f)
#define JG_OPEN_MAX_DEG 120.0f
#define JG_SOFT_MAX_DEG 30.0f
int jg_config_valid(const jg_config_t *cfg);

/* "off", "report" or "clamp"; jg_mode_from_name returns -1 for anything else. */
const char *jg_mode_name(jg_mode_t mode);
int jg_mode_from_name(const char *name);

#ifdef __cplusplus
}
#endif

#endif /* JOINT_GUARD_H */
