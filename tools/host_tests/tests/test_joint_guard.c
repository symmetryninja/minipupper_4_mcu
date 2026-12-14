/* The knee linkage guard: main/robot/joint_guard.c. */
#include "test_harness.h"

#include <math.h>
#include <string.h>

#include "joint_guard.h"

#define NEAR(a, b) (fabsf((a) - (b)) < 1e-4f)

/* Servo index (0-based) of each leg's hip and knee. */
static const int HIP[JG_LEGS] = { 1, 4, 7, 10 };
static const int KNEE[JG_LEGS] = { 2, 5, 8, 11 };

static jg_config_t config(jg_mode_t mode)
{
    jg_config_t c = { mode, { -30.0f, -30.0f, -30.0f, -30.0f }, { 40.0f, 40.0f, 40.0f, 40.0f }, 0.0f };
    return c;
}

TEST_CASE(joint_guard_measures_knee_minus_hip_mirrored_on_the_left)
{
    float j[12] = { 0 };
    j[HIP[0]] = 10.0f; j[KNEE[0]] = 25.0f;     /* FR: right leg, d = knee - hip */
    j[HIP[1]] = 10.0f; j[KNEE[1]] = 25.0f;     /* FL: left leg, d = hip - knee  */
    CHECK(NEAR(jg_knee_hip_deg(0, j), 15.0f));
    CHECK(NEAR(jg_knee_hip_deg(1, j), -15.0f));
    CHECK(NEAR(jg_knee_hip_deg(2, j), 0.0f));
}

TEST_CASE(joint_guard_leaves_a_frame_inside_the_limits_alone)
{
    const jg_config_t c = config(JG_CLAMP);
    float j[12], before[12];
    for (int i = 0; i < 12; ++i) j[i] = (float)(i % 3) * 5.0f;   /* d = +5 / -5 */
    memcpy(before, j, sizeof j);
    jg_leg_stats_t s[JG_LEGS] = { { 0, 0.0f } };
    CHECK_EQ_INT(jg_check_frame(&c, j, s), 0);
    CHECK(memcmp(before, j, sizeof j) == 0);
    for (int leg = 0; leg < JG_LEGS; ++leg) CHECK_EQ_INT(s[leg].frames, 0);
}

TEST_CASE(joint_guard_clamps_only_the_knee_and_lands_on_the_limit)
{
    const jg_config_t c = config(JG_CLAMP);
    float j[12] = { 0 };
    j[HIP[0]] = 20.0f; j[KNEE[0]] = 75.0f;     /* FR d = +55: 15 past hi */
    j[HIP[3]] = -5.0f; j[KNEE[3]] = 40.0f;     /* RL d = -45: 15 past lo */
    jg_leg_stats_t s[JG_LEGS] = { { 0, 0.0f } };
    CHECK_EQ_INT(jg_check_frame(&c, j, s), (1u << 0) | (1u << 3));
    CHECK(NEAR(j[HIP[0]], 20.0f));
    CHECK(NEAR(jg_knee_hip_deg(0, j), c.hi_deg[0]));
    CHECK(NEAR(j[HIP[3]], -5.0f));
    CHECK(NEAR(jg_knee_hip_deg(3, j), c.lo_deg[3]));
    CHECK_EQ_INT(s[0].frames, 1);
    CHECK(NEAR(s[0].worst_deg, 15.0f));
    CHECK(NEAR(s[3].worst_deg, 15.0f));
    CHECK_EQ_INT(s[1].frames, 0);
}

TEST_CASE(joint_guard_report_counts_without_changing_the_frame)
{
    const jg_config_t c = config(JG_REPORT);
    float j[12] = { 0 };
    j[HIP[1]] = 0.0f; j[KNEE[1]] = 50.0f;      /* FL d = -50: 20 past lo */
    float before[12];
    memcpy(before, j, sizeof j);
    jg_leg_stats_t s[JG_LEGS] = { { 0, 0.0f } };
    CHECK_EQ_INT(jg_check_frame(&c, j, s), 1u << 1);
    CHECK(memcmp(before, j, sizeof j) == 0);
    CHECK_EQ_INT(s[1].frames, 1);
    CHECK(NEAR(s[1].worst_deg, 20.0f));
}

TEST_CASE(joint_guard_keeps_the_worst_overshoot_across_frames)
{
    const jg_config_t c = config(JG_REPORT);
    jg_leg_stats_t s[JG_LEGS] = { { 0, 0.0f } };
    const float overs[] = { 3.0f, 9.0f, 1.0f };
    for (int k = 0; k < 3; ++k) {
        float j[12] = { 0 };
        j[KNEE[2]] = c.hi_deg[2] + overs[k];      /* RR, hip 0 */
        jg_check_frame(&c, j, s);
    }
    CHECK_EQ_INT(s[2].frames, 3);
    CHECK(NEAR(s[2].worst_deg, 9.0f));
}

TEST_CASE(joint_guard_off_does_nothing_and_stats_are_optional)
{
    jg_config_t c = config(JG_OFF);
    float j[12] = { 0 };
    j[KNEE[0]] = 90.0f;
    CHECK_EQ_INT(jg_check_frame(&c, j, NULL), 0);
    CHECK(NEAR(j[KNEE[0]], 90.0f));
    c.mode = JG_CLAMP;
    CHECK_EQ_INT(jg_check_frame(&c, j, NULL), 1u);
    CHECK(NEAR(jg_knee_hip_deg(0, j), c.hi_deg[0]));
}

TEST_CASE(joint_guard_mode_names_round_trip)
{
    for (int m = JG_OFF; m <= JG_CLAMP; ++m)
        CHECK_EQ_INT(jg_mode_from_name(jg_mode_name((jg_mode_t)m)), m);
    CHECK_EQ_INT(jg_mode_from_name("CLAMP"), -1);
    CHECK_EQ_INT(jg_mode_from_name(NULL), -1);
}

TEST_CASE(joint_guard_refuses_limits_that_would_disable_or_jam_it)
{
    jg_config_t c = config(JG_CLAMP);
    CHECK(jg_config_valid(&c));
    c.lo_deg[2] = 5.0f;                         /* fold limit past the stand */
    CHECK(!jg_config_valid(&c));
    c = config(JG_CLAMP);
    c.hi_deg[1] = 0.0f;
    CHECK(!jg_config_valid(&c));
    c = config(JG_CLAMP);
    c.hi_deg[3] = JG_OPEN_MAX_DEG + 1.0f;
    CHECK(!jg_config_valid(&c));
    c = config(JG_CLAMP);
    c.lo_deg[0] = NAN;
    CHECK(!jg_config_valid(&c));
    c = config(JG_CLAMP);
    c.mode = (jg_mode_t)7;
    CHECK(!jg_config_valid(&c));
    c = config(JG_CLAMP);
    c.soft_deg = 8.0f;
    CHECK(jg_config_valid(&c));
    c.soft_deg = -1.0f;
    CHECK(!jg_config_valid(&c));
    c.soft_deg = 30.0f;                         /* as wide as the fold limit: the stand would ease */
    CHECK(!jg_config_valid(&c));
}

TEST_CASE(joint_guard_holds_each_leg_to_its_own_limits)
{
    /* one SKU1's measured ranges: FR folds least, FL opens least */
    const jg_config_t c = { JG_CLAMP, { -43.0f, -78.0f, -63.0f, -73.0f }, { 72.0f, 34.0f, 51.0f, 38.0f }, 0.0f };
    float j[12] = { 0 };
    j[KNEE[0]] = -60.0f;                       /* FR d = -60: past its -43 */
    j[KNEE[1]] = 60.0f;                        /* FL d = -60: inside its -78 */
    j[KNEE[2]] = 45.0f;                        /* RR d = +45: inside its 51 */
    j[KNEE[3]] = -45.0f;                       /* RL d = +45: past its 38 */
    CHECK_EQ_INT(jg_check_frame(&c, j, NULL), (1u << 0) | (1u << 3));
    CHECK(NEAR(jg_knee_hip_deg(0, j), -43.0f));
    CHECK(NEAR(jg_knee_hip_deg(1, j), -60.0f));
    CHECK(NEAR(jg_knee_hip_deg(2, j), 45.0f));
    CHECK(NEAR(jg_knee_hip_deg(3, j), 38.0f));
}

TEST_CASE(joint_guard_soft_stop_is_exact_inside_the_band)
{
    for (float d = -21.9f; d < 31.9f; d += 0.5f)
        CHECK(jg_soften(d, -30.0f, 40.0f, 8.0f) == d);
}

TEST_CASE(joint_guard_soft_stop_eases_monotonically_and_never_passes_the_limit)
{
    const float lo = -30.0f, hi = 40.0f, w = 8.0f;
    float prev = jg_soften(-200.0f, lo, hi, w);
    for (float d = -199.5f; d <= 200.0f; d += 0.5f) {
        const float out = jg_soften(d, lo, hi, w);
        CHECK_MSG(out >= prev, "not monotonic at d = %f", (double)d);
        CHECK_MSG(out >= lo && out <= hi, "past a limit at d = %f", (double)d);
        prev = out;
    }
    /* at the limit itself: limit - w (1 - tanh 1) */
    CHECK(fabsf(jg_soften(hi, lo, hi, w) - (hi - w * (1.0f - tanhf(1.0f)))) < 1e-4f);
    CHECK(fabsf(jg_soften(lo, lo, hi, w) - (lo + w * (1.0f - tanhf(1.0f)))) < 1e-4f);
}

TEST_CASE(joint_guard_soft_stop_meets_the_line_without_a_kink)
{
    const float hi = 40.0f, w = 8.0f, edge = hi - w, h = 0.01f;
    const float slope = (jg_soften(edge + h, -30.0f, hi, w) - jg_soften(edge, -30.0f, hi, w)) / h;
    CHECK(fabsf(slope - 1.0f) < 0.01f);
}

TEST_CASE(joint_guard_soft_clamp_counts_what_was_asked)
{
    jg_config_t c = config(JG_CLAMP);
    c.soft_deg = 8.0f;
    jg_leg_stats_t s[JG_LEGS] = { { 0, 0.0f } };
    float j[12] = { 0 };
    j[KNEE[0]] = 36.0f;                        /* FR d = 36: in the band, not past */
    j[KNEE[2]] = 55.0f;                        /* RR d = 55: 15 past */
    CHECK_EQ_INT(jg_check_frame(&c, j, s), 1u << 2);
    CHECK(jg_knee_hip_deg(0, j) < 36.0f && jg_knee_hip_deg(0, j) > 32.0f);
    CHECK(jg_knee_hip_deg(2, j) < c.hi_deg[2]);
    CHECK_EQ_INT(s[0].frames, 0);
    CHECK(NEAR(s[2].worst_deg, 15.0f));
}
