#pragma once
#include <stdbool.h>
#include <stdint.h>

/*
 * Arming interlock and two-stage receiver failsafe.
 *
 * The receiver driver declares the link invalid after its own signal
 * timeout (100 ms without frames) or when the receiver reports failsafe.
 * While armed, an invalid link first enters stage 1: the craft keeps
 * flying with roll, pitch and yaw centred and the last valid throttle
 * held, so a short radio glitch does not drop the craft.  If the link is
 * still invalid when stage 1 expires, stage 2 disarms.
 *
 * Stage 1 lasts ARM_FAILSAFE_STAGE1_US after the receiver declares the
 * link invalid: with the 100 ms receiver timeout the motors stop about
 * 1 s after the last good frame.
 *
 * Arming requires the arm switch to have been seen low on a valid link
 * since the last arm attempt and since the last time the link was lost.
 * After a stage 2 disarm the pilot must therefore lower and raise the arm
 * switch again: the craft never re-arms by itself when the link returns.
 */
#define ARM_FAILSAFE_STAGE1_US 900000U

typedef enum {
    ARM_FAILSAFE_NONE = 0,   /* link valid or disarmed: normal control */
    ARM_FAILSAFE_STAGE1,     /* armed, link lost: centred sticks, held throttle */
    ARM_FAILSAFE_STAGE2      /* armed, link lost too long: disarm now */
} arm_failsafe_stage_t;

typedef struct {
    bool arm_switch_was_low;
    bool stage1_active;
    uint32_t stage1_started_us;
    float held_throttle_percent;
} arm_failsafe_t;

/* Track the arm switch.  Call every loop before any arming decision. */
static inline void arm_failsafe_update_switch(arm_failsafe_t *fs,
                                              bool link_valid,
                                              bool arm_switch)
{
    if (!link_valid) {
        /* The switch position is unknown while the link is down. */
        fs->arm_switch_was_low = false;
    } else if (!arm_switch) {
        fs->arm_switch_was_low = true;
    }
}

/* True when a disarmed craft may start arming with this throttle. */
static inline bool arm_failsafe_may_arm(const arm_failsafe_t *fs,
                                        bool link_valid, bool arm_switch,
                                        float throttle_percent,
                                        float max_throttle_percent)
{
    return link_valid && arm_switch && fs->arm_switch_was_low &&
           throttle_percent <= max_throttle_percent;
}

/* Consume the switch-low event: a failed or aborted arm attempt, or any
 * later disarm, requires the switch to be cycled again. */
static inline void arm_failsafe_arm_started(arm_failsafe_t *fs)
{
    fs->arm_switch_was_low = false;
    fs->stage1_active = false;
}

/*
 * Evaluate the failsafe for this loop.  throttle_percent is the current
 * receiver throttle and is remembered only while the link is valid.
 */
static inline arm_failsafe_stage_t arm_failsafe_update(arm_failsafe_t *fs,
                                                       bool armed,
                                                       bool link_valid,
                                                       float throttle_percent,
                                                       uint32_t now_us)
{
    if (!armed) {
        fs->stage1_active = false;
        return ARM_FAILSAFE_NONE;
    }
    if (link_valid) {
        fs->stage1_active = false;
        fs->held_throttle_percent = throttle_percent;
        return ARM_FAILSAFE_NONE;
    }
    if (!fs->stage1_active) {
        fs->stage1_active = true;
        fs->stage1_started_us = now_us;
    }
    if ((uint32_t)(now_us - fs->stage1_started_us) >= ARM_FAILSAFE_STAGE1_US) {
        fs->stage1_active = false;
        fs->arm_switch_was_low = false;
        return ARM_FAILSAFE_STAGE2;
    }
    return ARM_FAILSAFE_STAGE1;
}

static inline void arm_failsafe_reset(arm_failsafe_t *fs)
{
    fs->arm_switch_was_low = false;
    fs->stage1_active = false;
    fs->held_throttle_percent = 0.0f;
}
