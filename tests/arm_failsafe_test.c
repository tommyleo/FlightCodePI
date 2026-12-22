/* PC regression for the arming interlock and two-stage failsafe. */
#include <assert.h>
#include <stdio.h>
#include "../src/app/arm_failsafe.h"

#define MAX_ARM_THROTTLE 5.0f

int main(void)
{
    arm_failsafe_t fs = {0};
    uint32_t t = 0U;

    /* Arming needs the switch seen low on a valid link first. */
    arm_failsafe_update_switch(&fs, true, true);
    assert(!arm_failsafe_may_arm(&fs, true, true, 0.0f, MAX_ARM_THROTTLE));
    arm_failsafe_update_switch(&fs, true, false);
    arm_failsafe_update_switch(&fs, true, true);
    assert(!arm_failsafe_may_arm(&fs, true, true, 20.0f, MAX_ARM_THROTTLE));
    assert(arm_failsafe_may_arm(&fs, true, true, 0.0f, MAX_ARM_THROTTLE));
    arm_failsafe_arm_started(&fs);
    bool armed = true;

    /* Flying, link valid: throttle remembered. */
    assert(arm_failsafe_update(&fs, armed, true, 47.0f, t) == ARM_FAILSAFE_NONE);
    assert(fs.held_throttle_percent == 47.0f);

    /* Short glitch: stage 1, throttle held, then recovery. */
    arm_failsafe_update_switch(&fs, false, false);
    assert(arm_failsafe_update(&fs, armed, false, 0.0f, t += 1000U) == ARM_FAILSAFE_STAGE1);
    assert(arm_failsafe_update(&fs, armed, false, 0.0f, t += 500000U) == ARM_FAILSAFE_STAGE1);
    assert(fs.held_throttle_percent == 47.0f);
    arm_failsafe_update_switch(&fs, true, true);
    assert(arm_failsafe_update(&fs, armed, true, 40.0f, t += 1000U) == ARM_FAILSAFE_NONE);

    /* Long loss: stage 2 exactly at the guard time. */
    const uint32_t lost = t += 1000U;
    assert(arm_failsafe_update(&fs, armed, false, 0.0f, lost) == ARM_FAILSAFE_STAGE1);
    assert(arm_failsafe_update(&fs, armed, false, 0.0f, lost + ARM_FAILSAFE_STAGE1_US - 1U) == ARM_FAILSAFE_STAGE1);
    assert(arm_failsafe_update(&fs, armed, false, 0.0f, lost + ARM_FAILSAFE_STAGE1_US) == ARM_FAILSAFE_STAGE2);
    armed = false;
    t = lost + ARM_FAILSAFE_STAGE1_US;

    /* Link returns with switch still up and throttle low: no re-arm. */
    arm_failsafe_update_switch(&fs, true, true);
    assert(arm_failsafe_update(&fs, armed, true, 0.0f, t += 1000U) == ARM_FAILSAFE_NONE);
    assert(!arm_failsafe_may_arm(&fs, true, true, 0.0f, MAX_ARM_THROTTLE));
    /* Pilot cycles the switch: arming allowed again. */
    arm_failsafe_update_switch(&fs, true, false);
    arm_failsafe_update_switch(&fs, true, true);
    assert(arm_failsafe_may_arm(&fs, true, true, 0.0f, MAX_ARM_THROTTLE));

    /* Switch low seen, then link lost while disarmed: cycle required. */
    arm_failsafe_update_switch(&fs, true, false);
    arm_failsafe_update_switch(&fs, false, false);
    arm_failsafe_update_switch(&fs, true, true);
    assert(!arm_failsafe_may_arm(&fs, true, true, 0.0f, MAX_ARM_THROTTLE));

    /* Timer wraps around 2^32 us without tripping early. */
    arm_failsafe_update_switch(&fs, true, false);
    arm_failsafe_arm_started(&fs);
    armed = true;
    assert(arm_failsafe_update(&fs, armed, false, 0.0f, 0xFFFFFF00U) == ARM_FAILSAFE_STAGE1);
    assert(arm_failsafe_update(&fs, armed, false, 0.0f, 1000U) == ARM_FAILSAFE_STAGE1);
    assert(arm_failsafe_update(&fs, armed, false, 0.0f, ARM_FAILSAFE_STAGE1_US) == ARM_FAILSAFE_STAGE2);

    /* Disarmed: never in failsafe. */
    assert(arm_failsafe_update(&fs, false, false, 0.0f, 0U) == ARM_FAILSAFE_NONE);

    puts("arm_failsafe_test: OK");
    return 0;
}
