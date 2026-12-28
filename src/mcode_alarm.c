/*
  mcode_alarm.c - M101: stop everything with an alarm, from a G-code program or macro

  A macro that finds an unsafe state (a tool change macro that still sees a tool in the
  spindle after unloading it, or no tool after loading one) needs more than an error:
  an error only stops the macro, and a sender may let the job go on. M101 resets the
  core as a hard limit does (motion and program stopped, spindle and coolant off) and
  raises ALARM:50, which needs a reset and an unlock ($X) to clear. The macro prints the
  reason just before, with (print, ...) or (msg, ...).

  M101 waits for the buffered motions to complete on the machine. In check mode ($C) it
  does nothing.

  Part of GRBL2MACH. GPL-3.0-or-later.
*/

#include <stdio.h>
#include <string.h>

#include "mcode_alarm.h"
#include "slicer.h"

#include "grbl/hal.h"
#include "grbl/motion_control.h"
#include "grbl/state_machine.h"

#define MCODE_ALARM     UserMCode_Generic1  // M101
#define ALARM_MACRO     ((alarm_code_t)50)

static user_mcode_ptrs_t user_mcode;

static const alarm_detail_t alarm_detail[] = {
    { ALARM_MACRO, "Stopped by M101 (macro check failed, e.g. tool change). See the message before the alarm, fix the cause, then reset and unlock." }
};

static alarm_details_t alarm_details = {
    .alarms = alarm_detail,
    .n_alarms = sizeof(alarm_detail) / sizeof(alarm_detail_t)
};

static user_mcode_type_t mcode_check (user_mcode_t mcode)
{
    return mcode == MCODE_ALARM ? UserMCode_Normal
                                : (user_mcode.check ? user_mcode.check(mcode) : UserMCode_Unsupported);
}

static status_code_t mcode_validate (parser_block_t *gc_block)
{
    if(gc_block->user_mcode != MCODE_ALARM)
        return user_mcode.validate ? user_mcode.validate(gc_block) : Status_Unhandled;

    gc_block->user_mcode_sync = true;   // after the motions already planned

    return Status_OK;
}

static void mcode_execute (sys_state_t state, parser_block_t *gc_block)
{
    if(gc_block->user_mcode != MCODE_ALARM) {
        if(user_mcode.execute)
            user_mcode.execute(state, gc_block);
        return;
    }

    if(state == STATE_CHECK_MODE)
        return;

    // The core has planned and simulated the moves before M101, but the machine runs a little
    // behind: let it finish them, as the reset would drop what it has not executed yet.
    if(!slicer_wait_machine_idle(2000))
        fprintf(stderr, "[mcode] M101: machine not at rest after 2 s, reset anyway\n");

    fprintf(stderr, "[mcode] M101: core reset with ALARM:%d\n", (int)ALARM_MACRO);
    mc_reset();
    system_set_exec_alarm(ALARM_MACRO);
}

void mcode_alarm_init (void)
{
    memcpy(&user_mcode, &grbl.user_mcode, sizeof(user_mcode_ptrs_t));

    grbl.user_mcode.check = mcode_check;
    grbl.user_mcode.validate = mcode_validate;
    grbl.user_mcode.execute = mcode_execute;

    alarms_register(&alarm_details);
}
