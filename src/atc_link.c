/*
  atc_link.c - what the tool changer page of the window needs from the core

  Part of GRBL2MACH. GPL-3.0-or-later.
*/

#include <stdatomic.h>
#include <string.h>

#include "grbl/hal.h"
#include "grbl/settings.h"
#include "grbl/state_machine.h"
#include "grbl/ngc_params.h"

#include "driver.h"
#include "atc_link.h"

#define PARAM_LOADED    1600    // set by P600.macro, tested by tc.macro and P602.macro
#define PERIOD_MS       100

static atc_machine_t shared;
static atomic_uint serial;      // odd while shared is being written, 0 before the first copy
static atomic_bool reload_asked, t0_asked;

void atc_link_poll (void)
{
    static uint32_t last;
    static float sensor[2];
    uint32_t now = hal.get_elapsed_ticks();

    if(atomic_load(&serial) && now - last < PERIOD_MS)
        return;
    last = now;

    bool idle = state_get() == STATE_IDLE;

    if(idle && atomic_exchange(&reload_asked, false))
        ngc_param_set(PARAM_LOADED, 0.0f);
    if(idle && atomic_exchange(&t0_asked, false) && !settings.macro_atc_flags.execute_m6t0) {
        settings.macro_atc_flags.execute_m6t0 = On;
        settings_write_global();
    }

    atc_machine_t m = { .idle = idle, .homed = (sys.homed.mask & 0x07) == 0x07,
                        .probe_ok = sys.flags.probe_succeeded, .toolsetter = driver_has_toolsetter(),
                        .run_on_t0 = settings.macro_atc_flags.execute_m6t0 };
    coord_system_data_t g59_3;

    if(idle && settings_read_coord_data(CoordinateSystem_G59_3, &g59_3)) {
#if COMPATIBILITY_LEVEL <= 1
        sensor[0] = g59_3.coord.values[X_AXIS];
        sensor[1] = g59_3.coord.values[Y_AXIS];
#endif
    }
    memcpy(m.sensor, sensor, sizeof(sensor));
    for(int i = 0; i < 3; i++) {
        m.pos[i] = (float)sys.position[i] / settings.axis[i].steps_per_mm;
        m.probe[i] = (float)sys.probe_position[i] / settings.axis[i].steps_per_mm;
        m.min[i] = sys.work_envelope.min.values[i];
        m.max[i] = sys.work_envelope.max.values[i];
    }

    atomic_fetch_add(&serial, 1);
    atomic_thread_fence(memory_order_seq_cst);
    shared = m;
    atomic_thread_fence(memory_order_seq_cst);
    atomic_fetch_add(&serial, 1);
}

bool atc_link_get (atc_machine_t *machine)
{
    unsigned before, after;

    for(int tries = 0; tries < 100; tries++) {
        before = atomic_load(&serial);
        if(!before)
            return false;
        atomic_thread_fence(memory_order_seq_cst);
        *machine = shared;
        atomic_thread_fence(memory_order_seq_cst);
        after = atomic_load(&serial);
        if(before == after && !(before & 1))
            return true;
    }

    return false;
}

void atc_link_reload (void)
{
    atomic_store(&reload_asked, true);
}

void atc_link_run_on_t0 (void)
{
    atomic_store(&t0_asked, true);
}
