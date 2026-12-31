/*
  tool_memory.c - the tool in the spindle and its length, remembered when the bridge restarts

  Part of GRBL2MACH. GPL-3.0-or-later.
*/

#include <math.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "platform.h"      // before the core, whose On and Off clash with the Windows headers

#include "grbl/hal.h"
#include "grbl/state_machine.h"
#include "grbl/ngc_params.h"

#include "tool_memory.h"

#define PARAM_LAST_LENGTH   1610    // + tool number: last length measured, see macros/atc/tc.macro
#define RESTORE_MS          2000

typedef union {
    struct { int32_t tool; float length; } v;
    uint64_t bits;
} record_t;

static char path[300];
static atomic_ullong wanted;        // what the file must hold
static uint64_t written;            // owned by whoever holds writing
static atomic_flag writing = ATOMIC_FLAG_INIT;
static atomic_bool restore_asked, forget_asked;

// Core thread, but for tool_memory_start()
static bool asked, restoring, sent, blocking;
static uint32_t sent_at;
static record_t old;

static void write_file (void)
{
    record_t r;
    char tmp[sizeof(path) + 4];

    while(atomic_flag_test_and_set(&writing))
        platform_sleep(1000);
    r.bits = atomic_load(&wanted);
    if(r.bits != written) {
        snprintf(tmp, sizeof(tmp), "%s.tmp", path);
        FILE *f = fopen(tmp, "w");
        if(f) {
            fprintf(f, "; GRBL2MACH: tool in the spindle and length offset applied (mm), do not edit\n%d %.5f\n", (int)r.v.tool, r.v.length);
            bool ok = !ferror(f);
            ok = !fclose(f) && ok;
#ifdef WIN32
            if(ok && MoveFileExA(tmp, path, MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
#else
            if(ok && !rename(tmp, path))
#endif
                written = r.bits;
        }
    }
    atomic_flag_clear(&writing);
}

// The disk may take its time: never on the core thread
static PLAT_THREAD_FUNC(writer, arg)
{
    (void)arg;
    while(true) {
        write_file();
        platform_sleep(100000);
    }

    return 0;
}

void tool_memory_start (const char *eeprom_file, bool can_ask)
{
    char line[120];
    int tool;
    float length;
    size_t n = strlen(eeprom_file);
    FILE *f;

    if(n > 4 && eeprom_file[n - 4] == '.')
        n -= 4;
    snprintf(path, sizeof(path), "%.*s.tool", (int)n, eeprom_file);

    // A new EEPROM.DAT has no work zero to protect
    bool same_eeprom = (f = fopen(eeprom_file, "rb")) != NULL;
    if(f)
        fclose(f);
    old.bits = 0;
    if((f = fopen(path, "r"))) {
        while(fgets(line, sizeof(line), f))
            if(sscanf(line, "%d %f", &tool, &length) == 2 && tool >= 0 && isfinite(length)) {
                old.v.tool = tool;
                old.v.length = length;
            }
        fclose(f);
    }
    atomic_store(&wanted, old.bits);
    written = old.bits;
    if(same_eeprom && old.v.length != 0.0f) {
        printf("[tool] WARNING: T%d was in the spindle with a length of %.3f mm at the end of the last run. The work zero is kept, not this length.\n",
                (int)old.v.tool, old.v.length);
        if(can_ask)
            asked = blocking = true;
        else
            printf("[tool] If it is still there: M61 Q%d then G43.1 Z%.3f (in mm). If not, measure the tool or set the work zero again.\n",
                    (int)old.v.tool, old.v.length);
    }
    platform_start_thread(writer);
    atexit(write_file);
}

void tool_memory_now (tool_info_t *info)
{
    info->tool = gc_state.tool ? (int)gc_state.tool->tool_id : 0;
    info->length = gc_state.modal.tool_length_offset[Z_AXIS];
    // After M6 T0 the offset of the last tool is still on: it says nothing about what is fitted next
    info->measured = info->tool != 0 && info->length != 0.0f;
    info->asked = asked;
    info->restoring = restoring;
    info->old_tool = (int)old.v.tool;
    info->old_length = old.v.length;
}

bool tool_memory_blocks (bool jog)
{
    // A macro measures or changes the tool, with its own checks
    return blocking && !jog && !grbl.on_macro_return;
}

void tool_memory_poll (void)
{
    tool_info_t now;
    record_t r = {0};
    char line[60];

    tool_memory_now(&now);
    if(asked) {
        if(atomic_exchange(&restore_asked, false))
            restoring = true;
        if(now.length != 0.0f) {
            asked = false;
            printf("[tool] T%d, length %.3f mm: %s\n", now.tool, now.length, restoring ? "restored" : "measured since the restart");
        } else if(atomic_exchange(&forget_asked, false)) {
            asked = false;
            printf("[tool] the tool of the last run is no longer in the spindle: said by the user\n");
        } else if(restoring && sent && hal.get_elapsed_ticks() - sent_at > RESTORE_MS)
            restoring = sent = false;       // refused by the core: asks again
        else if(restoring && !sent && state_get() == STATE_IDLE && !hal.stream.file) {
            snprintf(line, sizeof(line), "M61Q%dG43.1Z%.5f", (int)old.v.tool, old.v.length * (gc_state.modal.units_imperial ? 1.0f / 25.4f : 1.0f));
            gc_state.last_error = Status_OK;
            if((sent = grbl.enqueue_gcode(line))) {
                sent_at = hal.get_elapsed_ticks();
                if(old.v.tool > 0 && old.v.tool < 100)
                    ngc_param_set((ngc_param_id_t)(PARAM_LAST_LENGTH + old.v.tool), old.v.length);
            }
        }
        if(asked)
            return;     // the file keeps the last run
        restoring = blocking = false;
    }
    atomic_store(&restore_asked, false);
    atomic_store(&forget_asked, false);

    // An empty spindle has no length, whatever offset the changer left
    r.v.tool = now.tool;
    r.v.length = now.tool == 0 && hal.driver_cap.atc ? 0.0f : now.length;
    if(r.v.length == 0.0f)
        r.v.length = 0.0f;      // not -0
    if(*path && r.bits != atomic_load(&wanted))
        atomic_store(&wanted, r.bits);
}

void tool_memory_restore (void)
{
    atomic_store(&restore_asked, true);
}

void tool_memory_forget (void)
{
    atomic_store(&forget_asked, true);
}
