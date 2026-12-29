/*
  atc_link.h - what the tool changer page of the window needs from the core

  Part of GRBL2MACH. GPL-3.0-or-later.

  The core thread publishes a copy of the machine state a few times per second and runs the
  requests; the window never touches the core's data and never makes the core wait.
*/

#ifndef atc_link_h
#define atc_link_h

#include <stdbool.h>

typedef struct {
    bool idle;              // at rest, no alarm
    bool homed;             // X, Y and Z
    float pos[3];           // machine position, mm
    float min[3], max[3];   // travel, valid when homed
    bool probe_ok;          // the last probing move touched
    float probe[3];         // where, machine position
    bool toolsetter;        // tool length sensor declared ($450)
    float sensor[2];        // its X Y (G59.3), 0 0 = not set
    bool run_on_t0;         // $675: M6 T0 runs tc.macro
} atc_machine_t;

void atc_link_poll (void);                      // core thread, from the realtime hook
bool atc_link_get (atc_machine_t *machine);     // any thread; false: the core is not running yet
void atc_link_reload (void);                    // any thread: P600.macro is read again at the next tool change
void atc_link_run_on_t0 (void);                 // any thread: sets $675 bit 0

#endif
