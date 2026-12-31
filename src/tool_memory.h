/*
  tool_memory.h - the tool in the spindle and its length, remembered when the bridge restarts

  Part of GRBL2MACH. GPL-3.0-or-later.

  The core keeps the work zero in EEPROM.DAT but forgets the tool length offset (G43.1): after a
  restart, the same tool would go too low by its whole length. The offset is written next to
  EEPROM.DAT whenever it changes. When one was applied at the end of the last run, the window asks
  whether the tool is still there; until it knows, the core refuses the moves of a sender (jogs,
  homing and macros run). Without the window nobody can answer: a warning only.
*/

#ifndef tool_memory_h
#define tool_memory_h

#include <stdbool.h>

typedef struct {
    int tool;                   // number, 0: empty spindle
    float length;               // offset applied in Z, mm
    bool measured;              // that offset is the length of that tool, as far as the core knows
    bool asked;                 // nobody has said yet whether the tool of the last run is still there
    bool restoring;             // yes, it is: applied as soon as the machine is at rest
    int old_tool;               // the tool of the last run
    float old_length;
} tool_info_t;

void tool_memory_start (const char *eeprom_file, bool can_ask);  // main thread, before the core starts
void tool_memory_poll (void);               // core thread, from the realtime hook
void tool_memory_now (tool_info_t *info);   // core thread
bool tool_memory_blocks (bool jog);         // core thread: this move must be refused
void tool_memory_restore (void);            // any thread: the tool of the last run is still there
void tool_memory_forget (void);             // any thread: it is not

#endif
