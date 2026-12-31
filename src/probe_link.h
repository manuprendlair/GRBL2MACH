/*
  probe_link.h - what the probing page of the window needs from the core

  Part of GRBL2MACH. GPL-3.0-or-later.

  The window asks for a cycle, the core thread runs its macro (macros/probing) as if a sender had
  sent it and publishes how it went. The window never makes the core wait.
*/

#ifndef probe_link_h
#define probe_link_h

#include <stdbool.h>

#include "tool_memory.h"

// How the last cycle ended: the values above 0 come from the macros
enum {
    Probe_NotRun = 0, Probe_Done = 1, Probe_NoX = 11, Probe_NoY = 12, Probe_NoZ = 13, Probe_Obstacle = 20,
    Probe_Stopped = 100, Probe_MacroError, Probe_MacroMissing, Probe_NotReady, Probe_NotTested, Probe_Touching, Probe_SpindleOn,
    Probe_StillDown, Probe_ToolUnknown, Probe_NoTool
};

typedef enum { Cycle_Edge, Cycle_Center, Cycle_Length, Cycle_Angle, Cycle_Tool } probe_kind_t;  // P611, P614, P616, P617.macro, macros/atc/P602.macro

typedef struct {
    probe_kind_t kind;
    int side_x, side_y;             // -1 left/front, 1 right/back, 0: not probed; length: 1 for its axis
                                    // angle: the side of the edge, X or Y
    bool inside;                    // pocket: the probe is already down
    bool top;                       // touch the top, after the sides
    bool hand_test;                 // refuse unless the probe was touched by hand
    float size[2];                  // centre: size in X and Y, about; length: the first one; angle: distance between the touches
    int passes;
    bool round;
    bool apart;                     // round, but the diameter seen in X and the one in Y are not averaged
    float down, clearance, corner, search, inset, top_search;
    float ball_x, ball_y, z_travel;
    float feed, slow_feed, back_off;
    int pockets;                    // tools 1 to this one belong to the rack: never the probe
    int tool;                       // Cycle_Tool: number it gets; only this one and safe_z are used
    float safe_z;                   // height P602.macro travels at
} probe_cycle_t;

// After a cycle that did not end, the probe is still beside or in the workpiece: every move but up is refused
typedef enum {
    Probe_Clear = 0,
    Probe_Down,                     // until it is back at the height it started from
    Probe_DownAsk                   // that height proves nothing (pocket, link lost): until probe_link_clear() or homing
} probe_down_t;

typedef struct {
    probe_down_t down;
    bool touching;                  // the 3D probe touches now
    bool tested;                    // touched and released by hand, or by a good cycle, not long ago
    bool running;                   // a cycle asked by the window
    unsigned cycles;                // changes when a cycle ends or is refused
    int result, error;              // of the last one; error: grblHAL code for Probe_MacroError
    bool has[3];                    // axes measured, machine coordinates
    float at[3];
    float size[2];                  // centre: size in X and Y (round: the diameter); length: the first one
                                    // angle: degrees, positive counterclockwise, then how far the edge is out in mm
    bool zero_z;                    // its Z can be the work zero: with a tool changer, only when the length of the probe was known
    tool_info_t tool;
    unsigned zeros;                 // changes when a work zero has been set
    int wcs;                        // work system in use: 0 = G54 ... 8 = G59.3
} probe_state_info_t;

void probe_link_init (void);        // core thread, from driver_init
void probe_link_poll (void);        // core thread, from the realtime hook
bool probe_link_get (probe_state_info_t *info);         // any thread; false: the core is not running yet
void probe_link_start (const probe_cycle_t *cycle);     // window thread
void probe_link_stop (void);                            // window thread: stops the machine and the cycle
void probe_link_clear (void);                           // window thread: the user says that the probe is clear
void probe_link_set_zero (void);                        // window thread: work zero on the last result

#endif
