/*
  probe_link.c - what the probing page of the window needs from the core

  Part of GRBL2MACH. GPL-3.0-or-later.
*/

#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "grbl/hal.h"
#include "grbl/settings.h"
#include "grbl/state_machine.h"
#include "grbl/spindle_control.h"
#include "grbl/ngc_params.h"

#include "slicer.h"
#include "probe_link.h"

#define PARAM_IN        1750        // see macros/probing/P611.macro
#define PARAM_RESULT    1770
#define PERIOD_MS       50
#define START_MS        1500        // a macro not started by then is missing
#define REFUSED_MS      1000
#define HEIGHT_TOL      0.02f       // mm
#define TEST_VALID_MS   (10 * 60 * 1000)

static probe_state_info_t shared;
static atomic_uint serial;          // odd while shared is being written, 0 before the first copy

static probe_cycle_t asked;         // written by the window while start_asked is false
static atomic_bool start_asked, stop_asked, zero_asked, clear_asked;

// Core thread only
static probe_state_info_t now;
static bool opened;                 // the macro of the cycle has been seen running
static bool stopped;                // Stop button, or a reset during the cycle
static bool ended;                  // its last status message came
static uint32_t started_at, tested_at;
static float tool_z, g92[3];        // offsets in use when the result was measured
static float start_z;               // machine height the cycle started from
static bool start_inside;           // in a pocket
static probe_kind_t kind;           // cycle running, or the last one
static bool line_refused;           // see follow_down
static uint32_t refused_at;
static int pockets;                 // of the tool changer
static bool numbering;              // tool: M61 sent, the macro is next

static home_machine_ptr home_machine;
static on_report_handlers_init_ptr on_report_handlers_init;
static status_message_ptr status_message;

// A macro ends with a status message ("ok" or "error:n"). The sender did not send anything: one
// more "ok" would shift its count of the lines acknowledged. Kept here for the window instead.
static status_code_t catch_status (status_code_t status)
{
    if(line_refused)
        refused_at = hal.get_elapsed_ticks();

    if(!now.running || !opened || ended || hal.stream.file)
        return status_message(status);

    ended = true;
    if(status != Status_OK && status != Status_Handled)
        now.error = (int)status;

    return status;
}

static void report_handlers_init (void)
{
    if(on_report_handlers_init)
        on_report_handlers_init();

    status_message = grbl.report.status_message;
    grbl.report.status_message = catch_status;
}

// The probe left down by a cycle that did not end: a move in X or Y, or down, would break its stylus.
// The controller stops on a contact, but only once the probe has hit something.

static void refused (void)
{
    report_message(now.down == Probe_Down ? "the probe is still down, only a move up in Z is allowed"
                                          : "the probe is still down, raise it in Z then click The probe is clear in GRBL2MACH", Message_Warning);
}

// Called by the parser before it runs a line that moves an axis or a jog
static status_code_t check_move (parser_block_t *block, const float *position, bool jog)
{
    if(tool_memory_blocks(jog)) {
        report_message("which tool is in the spindle? Answer in the GRBL2MACH window (Probing, Tool) first", Message_Warning);
        line_refused = true;
        refused_at = hal.get_elapsed_ticks();
        return Status_TravelExceeded;
    }
    if(now.down == Probe_Clear)
        return Status_OK;

    const float *target = block->values.xyz;
    bool straight = (block->modal.motion == MotionMode_Seek || block->modal.motion == MotionMode_Linear) &&
                     block->non_modal_command != NonModal_GoHome_0 && block->non_modal_command != NonModal_GoHome_1;
    bool up_only = target[Z_AXIS] >= position[Z_AXIS] - 0.001f;

    for(int i = 0; i < N_AXIS; i++)
        if(i != Z_AXIS && fabsf(target[i] - position[i]) > 0.001f)
            up_only = false;

    // Up, or the lines before this one, which run first, have raised it
    if(straight && (up_only || (now.down == Probe_Down && fminf(position[Z_AXIS], target[Z_AXIS]) >= start_z - HEIGHT_TOL)))
        return Status_OK;

    refused();
    line_refused = true;
    refused_at = hal.get_elapsed_ticks();

    return Status_TravelExceeded;
}

static void set_down (probe_down_t down, const char *why)
{
    if(now.down != down)
        printf("[probe] %s\n", why);
    now.down = down;
}

// Homing raises the probe when Z comes first, alone
static bool home_with_probe (axes_signals_t cycle, axes_signals_t auto_square)
{
    if(now.down != Probe_Clear && cycle.mask != bit(Z_AXIS)) {
        refused();
        return false;
    }

    bool ok = home_machine(cycle, auto_square);
    if(ok && now.down != Probe_Clear)
        set_down(Probe_Clear, "the probe is clear: Z homed");

    return ok;
}

static void follow_down (bool known)
{
    // After an error the core refuses every line until a $ command or an empty line. Right for a
    // program, but the user must be able to raise the probe from the console: a second without any
    // line and the error is forgotten. A program being sent never leaves such a gap.
    if(line_refused && hal.get_elapsed_ticks() - refused_at > REFUSED_MS) {
        line_refused = false;
        if(gc_state.last_error == Status_TravelExceeded)
            gc_state.last_error = Status_OK;
    }
    if(atomic_exchange(&clear_asked, false) && now.down != Probe_Clear)
        set_down(Probe_Clear, "the probe is clear: said by the user");
    if(now.down != Probe_Down)
        return;
    if(!known)
        set_down(Probe_DownAsk, "the probe is still down and the machine position was lost");
    else if(state_get() == STATE_IDLE && (float)sys.position[Z_AXIS] / settings.axis[Z_AXIS].steps_per_mm >= start_z - HEIGHT_TOL)
        set_down(Probe_Clear, "the probe is clear: back at its start height");
}

// Before any macro runs: the file streams put their own handler on top of this one
void probe_link_init (void)
{
    on_report_handlers_init = grbl.on_report_handlers_init;
    grbl.on_report_handlers_init = report_handlers_init;
    grbl.on_gcode_motion = check_move;
    home_machine = grbl.home_machine;       // (limits_init has run)
    grbl.home_machine = home_with_probe;
    if(grbl.report.status_message) {
        status_message = grbl.report.status_message;
        grbl.report.status_message = catch_status;
    }
}

static const char *result_text (int result)
{
    switch(result) {
        case Probe_Done: return "done";
        case Probe_NoX: return "nothing touched in X";
        case Probe_NoY: return "nothing touched in Y";
        case Probe_NoZ: return "nothing touched in Z";
        case Probe_Obstacle: return "something touched on the way";
        case Probe_Stopped: return "stopped";
        case Probe_MacroError: return "error in the macro";
        case Probe_MacroMissing: return "macro missing in the SD folder";
        case Probe_NotReady: return "refused, the machine is not homed and at rest";
        case Probe_NotTested: return "refused, the probe was not tested by hand";
        case Probe_Touching: return "refused, the probe is touching";
        case Probe_SpindleOn: return "refused, the spindle is on";
        case Probe_StillDown: return "refused, the probe is still down";
        case Probe_ToolUnknown: return "refused, the tool in the spindle is not known";
        case Probe_NoTool: return "the tool length sensor touched nothing";
    }

    return "unknown result";
}

static void finish (int result)
{
    now.running = false;
    now.result = result;
    now.cycles++;
    if(result < Probe_NotReady && kind != Cycle_Tool)
        now.tested = result == Probe_Done;      // a good cycle proves that the probe works
    if(now.tested && kind != Cycle_Tool)
        tested_at = hal.get_elapsed_ticks();
    if(result == Probe_Done) {
        // With the number of a tool of the rack, the length is the one of that tool
        now.zero_z = !hal.driver_cap.atc || (now.tool.measured && now.tool.tool > pockets);
        tool_z = gc_state.modal.tool_length_offset[Z_AXIS];
        for(int i = 0; i < 3; i++)
            g92[i] = gc_state.g92_offset.coord.values[i];
    }
    printf("[probe] cycle: %s", result_text(result));
    if(result == Probe_MacroError)
        printf(" %d", now.error);
    for(int i = 0; i < 3; i++)
        if(result == Probe_Done && now.has[i])
            printf(" %c%.3f", 'X' + i, now.at[i]);
    if(result == Probe_Done && kind == Cycle_Tool)
        printf(" T%d length %.3f", now.tool.tool, now.tool.length);
    else if(result == Probe_Done && kind == Cycle_Angle)
        printf(" angle %.3f, %.3f out", now.size[0], now.size[1]);
    else if(result == Probe_Done && now.size[1] > 0.0f)
        printf(" size %.3f x %.3f", now.size[0], now.size[1]);
    else if(result == Probe_Done && now.size[0] > 0.0f)
        printf(" length %.3f", now.size[0]);
    printf("\n");
    // (the tool is measured at a height of its own, where P602.macro also ends)
    if(opened && (result == Probe_Stopped || result == Probe_MacroError) &&
        (kind != Cycle_Tool || (float)sys.position[Z_AXIS] / settings.axis[Z_AXIS].steps_per_mm < start_z - HEIGHT_TOL))
        set_down(start_inside ? Probe_DownAsk : Probe_Down, "the probe is still down: only moves up are allowed");
}

static void start (const sink_inputs_t *in, bool known)
{
    const probe_cycle_t c = asked;
    const bool center = c.kind == Cycle_Center, edge = c.kind == Cycle_Edge, tool = c.kind == Cycle_Tool;
    char line[20];

    kind = c.kind;
    pockets = c.pockets;
    now.result = Probe_NotRun;
    now.error = 0;
    now.has[0] = center || (edge && c.side_x != 0);
    now.has[1] = center || (edge && c.side_y != 0);
    now.has[2] = edge && c.top;
    now.size[0] = now.size[1] = 0.0f;
    opened = false;

    if(state_get() != STATE_IDLE || (sys.homed.mask & 0x07) != 0x07 || !known || hal.stream.file)
        finish(Probe_NotReady);
    else if(now.down != Probe_Clear)
        finish(Probe_StillDown);
    else if(now.tool.asked && !tool)
        finish(Probe_ToolUnknown);
    else if(spindle_is_on())
        finish(Probe_SpindleOn);
    else if(in->main_probe)
        finish(Probe_Touching);
    else if(c.hand_test && !now.tested)
        finish(Probe_NotTested);
    else if(tool) {
        // The number first: P602.macro keeps the one it finds
        gc_state.last_error = Status_OK;
        stopped = ended = start_inside = false;
        start_z = c.safe_z;
        started_at = hal.get_elapsed_ticks();
        numbering = true;
        snprintf(line, sizeof(line), "M61Q%d", c.tool);
        if((now.running = grbl.enqueue_gcode(line)))
            printf("[probe] cycle started: length of T%d\n", c.tool);
        else
            finish(Probe_NotReady);
    }
    else {
        const float v[] = {
            (float)c.side_x, (float)c.side_y, c.inside ? 1.0f : 0.0f, c.down, c.clearance, c.corner, c.search, c.top ? 1.0f : 0.0f,
            c.inset, c.top_search, c.ball_x, c.ball_y, c.z_travel, c.feed, c.slow_feed, c.back_off,
            c.size[0], c.size[1], (float)c.passes, c.round ? (c.apart ? 2.0f : 1.0f) : 0.0f
        };
        for(unsigned i = 0; i < sizeof(v) / sizeof(v[0]); i++)
            ngc_param_set((ngc_param_id_t)(PARAM_IN + i), v[i]);
        for(int i = 0; i < 6; i++)
            ngc_param_set((ngc_param_id_t)(PARAM_RESULT + i), 0.0f);
        // An old error of the sender would make the macro fail at its first line
        gc_state.last_error = Status_OK;
        strcpy(line, center ? "G65 P614" : edge ? "G65 P611" : c.kind == Cycle_Angle ? "G65 P617" : "G65 P616");
        opened = stopped = ended = false;
        start_inside = c.inside;
        start_z = (float)sys.position[Z_AXIS] / settings.axis[Z_AXIS].steps_per_mm;
        started_at = hal.get_elapsed_ticks();
        now.running = grbl.enqueue_gcode(line);
        if(now.running && center)
            printf("[probe] cycle started: centre, %s%s, about %.3f x %.3f, %d passes\n", c.round ? "round" : "rectangle", c.inside ? ", inside" : "",
                    c.size[0], c.size[1], c.passes);
        else if(now.running && c.kind == Cycle_Angle)
            printf("[probe] cycle started: angle, side X%d Y%d, touches %.3f apart\n", c.side_x, c.side_y, c.size[0]);
        else if(now.running && !edge)
            printf("[probe] cycle started: length in %c%s, about %.3f\n", c.side_x ? 'X' : 'Y', c.inside ? ", inside" : "", c.size[0]);
        else if(now.running)
            printf("[probe] cycle started: side X%d Y%d%s%s\n", c.side_x, c.side_y, c.inside ? ", inside" : "", c.top ? ", top" : "");
        else
            finish(Probe_NotReady);
    }
}

static void follow (void)
{
    sys_state_t state = state_get();
    float v = 0.0f;

    if(hal.stream.file) {
        opened = true;
        return;
    }
    if(numbering) {
        // Refused as long as M61 has not run
        if(stopped || state != STATE_IDLE || hal.get_elapsed_ticks() - started_at > START_MS) {
            numbering = false;
            finish(stopped ? Probe_Stopped : Probe_NotReady);
        } else if(now.tool.tool == asked.tool && grbl.enqueue_gcode("G65 P602")) {
            numbering = false;
            started_at = hal.get_elapsed_ticks();
        }
        return;
    }
    if(!opened) {
        if(hal.get_elapsed_ticks() - started_at > START_MS)
            finish(Probe_MacroMissing);
        return;
    }
    if(!ended && !(state == STATE_IDLE || (state & (STATE_ALARM|STATE_ESTOP))))
        return;

    ngc_param_get(PARAM_RESULT, &v);
    if(now.error) {
        gc_state.last_error = Status_OK;
        finish(Probe_MacroError);
    } else if(kind == Cycle_Tool)
        finish(stopped ? Probe_Stopped : state & STATE_ALARM ? Probe_NoTool : ended && now.tool.measured ? Probe_Done : Probe_Stopped);
    else if(stopped || !ended || v < 1.0f)
        finish(Probe_Stopped);
    else {
        for(int i = 0; i < 3; i++)
            if(now.has[i])
                ngc_param_get((ngc_param_id_t)(PARAM_RESULT + 1 + i), &now.at[i]);
        for(int i = 0; i < 2; i++)
            ngc_param_get((ngc_param_id_t)(PARAM_RESULT + 4 + i), &now.size[i]);
        finish((int)(v + 0.5f));
    }
}

// The work zero is put where the probe touched, whatever moved or was mounted since: machine
// position less the offsets that were in use then (WPos = MPos - work system - G92 - tool length).
static void set_zero (void)
{
    char line[100];
    float unit = gc_state.modal.units_imperial ? 1.0f / 25.4f : 1.0f;
    int n = snprintf(line, sizeof(line), "G10 L2 P0");

    if(now.result != Probe_Done || now.running || !(now.has[0] || now.has[1] || (now.has[2] && now.zero_z)))
        return;
    for(int i = 0; i < 3; i++)
        if(now.has[i] && (i != Z_AXIS || now.zero_z))
            n += snprintf(line + n, sizeof(line) - (size_t)n, "%c%.5f", 'X' + i, (now.at[i] - g92[i] - (i == Z_AXIS ? tool_z : 0.0f)) * unit);
    gc_state.last_error = Status_OK;
    if(grbl.enqueue_gcode(line)) {
        now.zeros++;
        printf("[probe] work zero: %s\n", line);
    }
}

// Touched, then released, with the machine at rest: a probe unplugged or stuck never passes
static void hand_test (const sink_inputs_t *in, bool known)
{
    static bool pressed;
    static int32_t tool = -1;
    sys_state_t state = state_get();
    int32_t current = gc_state.tool ? (int32_t)gc_state.tool->tool_id : 0;

    now.touching = known && in->main_probe;
    if(!known || (state & (STATE_ALARM|STATE_ESTOP)) || current != tool ||
        (!now.running && hal.get_elapsed_ticks() - tested_at > TEST_VALID_MS))
        now.tested = false;
    tool = current;
    if(state != STATE_IDLE || !known || now.running)
        pressed = false;
    else if(in->main_probe)
        pressed = true;
    else if(pressed) {
        pressed = false;
        now.tested = true;
        tested_at = hal.get_elapsed_ticks();
    }
}

void probe_link_poll (void)
{
    static uint32_t last;
    static unsigned cycles, zeros;
    static bool touching, tested;
    static probe_down_t down;
    sink_inputs_t in = {0};
    bool known = slicer_get_inputs(&in);
    uint32_t ticks = hal.get_elapsed_ticks();

    tool_memory_poll();
    tool_memory_now(&now.tool);
    hand_test(&in, known);

    if(atomic_load(&start_asked)) {
        if(!now.running)
            start(&in, known);
        atomic_store(&start_asked, false);
    }
    if(atomic_exchange(&stop_asked, false)) {
        stopped = true;
        // Between two moves of the macro the machine is at rest: a controlled stop would let it go on
        if(state_get() == STATE_IDLE) {
            if(now.running)
                system_set_exec_state_flag(EXEC_RESET);
        } else
            slicer_safe_stop_request();
    }
    if(now.running)
        follow();
    follow_down(known);
    if(atomic_load(&zero_asked) && (now.running || state_get() == STATE_IDLE || (state_get() & (STATE_ALARM|STATE_ESTOP)))) {
        atomic_store(&zero_asked, false);
        if(state_get() == STATE_IDLE)
            set_zero();
    }

    if(atomic_load(&serial) && ticks - last < PERIOD_MS && cycles == now.cycles && zeros == now.zeros &&
        touching == now.touching && tested == now.tested && down == now.down)
        return;
    last = ticks;
    cycles = now.cycles;
    zeros = now.zeros;
    touching = now.touching;
    tested = now.tested;
    down = now.down;
    now.wcs = (int)gc_state.modal.g5x_offset.id;

    atomic_fetch_add(&serial, 1);
    atomic_thread_fence(memory_order_seq_cst);
    shared = now;
    atomic_thread_fence(memory_order_seq_cst);
    atomic_fetch_add(&serial, 1);
}

bool probe_link_get (probe_state_info_t *info)
{
    unsigned before, after;

    for(int tries = 0; tries < 100; tries++) {
        before = atomic_load(&serial);
        if(!before)
            return false;
        atomic_thread_fence(memory_order_seq_cst);
        *info = shared;
        atomic_thread_fence(memory_order_seq_cst);
        after = atomic_load(&serial);
        if(before == after && !(before & 1))
            return true;
    }

    return false;
}

void probe_link_start (const probe_cycle_t *cycle)
{
    if(atomic_load(&start_asked))
        return;
    asked = *cycle;
    atomic_store(&start_asked, true);
}

void probe_link_stop (void)
{
    atomic_store(&stop_asked, true);
}

void probe_link_clear (void)
{
    atomic_store(&clear_asked, true);
}

void probe_link_set_zero (void)
{
    atomic_store(&zero_asked, true);
}
