/*
  gui_probing.c - probing page of the GRBL2MACH window (Windows)

  Part of GRBL2MACH. GPL-3.0-or-later.

  Pictures choose what to probe, on the right are the settings of that cycle and its result. The
  cycles are macros (macros/probing), copied to the SD folder and run by the core thread
  (probe_link.c). Nothing changes the work zero but the button under the result.
  The page follows the probing tab of ioSender (Terje Io) in its layout.
*/

#ifndef _WIN32_WINNT
#define _WIN32_WINNT 0x0A00
#endif
#include <windows.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "gui_page.h"
#include "gui_atc.h"
#include "atc_config.h"
#include "atc_link.h"
#include "probe_link.h"

#define SETTINGS_FILE   "P610.macro"
#define TRAVEL_MARGIN   0.2

enum { Cat_Edges, Cat_Centers, Cat_Dims, Cat_Angle, Cat_Tool, Cat_Setup, Cats };
enum { F_Diameter, F_SizeX, F_SizeY, F_Length, F_Width, F_Spread, F_Down, F_Clearance, F_Corner, F_Search, F_Inset, F_Passes, F_Ball, F_Feed, F_Slow, F_BackOff, F_Fields };
enum { ID_FIELD = ID_PAGE_PROBING, ID_CATEGORY = ID_PAGE_PROBING + 20, ID_OUTSIDE = ID_PAGE_PROBING + 30, ID_INSIDE,
       ID_TOP, ID_HAND_TEST, ID_START, ID_STOP, ID_ZERO, ID_CLEAR, ID_PICTURE = ID_PAGE_PROBING + 40,    // + 0..8
       ID_ALONG_X = ID_PAGE_PROBING + 50, ID_ALONG_Y, ID_TOUCH_1, ID_TOUCH_2, ID_TOOL_HAND, ID_TOOL_AGAIN, ID_TOOL_YES, ID_TOOL_FORGET };

typedef struct {
    const char *setting, *label, *unit;
    double min, max, preset;    // preset: missing in the file of an older version
} field_t;

static const field_t fields[F_Fields] = {
    [F_Diameter]  = { "_probe_diameter", "Diameter, about", "mm", 2, 500, 30 },
    [F_SizeX]     = { "_probe_size_x", "X size, about", "mm", 2, 1000, 60 },
    [F_SizeY]     = { "_probe_size_y", "Y size, about", "mm", 2, 1000, 40 },
    [F_Length]    = { "_probe_length", "Length, about", "mm", 2, 1000, 60 },
    [F_Width]     = { "_probe_width", "Width, about", "mm", 2, 1000, 20 },
    [F_Spread]    = { "_probe_spread", "Distance between touches", "mm", 5, 1000, 50 },
    [F_Passes]    = { "_probe_passes", "Passes", "", 1, 5, 2 },
    [F_Down]      = { "_probe_down", "Down from the start height", "mm", 0.5, 100, 10 },
    [F_Clearance] = { "_probe_clearance", "Clearance from the edge", "mm", 1, 50, 5 },
    [F_Corner]    = { "_probe_corner", "Distance from the corner", "mm", 1, 200, 10 },
    [F_Search]    = { "_probe_search", "Search distance", "mm", 1, 200, 15 },
    [F_Inset]     = { "_probe_inset", "", "mm", 0.5, 100, 5 },
    [F_Ball]      = { "_probe_ball", "Ball diameter", "mm", 0.1, 20, 2 },
    [F_Feed]      = { "_probe_feed", "Search", "mm/min", 10, 2000, 300 },
    [F_Slow]      = { "_probe_slow_feed", "Second touch", "mm/min", 5, 500, 50 },
    [F_BackOff]   = { "_probe_back_off", "Back off between touches", "mm", 0.2, 10, 2 },
};

typedef struct { int x, y; const char *name; } side_t;      // as on the screen: back at the top
static const side_t sides[9] = {
    { -1, 1, "Back left" }, { 0, 1, "Back" }, { 1, 1, "Back right" },
    { -1, 0, "Left" }, { 0, 0, "Top (Z)" }, { 1, 0, "Right" },
    { -1, -1, "Front left" }, { 0, -1, "Front" }, { 1, -1, "Front right" }
};
#define TOP_ONLY    4
enum { Bore, Boss, Pocket, Block, Centers };
static const char *const center_names[Centers] = { "Bore", "Boss", "Pocket", "Block" };
enum { Outside_Length, Inside_Width, Height_Diff, Dims };
static const char *const dim_names[Dims] = { "Outside length", "Inside width", "Height difference" };
static const char *const category_names[Cats] = { "Edges, corners", "Centers", "Dimensions", "Edge angle", "Tool", "Probe setup" };
static const int angle_sides[] = { 7, 1, 3, 5 };    // front, back, left, right in sides[]
static const char *const angle_names[] = { "Front edge", "Back edge", "Left edge", "Right edge" };
#define ANGLES      4
static const char *const wcs_names[] = { "G54", "G55", "G56", "G57", "G58", "G59", "G59.1", "G59.2", "G59.3" };

// Layout, in pixels at 96 dpi
#define MARGIN      20
#define GAP         8
#define ROW_H       30
#define FIELD_W     78
#define FIELD_H     26
#define UNIT_W      50
#define CLEAR_W     130
#define TITLE_H     24
#define HINT_H      38
#define CHECK_H     24
#define RESULT_ROW  22

static HWND page, edits[F_Fields], categories[Cats], pictures[9], btn_outside, btn_inside, chk_top, chk_hand, btn_start, btn_stop, btn_zero, btn_clear, btn_along[2], btn_touch[2], btn_tool[4];
static int row_of[F_Fields];        // row of each field in its column, -1: not shown
static int category, selected = 6, center = Bore, dim = Outside_Length, angle, along, result_category, page_top, width, height, result_y;
static bool visible, loading, inside, top = true, hand_test = true;
static double ball_x, ball_y, z_travel;     // as calibrated; the ball diameter until then
static bool info_ok, machine_ok;
static probe_state_info_t info;
static atc_machine_t machine;
static unsigned seen_cycles, seen_zeros;
static bool have_touch[2];          // height difference: the surfaces already touched
static double touch_z[2];
static int touch_index;
static bool changer_on;             // tc.macro is in the SD folder
static int pockets;
static bool question_seen;
static bool have_result;            // the result of the core belongs to the picture selected
static char message[240];
static const char TOOL_FIRST[] = "Say first which tool is in the spindle (Tool).";
static const char MEASURE_FIRST[] = "Measure the probe first (Tool): without its length, no Z zero.";
static const char HOME_FIRST[] = "Home the machine first.";    // orange: something to do, not a failure
static enum { Msg_Info, Msg_Good, Msg_Todo, Msg_Bad } message_kind;

static void arrange (void);
static void update_controls (void);

static void redraw (void)
{
    if(visible)
        InvalidateRect(page, NULL, FALSE);
}

static void say (int kind, const char *text)
{
    message_kind = kind;
    snprintf(message, sizeof(message), "%s", text);
    redraw();
}

/* --- Settings ----------------------------------------------------------------------------------- */

static bool same_content (const char *a, const char *b)
{
    atc_config_t x, y;
    bool ok = atc_config_load(&x, a), same = false;

    if(ok && atc_config_load(&y, b)) {
        same = x.len == y.len && !memcmp(x.text, y.text, x.len);
        atc_config_free(&y);
    }
    if(ok)
        atc_config_free(&x);

    return same;
}

// The cycles always are those of this version; the settings are never replaced
static bool install_macros (void)
{
    static const char *const names[] = { SETTINGS_FILE, "P611.macro", "P612.macro", "P613.macro", "P614.macro", "P615.macro", "P616.macro", "P617.macro" };
    static const char *const dirs[] = { "macros\\probing", "..\\macros\\probing" };
    char from[MAX_PATH * 2], to[MAX_PATH * 2];

    for(int i = 0; i < (int)(sizeof(names) / sizeof(names[0])); i++) {
        if(!atc_sd_path(to, sizeof(to), names[i]))
            return false;
        bool there = GetFileAttributesA(to) != INVALID_FILE_ATTRIBUTES, found = false;
        if(!i && there)
            continue;
        for(int d = 0; d < 2 && !found; d++) {
            snprintf(from, sizeof(from), "%s%s\\%s", gui_program_dir(), dirs[d], names[i]);
            found = GetFileAttributesA(from) != INVALID_FILE_ATTRIBUTES;
        }
        if(!found)
            return false;
        if(!same_content(from, to) && !CopyFileA(from, to, FALSE))
            return false;
    }

    return true;
}

static void put (int field, double v)
{
    char text[40];

    atc_config_number(text, sizeof(text), v);
    SetWindowTextA(edits[field], text);
}

static bool take (int field, double *v)
{
    return atc_take(edits[field], v) == 1 && *v >= fields[field].min && *v <= fields[field].max;
}

static bool sd_file (char *path, size_t size, const char *name)
{
    return atc_sd_path(path, size, name) && GetFileAttributesA(path) != INVALID_FILE_ATTRIBUTES;
}

static void load_page (void)
{
    atc_config_t cfg, atc;
    char path[MAX_PATH * 2];
    double v;

    changer_on = sd_file(path, sizeof(path), "tc.macro");
    pockets = 0;
    if(changer_on && atc_load_settings(&atc)) {
        if(atc_config_get(&atc, "_atc_pockets", &v))
            pockets = (int)lround(v);
        atc_config_free(&atc);
    }
    if(!install_macros()) {
        say(Msg_Bad, "The probing macros could not be copied to the SD folder.");
        return;
    }
    if(!atc_sd_path(path, sizeof(path), SETTINGS_FILE) || !atc_config_load(&cfg, path)) {
        say(Msg_Bad, "P610.macro cannot be read in the SD folder.");
        return;
    }
    loading = true;
    for(int i = 0; i < F_Fields; i++)
        put(i, atc_config_get(&cfg, fields[i].setting, &v) ? v : fields[i].preset);
    if(atc_config_get(&cfg, "_probe_top", &v))
        top = v != 0;
    if(atc_config_get(&cfg, "_probe_hand_test", &v))
        hand_test = v != 0;
    ball_x = ball_y = z_travel = 0;
    atc_config_get(&cfg, "_probe_ball_x", &ball_x);
    atc_config_get(&cfg, "_probe_ball_y", &ball_y);
    atc_config_get(&cfg, "_probe_z_travel", &z_travel);
    atc_config_free(&cfg);
    loading = false;
}

// Kept as they are typed: a value out of range is not written
static void save_settings (void)
{
    atc_config_t cfg, before;
    char path[MAX_PATH * 2];
    double v;
    bool ok = true;

    if(!atc_sd_path(path, sizeof(path), SETTINGS_FILE) || !atc_config_load(&cfg, path))
        return;
    for(int i = 0; i < F_Fields; i++)
        if(take(i, &v))
            ok = ok && atc_config_set(&cfg, fields[i].setting, v);
    ok = ok && atc_config_set(&cfg, "_probe_top", top) && atc_config_set(&cfg, "_probe_hand_test", hand_test);
    if(ok && atc_config_load(&before, path)) {
        if(before.len != cfg.len || memcmp(before.text, cfg.text, cfg.len))
            ok = atc_config_save(&cfg, path);
        atc_config_free(&before);
    }
    atc_config_free(&cfg);
    if(!ok)
        say(Msg_Bad, "The settings could not be written in the SD folder.");
}

/* --- Actions ------------------------------------------------------------------------------------ */

static bool refuse (int field, const char *text)
{
    say(Msg_Bad, text);
    if(field >= 0 && row_of[field] >= 0) {
        SetFocus(edits[field]);
        SendMessageA(edits[field], EM_SETSEL, 0, -1);
    }

    return false;
}

static bool is_top_only (void)
{
    return category == Cat_Edges && selected == TOP_ONLY;
}

// Two cycles of their own, started by Touch 1 and Touch 2
static bool is_height (void)
{
    return category == Cat_Dims && dim == Height_Diff;
}

static void drop_result (void)
{
    have_result = have_touch[0] = have_touch[1] = false;
}

static bool is_round (void)
{
    return center == Bore || center == Boss;
}

// The probe is put in the hole by hand, at the depth to touch
static bool starts_inside (void)
{
    return category == Cat_Centers ? center == Bore || center == Pocket : category == Cat_Dims ? dim == Inside_Width :
           category == Cat_Edges && inside && !is_top_only();
}

static bool field_used (int field)
{
    if(field >= F_Ball)
        return category == Cat_Setup;
    if(category == Cat_Centers) switch(field) {
        case F_Diameter: return is_round();
        case F_SizeX:
        case F_SizeY: return !is_round();
        case F_Down:
        case F_Clearance: return !starts_inside();
        case F_Search:
        case F_Passes: return true;
        default: return false;
    }
    if(category == Cat_Dims) switch(field) {
        case F_Length:
        case F_Down:
        case F_Clearance: return dim == Outside_Length;
        case F_Width: return dim == Inside_Width;
        case F_Search: return true;
        default: return false;
    }
    if(category == Cat_Angle)
        return field == F_Spread || field == F_Down || field == F_Clearance || field == F_Search;
    if(category != Cat_Edges)
        return false;
    switch(field) {
        case F_Spread:
        case F_Length:
        case F_Width:
        case F_Diameter:
        case F_SizeX:
        case F_SizeY:
        case F_Passes: return false;
        case F_Down:
        case F_Clearance: return !is_top_only() && !inside;
        case F_Corner: return !inside && sides[selected].x && sides[selected].y;
        case F_Inset: return !is_top_only() && !inside && top;
    }

    return true;
}

// Every place the cycle may go to, search included, must be inside the travel
static bool start_cycle (void)
{
    static const side_t no_side = { 0, 0, "" };
    const bool centers = category == Cat_Centers, height_diff = is_height(), length = category == Cat_Dims && !height_diff,
               edge_angle = category == Cat_Angle;
    const side_t *s = edge_angle ? &sides[angle_sides[angle]] : category != Cat_Edges ? &no_side : &sides[selected];
    double v[F_Fields];
    char text[200];
    probe_cycle_t c = { .side_x = s->x, .side_y = s->y, .inside = starts_inside(), .hand_test = hand_test, .pockets = pockets };

    c.kind = centers ? Cycle_Center : length ? Cycle_Length : edge_angle ? Cycle_Angle : Cycle_Edge;
    c.top = height_diff || (category == Cat_Edges && (is_top_only() || (top && !c.inside)));
    if(length) {
        c.side_x = along == 0;
        c.side_y = along == 1;
    }
    for(int i = 0; i < F_Fields; i++)
        if(!take(i, &v[i])) {
            if(field_used(i) || i >= F_Ball) {
                snprintf(text, sizeof(text), "%s: a value from %g to %g %s is needed%s.", i == F_Inset ? "Inside the edge" : fields[i].label,
                         fields[i].min, fields[i].max, fields[i].unit, i >= F_Ball ? " (Probe setup)" : "");
                return refuse(i, text);
            }
            v[i] = fields[i].min;
        }
    if(!atc_link_get(&machine) || !machine.homed) {
        say(Msg_Todo, HOME_FIRST);
        return false;
    }
    if(!machine.idle)
        return refuse(-1, "The machine must be at rest.");

    double r = v[F_Ball] / 2;
    const bool beside = !c.inside && !is_top_only() && !height_diff;     // goes down beside the workpiece
    if(beside && v[F_Search] <= v[F_Clearance] + r)
        return refuse(F_Search, "Search distance: it must be longer than the clearance, or the probe never reaches the edge.");
    const int side[2] = { s->x, s->y };
    for(int a = 0; a < 2 && !is_top_only(); a++) {
        if(!side[a])
            continue;
        double p = machine.pos[a], out = c.inside ? p : p + side[a] * (v[F_Clearance] + r);
        double far_end = c.inside ? p + side[a] * v[F_Search] : out - side[a] * v[F_Search];
        if(fmin(out, far_end) < machine.min[a] + TRAVEL_MARGIN || fmax(out, far_end) > machine.max[a] - TRAVEL_MARGIN) {
            snprintf(text, sizeof(text), "Too close to the end of the travel in %c: reduce the clearance or the search distance.", 'X' + a);
            return refuse(-1, text);
        }
    }
    if(edge_angle) {
        const int a = s->x ? 1 : 0;     // along the edge
        c.size[0] = (float)v[F_Spread];
        if(machine.pos[a] - v[F_Spread] / 2 < machine.min[a] + TRAVEL_MARGIN || machine.pos[a] + v[F_Spread] / 2 > machine.max[a] - TRAVEL_MARGIN) {
            snprintf(text, sizeof(text), "Too close to the end of the travel in %c: reduce the distance between touches.", 'X' + a);
            return refuse(F_Spread, text);
        }
    }
    if(centers || length) {
        const int first = length ? (dim == Outside_Length ? F_Length : F_Width) : is_round() ? F_Diameter : F_SizeX;
        const double size[2] = { v[first], length ? v[first] : is_round() ? v[F_Diameter] : v[F_SizeY] };
        c.round = centers && is_round();
        c.size[0] = (float)size[0];
        c.size[1] = (float)(length ? 0 : size[1]);
        c.passes = (int)lround(v[F_Passes]);
        if(c.inside && fmin(size[0], size[1]) <= 2 * r + 1)
            return refuse(first, "The probe ball does not fit in there.");
        for(int a = 0; a < 2; a++) {
            if(length && a != along)
                continue;
            double reach = size[a] / 2 + (c.inside ? v[F_Search] : v[F_Clearance] + r);
            if(machine.pos[a] - reach < machine.min[a] + TRAVEL_MARGIN || machine.pos[a] + reach > machine.max[a] - TRAVEL_MARGIN) {
                snprintf(text, sizeof(text), "Too close to the end of the travel in %c: reduce the %s.", 'X' + a, c.inside ? "search distance" : "clearance");
                return refuse(-1, text);
            }
        }
    }
    double room = machine.pos[2] - machine.min[2] - TRAVEL_MARGIN;
    if(beside && v[F_Down] > room) {
        snprintf(text, sizeof(text), "Only %.1f mm left below the probe before the end of the travel in Z.", fmax(room, 0));
        return refuse(F_Down, text);
    }
    if(c.top && room < 1)
        return refuse(-1, "No travel left below the probe in Z.");
    if(!install_macros())
        return refuse(-1, "The probing macros could not be copied to the SD folder.");
    save_settings();

    c.down = (float)v[F_Down];
    c.clearance = (float)v[F_Clearance];
    c.corner = (float)v[F_Corner];
    c.search = (float)v[F_Search];
    c.inset = (float)v[F_Inset];
    c.top_search = (float)fmin(v[F_Search], room);
    c.ball_x = (float)(ball_x > 0 ? ball_x : v[F_Ball]);
    c.ball_y = (float)(ball_y > 0 ? ball_y : v[F_Ball]);
    c.z_travel = (float)z_travel;
    c.feed = (float)v[F_Feed];
    c.slow_feed = (float)v[F_Slow];
    c.back_off = (float)v[F_BackOff];
    if(height_diff) {
        have_touch[touch_index] = false;
        have_result = have_touch[!touch_index];
    } else
        drop_result();
    result_category = category;
    say(Msg_Info, "Probing...");
    probe_link_start(&c);

    return true;
}

// Fitted by hand: T99, a number without a pocket. The next M6 then asks to remove it by hand
#define TOOL_BY_HAND    99

// Measured by P602.macro on the tool length sensor
static bool start_tool (int tool)
{
    atc_config_t cfg;
    char path[MAX_PATH * 2];
    double nut_z = 0, safe_z = 0;

    if(!atc_link_get(&machine) || !machine.homed) {
        say(Msg_Todo, HOME_FIRST);
        return false;
    }
    if(!machine.idle)
        return refuse(-1, "The machine must be at rest.");
    if(!sd_file(path, sizeof(path), "P602.macro") || !sd_file(path, sizeof(path), "P600.macro") || !atc_config_load(&cfg, path))
        return refuse(-1, "P600.macro or P602.macro is missing in the SD folder: apply the settings of the ATC tab.");
    atc_config_get(&cfg, "_atc_nut_z", &nut_z);
    atc_config_get(&cfg, "_atc_safe_z", &safe_z);
    atc_config_free(&cfg);
    if(!machine.toolsetter || (machine.sensor[0] == 0 && machine.sensor[1] == 0) || nut_z == 0)
        return refuse(-1, "The tool length sensor is not set: see the ATC tab.");

    probe_cycle_t c = { .kind = Cycle_Tool, .tool = tool, .safe_z = (float)safe_z };
    drop_result();
    result_category = category;
    say(Msg_Info, "Measuring...");
    probe_link_start(&c);

    return true;
}

// The tool to measure again: the one of the last run as long as nobody has said that it is gone
static int same_tool (void)
{
    return info.tool.asked ? info.tool.old_tool : info.tool.tool;
}

static bool z_refused (void)
{
    return have_result && info.has[2] && !info.zero_z && !is_height();
}

static void show_outcome (void)
{
    char text[120];

    switch(info.result) {
        case Probe_Done:
            have_result = true;
            if(is_height()) {
                have_touch[touch_index] = true;
                touch_z[touch_index] = info.at[2];
            }
            if(result_category == Cat_Tool) {
                have_result = false;
                snprintf(text, sizeof(text), "T%d measured, length %.3f mm. The work zero has not changed.", info.tool.tool, info.tool.length);
                say(Msg_Good, text);
            } else if(z_refused()) {
                if(info.tool.measured) {
                    char why[200];
                    snprintf(why, sizeof(why), "No Z zero: T%d, a tool of the rack, is said to be in the spindle. Measure the probe first (Tool), then touch again.", info.tool.tool);
                    say(Msg_Todo, why);
                } else
                    say(Msg_Todo, "No Z zero: the length of the probe is not known. Measure the probe first (Tool), then touch again.");
            } else if(result_category == Cat_Angle)
                say(Msg_Good, fabs(info.size[0]) < 0.005 ? "Done. The edge is straight." :
                              info.size[0] > 0 ? "Done. Seen from above, the workpiece is turned counterclockwise. Straighten it, then measure again." :
                                                 "Done. Seen from above, the workpiece is turned clockwise. Straighten it, then measure again.");
            else
                say(Msg_Good, is_height() && !have_touch[!touch_index] ? (touch_index ? "Surface 2 measured. Now move the probe above surface 1." :
                                                                                    "Surface 1 measured. Now move the probe above surface 2.") :
                          "Done. The work zero has not changed.");
            break;
        case Probe_NoX: say(Msg_Bad, result_category != Cat_Edges && result_category != Cat_Angle ? "Nothing touched in X: check the start point, the size and the search distance." :
                                     "Nothing touched in X: check the start point and the search distance."); break;
        case Probe_NoY: say(Msg_Bad, result_category != Cat_Edges && result_category != Cat_Angle ? "Nothing touched in Y: check the start point, the size and the search distance." :
                                     "Nothing touched in Y: check the start point and the search distance."); break;
        case Probe_NoZ: say(Msg_Bad, "Nothing touched in Z: start closer to the top of the workpiece."); break;
        case Probe_Obstacle: say(Msg_Bad, "The probe touched something on its way: check the start point and the clearance."); break;
        case Probe_Stopped: say(Msg_Bad, "Stopped before the end."); break;
        case Probe_MacroError:
            snprintf(text, sizeof(text), "Error %d in the probing macro.", info.error);
            say(Msg_Bad, text);
            break;
        case Probe_MacroMissing: say(Msg_Bad, "The probing macro did not start."); break;
        case Probe_NotReady: say(Msg_Bad, "The machine must be homed and at rest."); break;
        case Probe_NotTested: say(Msg_Bad, "Touch the probe by hand first."); break;
        case Probe_Touching: say(Msg_Bad, "The probe is touching: free it first."); break;
        case Probe_NoTool: say(Msg_Bad, "The tool length sensor touched nothing: no tool, or too short? Unlock the controller to go on."); break;
        case Probe_ToolUnknown: say(Msg_Bad, "Say first which tool is in the spindle (Tool)."); break;
        case Probe_StillDown: break;    // (shown as long as it lasts)
        case Probe_SpindleOn: say(Msg_Bad, "The spindle is on: stop it first."); break;
    }
    arrange();
}

static void axes_text (char *text, size_t size)
{
    size_t n = 0;

    text[0] = 0;
    for(int i = 0; i < 3 && n + 3 < size; i++)
        if(info.has[i] && (i != 2 || info.zero_z))
            n += (size_t)snprintf(text + n, size - n, "%s%c", n ? " " : "", 'X' + i);
}

void probing_page_command (int id, int code)
{
    if(id >= ID_FIELD && id < ID_FIELD + F_Fields) {
        if(code == EN_KILLFOCUS && !loading)
            save_settings();
        if(code == EN_KILLFOCUS || code == EN_SETFOCUS)
            redraw();
        return;
    }
    if(code != BN_CLICKED)
        return;
    if(info.running && id != ID_STOP)
        return;
    if(id >= ID_CATEGORY && id < ID_CATEGORY + Cats) {
        if(id - ID_CATEGORY != category && id - ID_CATEGORY < Cat_Tool && id - ID_CATEGORY != result_category)
            drop_result();
        category = id - ID_CATEGORY;
        say(Msg_Info, "");
    } else if(id >= ID_PICTURE && id < ID_PICTURE + 9) {
        if(category == Cat_Centers)
            center = id - ID_PICTURE;
        else if(category == Cat_Dims)
            dim = id - ID_PICTURE;
        else if(category == Cat_Angle)
            angle = id - ID_PICTURE;
        else
            selected = id - ID_PICTURE;
        drop_result();
        say(Msg_Info, "");
    } else switch(id) {
        case ID_OUTSIDE:
        case ID_INSIDE:
            inside = id == ID_INSIDE;
            drop_result();
            say(Msg_Info, "");
            break;
        case ID_TOP:
            top = !top;
            drop_result();
            save_settings();
            break;
        case ID_HAND_TEST:
            hand_test = !hand_test;
            save_settings();
            break;
        case ID_ALONG_X:
        case ID_ALONG_Y:
            along = id - ID_ALONG_X;
            drop_result();
            say(Msg_Info, "");
            break;
        case ID_TOUCH_1:
        case ID_TOUCH_2:
            touch_index = id - ID_TOUCH_1;
            start_cycle();
            break;
        case ID_TOOL_HAND: start_tool(TOOL_BY_HAND); break;
        case ID_TOOL_AGAIN: start_tool(same_tool()); break;
        case ID_TOOL_YES: tool_memory_restore(); break;
        case ID_TOOL_FORGET: tool_memory_forget(); break;
        case ID_START: start_cycle(); break;
        case ID_STOP: probe_link_stop(); break;
        case ID_CLEAR: probe_link_clear(); break;
        case ID_ZERO:
            EnableWindow(btn_zero, FALSE);
            probe_link_set_zero();
            return;
    }
    arrange();
}

/* --- Drawings ----------------------------------------------------------------------------------- */

// Drawn four times larger on a 120 x 90 grid, then scaled down: smooth edges with plain GDI
static HDC pic_dc;
static double pic_scale, pic_x, pic_y;

static int px (double v) { return (int)lround(pic_x + v * pic_scale); }
static int py (double v) { return (int)lround(pic_y + v * pic_scale); }

static void pic_begin (HGDIOBJ old[2], COLORREF fill, COLORREF edge, double w)
{
    old[0] = SelectObject(pic_dc, CreateSolidBrush(fill));
    old[1] = SelectObject(pic_dc, w > 0 ? CreatePen(PS_SOLID, (int)lround(w * pic_scale), edge) : (HPEN)GetStockObject(NULL_PEN));
}

static void pic_end (HGDIOBJ old[2])
{
    DeleteObject(SelectObject(pic_dc, old[0]));
    DeleteObject(SelectObject(pic_dc, old[1]));
}

static void pic_box (double x, double y, double w, double h, COLORREF col)
{
    RECT r = { px(x), py(y), px(x + w), py(y + h) };
    HBRUSH br = CreateSolidBrush(col);

    FillRect(pic_dc, &r, br);
    DeleteObject(br);
}

static void pic_circle (double x, double y, double r, COLORREF fill, COLORREF edge, double w)
{
    HGDIOBJ old[2];

    pic_begin(old, fill, edge, w);
    Ellipse(pic_dc, px(x - r), py(y - r), px(x + r), py(y + r));
    pic_end(old);
}

static void pic_arrow (double x1, double y1, double x2, double y2, COLORREF col)
{
    double len = hypot(x2 - x1, y2 - y1), ux = (x2 - x1) / len, uy = (y2 - y1) / len, bx = x2 - ux * 12, by = y2 - uy * 12;
    POINT head[3] = { { px(x2), py(y2) }, { px(bx - uy * 7), py(by + ux * 7) }, { px(bx + uy * 7), py(by - ux * 7) } };
    HGDIOBJ old[2];

    pic_begin(old, col, col, 3);
    MoveToEx(pic_dc, px(x1), py(y1), NULL);
    LineTo(pic_dc, px(bx), py(by));
    pic_end(old);
    pic_begin(old, col, col, 0);
    Polygon(pic_dc, head, 3);
    pic_end(old);
}

static void pic_text (double x, double y, double size, COLORREF col, const char *s)
{
    HFONT f = CreateFontA(-(int)lround(size * pic_scale), 0, 0, 0, FW_SEMIBOLD, 0, 0, 0, DEFAULT_CHARSET, 0, 0, ANTIALIASED_QUALITY, 0, "Segoe UI");
    HGDIOBJ old = SelectObject(pic_dc, f);
    RECT r = { px(x - 20), py(y - 20), px(x + 20), py(y + 20) };

    SetTextColor(pic_dc, col);
    DrawTextA(pic_dc, s, -1, &r, DT_CENTER | DT_VCENTER | DT_SINGLELINE | DT_NOPREFIX);
    DeleteObject(SelectObject(pic_dc, old));
}

// Seen from above, X to the right, Y up. Green dot: where the probe is put before Start.
static void draw_picture (const side_t *s, bool in, bool with_top, COLORREF back)
{
    const palette_t *p = gui_palette();
    const COLORREF stock = p->dark ? RGB(107, 114, 128) : RGB(156, 163, 175), dot = RGB(52, 209, 122), ring = RGB(11, 61, 32), blue = p->accent;
    double ex = 60 + s->x * 12, ey = 45 - s->y * 10;

    if(!s->x && !s->y) {
        pic_box(15, 58, 90, 24, stock);
        pic_arrow(60, 14, 60, 56, blue);
        pic_circle(60, 12, 5, dot, ring, 1);
        pic_text(77, 30, 13, blue, "Z");
        return;
    }
    double x0 = s->x < 0 ? ex : 0, x1 = s->x > 0 ? ex : 120, y0 = s->y > 0 ? ey : 0, y1 = s->y < 0 ? ey : 90;
    pic_box(0, 0, 120, 90, in ? stock : back);
    pic_box(x0, y0, x1 - x0, y1 - y0, in ? back : stock);
    double k = in ? -1 : 1, ax = s->y ? ex - s->x * 28 : 60, ay = s->x ? ey + s->y * 26 : 45;
    if(s->x)
        pic_arrow(ex + k * s->x * 28, ay, ex + k * s->x * 2, ay, blue);
    if(s->y)
        pic_arrow(ax, ey - k * s->y * 28, ax, ey - k * s->y * 2, blue);
    if(in)
        pic_circle(s->x ? ex - s->x * 28 : 60, s->y ? ey + s->y * 26 : 45, 5, dot, ring, 1);
    else {
        if(with_top) {
            double zx = s->x ? ex - s->x * 13 : 60, zy = s->y ? ey + s->y * 13 : 45;
            pic_circle(zx, zy, 7, back, blue, 1.5);
            pic_text(zx, zy - 0.5, 10, blue, "Z");
        }
        pic_circle(ex, s->y ? ey : 45, 5, dot, ring, 1);
    }
}

// From above too: arrows to the four faces
static void draw_center (int kind, COLORREF back)
{
    const palette_t *p = gui_palette();
    const COLORREF stock = p->dark ? RGB(107, 114, 128) : RGB(156, 163, 175), dot = RGB(52, 209, 122), ring = RGB(11, 61, 32), blue = p->accent;
    static const struct { double x, y; } half[Centers] = { { 35, 35 }, { 21, 21 }, { 38, 31 }, { 27, 19 } };
    const double hx = half[kind].x, hy = half[kind].y;
    const bool in = kind == Bore || kind == Pocket;

    if(in)
        pic_box(8, 3, 104, 84, stock);
    if(kind == Bore || kind == Boss)
        pic_circle(60, 45, hx, in ? back : stock, in ? back : stock, 0);
    else
        pic_box(60 - hx, 45 - hy, 2 * hx, 2 * hy, in ? back : stock);
    for(int s = -1; s <= 1; s += 2) {
        double fx = 60 + s * hx, fy = 45 + s * hy;
        pic_arrow(in ? 60 : fx + s * 26, 45, in ? fx - s * 2 : fx + s * 2, 45, blue);
        pic_arrow(60, in ? 45 : fy + s * 22, 60, in ? fy - s * 2 : fy + s * 2, blue);
    }
    pic_circle(60, 45, 5, dot, ring, 1);
}

// On the picture as drawn along X, or turned to go along Y
static bool dim_turned;

static void dim_box (double x, double y, double w, double h, COLORREF col)
{
    if(dim_turned)
        pic_box(60 + (y - 45) * 0.74, 45 - (x + w - 60) * 0.74, h * 0.74, w * 0.74, col);
    else
        pic_box(x, y, w, h, col);
}

static void dim_arrow (double x1, double y1, double x2, double y2, COLORREF col)
{
    if(dim_turned)
        pic_arrow(60 + (y1 - 45) * 0.74, 45 - (x1 - 60) * 0.74, 60 + (y2 - 45) * 0.74, 45 - (x2 - 60) * 0.74, col);
    else
        pic_arrow(x1, y1, x2, y2, col);
}

static void draw_dim (int kind)
{
    const palette_t *p = gui_palette();
    const COLORREF stock = p->dark ? RGB(107, 114, 128) : RGB(156, 163, 175), dot = RGB(52, 209, 122), ring = RGB(11, 61, 32), blue = p->accent, amber = p->warn;
    double dot_y = 48;

    if(kind == Height_Diff) {       // seen from the front
        pic_box(8, 40, 52, 46, stock);
        pic_box(60, 66, 52, 20, stock);
        pic_box(60, 39, 48, 2, amber);
        pic_arrow(100, 53, 100, 40, amber);
        pic_arrow(100, 53, 100, 66, amber);
        pic_arrow(34, 12, 34, 38, blue);
        pic_arrow(78, 12, 78, 64, blue);
        pic_text(20, 20, 13, blue, "1");
        pic_text(92, 20, 13, blue, "2");
        return;
    }
    dim_turned = along == 1;
    if(kind == Outside_Length) {
        dim_box(30, 28, 60, 40, stock);
        dim_box(29, 8, 2, 20, amber);
        dim_box(89, 8, 2, 20, amber);
        dim_arrow(60, 14, 32, 14, amber);
        dim_arrow(60, 14, 88, 14, amber);
        dim_arrow(4, 48, 28, 48, blue);
        dim_arrow(116, 48, 92, 48, blue);
    } else {
        dot_y = 54;
        dim_box(5, 24, 24, 60, stock);
        dim_box(91, 24, 24, 60, stock);
        dim_arrow(60, 12, 30, 12, amber);
        dim_arrow(60, 12, 90, 12, amber);
        dim_arrow(60, 54, 31, 54, blue);
        dim_arrow(60, 54, 89, 54, blue);
    }
    if(dim_turned)
        pic_circle(60 + (dot_y - 45) * 0.74, 45, 5, dot, ring, 1);
    else
        pic_circle(60, dot_y, 5, dot, ring, 1);
}

// From above: a tilted edge, two touches on it, the green dot halfway
static void draw_angle (int kind, COLORREF back)
{
    const palette_t *p = gui_palette();
    const COLORREF stock = p->dark ? RGB(107, 114, 128) : RGB(156, 163, 175), dot = RGB(52, 209, 122), ring = RGB(11, 61, 32), blue = p->accent, amber = p->warn;
    const side_t *s = &sides[angle_sides[kind]];
    // u along the edge, v outwards: on the screen
    const double vx = s->x, vy = -s->y, ux = s->x ? 0 : 1, uy = s->x ? 1 : 0, half = s->x ? 45 : 60, tilt = 0.12;
#define AT(u, v)    60 + (u) * ux + (v) * vx, 45 + (u) * uy + (v) * vy
    const double c[4][2] = { { AT(-half, -half * tilt) }, { AT(half, half * tilt) }, { AT(half, -60) }, { AT(-half, -60) } };
    POINT poly[4];
    HGDIOBJ old[2];

    pic_box(0, 0, 120, 90, back);
    for(int i = 0; i < 4; i++)
        poly[i] = (POINT){ px(fmin(fmax(c[i][0], 0), 120)), py(fmin(fmax(c[i][1], 0), 90)) };
    pic_begin(old, stock, stock, 0);
    Polygon(pic_dc, poly, 4);
    pic_end(old);
    pic_begin(old, amber, amber, 1.5);      // where a straight edge would be
    MoveToEx(pic_dc, px(60 - half * ux), py(45 - half * uy), NULL);
    LineTo(pic_dc, px(60 + half * ux), py(45 + half * uy));
    pic_end(old);
    for(int i = -1; i <= 1; i += 2) {
        double u = i * half * 0.62, edge = u * tilt;
        pic_arrow(AT(u, edge + 28), AT(u, edge + 2), blue);
    }
    pic_circle(60, 45, 5, dot, ring, 1);
#undef AT
}

static void draw_picture_button (const DRAWITEMSTRUCT *di, int index)
{
    const palette_t *p = gui_palette();
    RECT r = di->rcItem;
    int w = r.right - r.left, h = r.bottom - r.top, pad = gui_px(6), label = gui_px(20), over = 4;
    int iw = w - 2 * pad, ih = h - 2 * pad - label;
    const bool centers = category == Cat_Centers, dims = category == Cat_Dims, angles = category == Cat_Angle;
    bool on = index == (centers ? center : dims ? dim : angles ? angle : selected), focus = (di->itemState & ODS_FOCUS) && !(di->itemState & ODS_NOFOCUSRECT);
    COLORREF back = on ? (p->dark ? RGB(38, 53, 80) : RGB(219, 234, 254)) : di->itemState & ODS_SELECTED ? p->surface_down : p->surface;

    gui_fill(di->hDC, r.left, r.top, w, h, on || focus ? p->accent : p->line);
    int edge = on ? gui_px(2) : 1;
    gui_fill(di->hDC, r.left + edge, r.top + edge, w - 2 * edge, h - 2 * edge, back);
    if(iw < 10 || ih < 10)
        return;

    HDC dc = CreateCompatibleDC(di->hDC);
    HBITMAP bmp = CreateCompatibleBitmap(di->hDC, iw * over, ih * over);
    HGDIOBJ old = SelectObject(dc, bmp);
    gui_fill(dc, 0, 0, iw * over, ih * over, back);
    SetBkMode(dc, TRANSPARENT);
    pic_dc = dc;
    pic_scale = fmin(iw * over / 120.0, ih * over / 90.0);
    pic_x = (iw * over - 120 * pic_scale) / 2;
    pic_y = (ih * over - 90 * pic_scale) / 2;
    if(centers)
        draw_center(index, back);
    else if(dims)
        draw_dim(index);
    else if(angles)
        draw_angle(index % ANGLES, back);
    else
        draw_picture(&sides[index], inside && index != TOP_ONLY, top, back);
    SetStretchBltMode(di->hDC, HALFTONE);
    SetBrushOrgEx(di->hDC, 0, 0, NULL);
    StretchBlt(di->hDC, r.left + pad, r.top + pad, iw, ih, dc, 0, 0, iw * over, ih * over, SRCCOPY);
    SelectObject(dc, old);
    DeleteObject(bmp);
    DeleteDC(dc);
    SetBkMode(di->hDC, TRANSPARENT);
    gui_text(di->hDC, false, p->text, centers ? center_names[index % Centers] : dims ? dim_names[index % Dims] : angles ? angle_names[index % ANGLES] : sides[index].name, r.left, r.bottom - pad - label + gui_px(2), w, label, DT_CENTER);
}

static void draw_check (const DRAWITEMSTRUCT *di, bool on, const char *text)
{
    const palette_t *p = gui_palette();
    RECT r = di->rcItem;
    int size = gui_px(16), y = (r.bottom - size) / 2;
    bool focus = (di->itemState & ODS_FOCUS) && !(di->itemState & ODS_NOFOCUSRECT);

    gui_fill(di->hDC, 0, 0, r.right, r.bottom, p->bg);
    gui_fill(di->hDC, 0, y, size, size, on || focus ? p->accent : p->muted);
    if(!on)
        gui_fill(di->hDC, 1, y + 1, size - 2, size - 2, p->surface);
    else {
        HPEN pen = CreatePen(PS_SOLID, gui_px(2), RGB(255, 255, 255));
        HGDIOBJ old = SelectObject(di->hDC, pen);
        MoveToEx(di->hDC, gui_px(4), y + gui_px(8), NULL);
        LineTo(di->hDC, gui_px(7), y + gui_px(11));
        LineTo(di->hDC, gui_px(12), y + gui_px(5));
        SelectObject(di->hDC, old);
        DeleteObject(pen);
    }
    SetBkMode(di->hDC, TRANSPARENT);
    gui_text(di->hDC, false, p->text, text, size + gui_px(8), 0, r.right - size - gui_px(8), r.bottom, 0);
}

bool probing_page_draw (const DRAWITEMSTRUCT *di)
{
    int id = (int)di->CtlID;

    if(id >= ID_PICTURE && id < ID_PICTURE + 9)
        draw_picture_button(di, id - ID_PICTURE);
    else if(id == ID_TOP)
        draw_check(di, top, "Then touch the top (Z)");
    else if(id == ID_HAND_TEST)
        draw_check(di, hand_test, "Test the probe by hand before a measurement");
    else
        return false;

    return true;
}

bool probing_page_accent (int id)
{
    return id == ID_CATEGORY + category || (id == ID_OUTSIDE && !inside) || (id == ID_INSIDE && inside) ||
           id == ID_ALONG_X + along || (id == ID_START && IsWindowEnabled(btn_start)) ||
           (id == ID_TOOL_YES && IsWindowEnabled(btn_tool[2]));
}

/* --- Page --------------------------------------------------------------------------------------- */

static bool needs_test (void)
{
    return hand_test && !(info_ok && info.tested);
}

static int left_w (void)
{
    int w = (width - gui_px(2 * MARGIN + 24)) / 2;

    return w > gui_px(440) ? gui_px(440) : w;
}

static int right_x (void)
{
    return gui_px(MARGIN) + left_w() + gui_px(24);
}

static int column_y (void)
{
    return page_top + gui_px(42);
}

static int rows_y (void)
{
    return column_y() + gui_px(category < Cat_Tool ? TITLE_H + HINT_H + 4 : TITLE_H + 4);
}

// Tool page, from the top of its columns, in pixels at 96 dpi
#define TOOL_BUTTONS    84
#define TOOL_STEP       100
#define TOOL_TEXT       34          // under each button
#define ASK_BUTTONS     118
#define ASK_H           164

typedef struct { const char *name; double value; const char *unit; } line_t;

static int result_lines (line_t lines[5])
{
    static const char *const axes[2][3] = { { "X", "Y", "Z" }, { "Center X", "Center Y", "" } };
    int n = 0;

    if(is_height()) {
        for(int i = 0; i < 2; i++)
            if(have_touch[i])
                lines[n++] = (line_t){ i ? "Surface 2" : "Surface 1", touch_z[i] };
        if(n == 2)
            lines[n++] = (line_t){ "Difference", fabs(touch_z[0] - touch_z[1]) };
        return n;
    }
    if(category == Cat_Angle) {
        lines[n++] = (line_t){ "Angle", info.size[0], " deg" };
        lines[n++] = (line_t){ "Out by", info.size[1], " mm" };
        return n;
    }
    if(category == Cat_Dims) {
        lines[n++] = (line_t){ dim == Outside_Length ? "Length" : "Width", info.size[0] };
        return n;
    }
    for(int i = 0; i < 3; i++)
        if(info.has[i])
            lines[n++] = (line_t){ axes[category == Cat_Centers][i], info.at[i] };
    if(category == Cat_Centers) {
        lines[n++] = (line_t){ is_round() ? "Diameter" : "X size", info.size[0] };
        if(!is_round())
            lines[n++] = (line_t){ "Y size", info.size[1] };
    }

    return n;
}

// Places the controls of the category and the picture selected
static void arrange (void)
{
    bool edges = category == Cat_Edges, dims = category == Cat_Dims, angles = category == Cat_Angle, cycles = category < Cat_Tool, height_diff = is_height();
    line_t lines[5];
    int show = visible ? SW_SHOW : SW_HIDE, x0 = gui_px(MARGIN), lw = left_w(), rx = right_x(), text_h = gui_px(17), rows = 0;

    int step = (width - 2 * x0 + gui_px(8)) / Cats;
    if(step > gui_px(136))
        step = gui_px(136);
    for(int i = 0; i < Cats; i++) {
        MoveWindow(categories[i], x0 + i * step, page_top, step - gui_px(8), gui_px(30), TRUE);
        ShowWindow(categories[i], show);
    }
    MoveWindow(btn_outside, x0, column_y(), gui_px(80), gui_px(26), TRUE);
    MoveWindow(btn_inside, x0 + gui_px(88), column_y(), gui_px(80), gui_px(26), TRUE);
    ShowWindow(btn_outside, edges ? show : SW_HIDE);
    ShowWindow(btn_inside, edges ? show : SW_HIDE);
    for(int i = 0; i < 2; i++) {
        MoveWindow(btn_along[i], x0 + i * gui_px(88), column_y(), gui_px(80), gui_px(26), TRUE);
        ShowWindow(btn_along[i], dims && !height_diff ? show : SW_HIDE);
    }
    int cols = edges ? 3 : 2, shown = edges ? 9 : dims ? Dims : angles ? ANGLES : cycles ? Centers : 0;
    int gy = column_y() + (edges || dims ? gui_px(34) : 0), gap = gui_px(GAP), cw = (lw - (cols - 1) * gap) / cols;
    int ch = (height - gui_px(ATC_FOOTER_H + 6) - gy - (cols - 1) * gap) / cols;
    if(ch > cw)
        ch = cw;
    for(int i = 0; i < 9; i++) {
        MoveWindow(pictures[i], x0 + (i % cols) * (cw + gap), gy + (i / cols) * (ch + gap), cw, ch, TRUE);
        ShowWindow(pictures[i], i < shown ? show : SW_HIDE);
        InvalidateRect(pictures[i], NULL, FALSE);
    }

    bool with_check = edges && !inside && !is_top_only();
    int fx = cycles ? rx : x0, check_y = 0, y = rows_y();
    for(int i = 0; i < F_Fields; i++) {
        row_of[i] = -1;
        if(i == F_Inset && with_check) {
            check_y = y + rows * gui_px(ROW_H);
            y += gui_px(CHECK_H + 2);
        }
        if(field_used(i)) {
            row_of[i] = y + rows * gui_px(ROW_H);
            rows++;
            MoveWindow(edits[i], fx + lw - gui_px(FIELD_W + UNIT_W) + gui_px(6), row_of[i] + (gui_px(ROW_H) - text_h) / 2, gui_px(FIELD_W - 12), text_h, TRUE);
        }
        ShowWindow(edits[i], visible && row_of[i] >= 0 ? SW_SHOW : SW_HIDE);
    }
    MoveWindow(chk_top, rx, check_y, lw, gui_px(CHECK_H), TRUE);
    ShowWindow(chk_top, with_check ? show : SW_HIDE);
    int below = y + rows * gui_px(ROW_H);
    MoveWindow(chk_hand, x0, below + gui_px(8), lw, gui_px(CHECK_H), TRUE);
    ShowWindow(chk_hand, category == Cat_Setup ? show : SW_HIDE);
    InvalidateRect(chk_top, NULL, FALSE);
    InvalidateRect(chk_hand, NULL, FALSE);

    for(int i = 0; i < 2; i++) {
        MoveWindow(btn_touch[i], rx + i * gui_px(108), below + gui_px(8), gui_px(100), gui_px(30), TRUE);
        ShowWindow(btn_touch[i], height_diff ? show : SW_HIDE);
    }
    if(height_diff)
        below += gui_px(8 + 30 + 4);
    result_y = below + gui_px(8);
    int measured = result_lines(lines);
    MoveWindow(btn_zero, rx + gui_px(24 + 16), result_y + gui_px(8 + TITLE_H + 4) + measured * gui_px(RESULT_ROW), gui_px(200), gui_px(28), TRUE);
    ShowWindow(btn_zero, cycles && !dims && !angles && have_result ? show : SW_HIDE);

    const bool tool_page = category == Cat_Tool;
    for(int i = 0; i < 4; i++) {
        if(i < 2)
            MoveWindow(btn_tool[i], x0, column_y() + gui_px(TOOL_BUTTONS + i * TOOL_STEP), gui_px(270), gui_px(30), TRUE);
        else
            MoveWindow(btn_tool[i], rx + gui_px(i == 2 ? 16 : 16 + 148), column_y() + gui_px(ASK_BUTTONS), gui_px(i == 2 ? 140 : 180), gui_px(30), TRUE);
        ShowWindow(btn_tool[i], tool_page && (i < 2 ? changer_on : info_ok && info.tool.asked) ? show : SW_HIDE);
    }

    int by = height - gui_px(ATC_FOOTER_H) + gui_px((ATC_FOOTER_H - 30) / 2), bx = x0 + gui_px(tool_page ? -108 : hand_test ? 186 : 0);
    MoveWindow(btn_start, bx, by, gui_px(100), gui_px(30), TRUE);
    MoveWindow(btn_stop, bx + gui_px(108), by, gui_px(80), gui_px(30), TRUE);
    ShowWindow(btn_start, cycles && !height_diff ? show : SW_HIDE);
    ShowWindow(btn_stop, cycles || (tool_page && changer_on) ? show : SW_HIDE);
    // Far from Stop: a double click there must not release the machine
    MoveWindow(btn_clear, width - gui_px(MARGIN + CLEAR_W), by, gui_px(CLEAR_W), gui_px(30), TRUE);
    ShowWindow(btn_clear, info_ok && info.down ? show : SW_HIDE);

    HWND toggles[] = { categories[0], categories[1], categories[2], categories[3], categories[4], categories[5], btn_outside, btn_inside, btn_along[0], btn_along[1] };
    for(int i = 0; i < (int)(sizeof(toggles) / sizeof(toggles[0])); i++)
        InvalidateRect(toggles[i], NULL, FALSE);
    update_controls();
    redraw();
}

static void update_controls (void)
{
    char axes[16], text[60], old[60];
    bool ready = machine_ok && machine.idle && machine.homed, running = info_ok && info.running;

    bool free_now = ready && info_ok && !running && !info.down && !info.touching;
    bool can_start = free_now && !needs_test() && !info.tool.asked;
    EnableWindow(btn_tool[0], free_now);
    EnableWindow(btn_tool[1], free_now && same_tool() != 0);
    EnableWindow(btn_tool[2], info_ok && info.tool.asked && !info.tool.restoring && !running);
    EnableWindow(btn_tool[3], info_ok && info.tool.asked && !info.tool.restoring && !running);
    const char *no = changer_on ? "No, the spindle is empty" : "No, forget it";
    GetWindowTextA(btn_tool[3], old, sizeof(old));
    if(strcmp(old, no))
        SetWindowTextA(btn_tool[3], no);
    EnableWindow(btn_start, can_start);
    EnableWindow(btn_touch[0], can_start);
    EnableWindow(btn_touch[1], can_start);
    EnableWindow(btn_stop, running);
    axes_text(axes, sizeof(axes));
    EnableWindow(btn_zero, ready && have_result && !running && *axes);
    if(!*axes)
        strcpy(axes, "Z");
    snprintf(text, sizeof(text), "Set %s zero here (%s)", axes, info.wcs >= 0 && info.wcs < 9 ? wcs_names[info.wcs] : "?");
    GetWindowTextA(btn_zero, old, sizeof(old));
    if(strcmp(old, text))
        SetWindowTextA(btn_zero, text);
}

static void paragraph (HDC dc, COLORREF col, const char *s, int x, int y, int w, int h)
{
    RECT r = { x, y, x + w, y + h };

    SelectObject(dc, gui_font(false));
    SetTextColor(dc, col);
    DrawTextA(dc, s, -1, &r, DT_WORDBREAK | DT_NOPREFIX);
}

static void paint_tool (HDC dc)
{
    const palette_t *p = gui_palette();
    const tool_info_t *t = &info.tool;
    int x = gui_px(MARGIN), y = column_y(), lw = left_w(), rx = right_x();
    char text[240];

    gui_text(dc, true, p->text, "Tool in the spindle", x, y, lw, gui_px(TITLE_H), 0);
    if(!info_ok) {
        gui_text(dc, false, p->muted, "No controller", x, y + gui_px(TITLE_H), lw, gui_px(TITLE_H), 0);
        return;
    }
    if(!changer_on)
        paragraph(dc, p->muted, "Measuring a tool here needs the tool changer (ATC tab). Without it, use the Fixed Tool Sensor strategy of gSender: "
                                "it measures each tool and moves the work zero itself.", x, y + gui_px(TITLE_H + 4), lw, gui_px(100));
    else {
        const char *name = t->tool == 0 ? ", empty" : t->tool == TOOL_BY_HAND ? ", fitted by hand" : "";
        if(t->asked)
            snprintf(text, sizeof(text), "Not known since the restart");
        else if(t->measured)
            snprintf(text, sizeof(text), "T%d%s: length %.3f mm", t->tool, name, t->length);
        else
            snprintf(text, sizeof(text), t->tool ? "T%d%s: length not measured" : "T%d%s", t->tool, name);
        gui_text(dc, true, t->asked || (t->tool && !t->measured) ? p->warn : p->accent, text, x, y + gui_px(TITLE_H), lw, gui_px(TITLE_H), 0);
        gui_text(dc, false, p->muted, "Measured on the tool length sensor. The work zero is kept.", x, y + gui_px(2 * TITLE_H), lw, gui_px(TITLE_H), DT_END_ELLIPSIS);
        paragraph(dc, p->muted, "Becomes T99: the next tool change asks you to remove it by hand. Do it before setting a Z zero with the probe.",
                  x, y + gui_px(TOOL_BUTTONS + 34), lw, gui_px(TOOL_TEXT));
        paragraph(dc, p->muted, "Keeps its number: for a cutter replaced, or moved in its nut.", x, y + gui_px(TOOL_BUTTONS + TOOL_STEP + 34), lw, gui_px(TOOL_TEXT));
    }
    if(t->asked) {
        gui_fill(dc, rx, y, lw, gui_px(ASK_H), p->dark ? RGB(43, 38, 24) : RGB(255, 247, 224));
        gui_fill(dc, rx, y, gui_px(4), gui_px(ASK_H), p->warn);
        snprintf(text, sizeof(text), "Is T%d still in the spindle?", t->old_tool);
        gui_text(dc, true, p->warn, text, rx + gui_px(16), y + gui_px(8), lw - gui_px(28), gui_px(TITLE_H), 0);
        if(t->restoring)
            snprintf(text, sizeof(text), "T%d, length %.3f mm: restored as soon as the machine is homed or unlocked.", t->old_tool, t->old_length);
        else
            snprintf(text, sizeof(text), "Its length was %.3f mm before the restart. Yes only if nobody has touched it since. %s"
                     "Programs are refused until then.", t->old_length, changer_on ? "Not sure: measure it on the left. " : "");
        paragraph(dc, p->text, text, rx + gui_px(16), y + gui_px(8 + TITLE_H), lw - gui_px(28), gui_px(ASK_BUTTONS - TITLE_H - 10));
    }
}

void probing_page_paint (HDC dc)
{
    const palette_t *p = gui_palette();
    int lw = left_w(), rx = right_x();
    bool cycles = category < Cat_Tool, centers = category == Cat_Centers, dims = category == Cat_Dims, angles = category == Cat_Angle;
    int x = cycles ? rx : gui_px(MARGIN);

    gui_text(dc, true, p->text, centers ? center_names[center] : dims ? dim_names[dim] : angles ? angle_names[angle] : cycles ? sides[selected].name : category == Cat_Tool ? "" : "3D probe, for all cycles", x, column_y(), lw, gui_px(TITLE_H), 0);
    if(category == Cat_Tool)
        paint_tool(dc);
    if(cycles) {
        RECT r = { rx, column_y() + gui_px(TITLE_H), rx + lw, column_y() + gui_px(TITLE_H + HINT_H) };
        SelectObject(dc, gui_font(false));
        SetTextColor(dc, p->muted);
        DrawTextA(dc, centers ? (starts_inside() ? "Before Start: put the probe in the hole, roughly centered, already down at the depth to touch." :
                                 "Before Start: put the probe above the middle of the workpiece, about 5 mm over it.") :
                      dims ? (is_height() ? "Put the probe above surface 1, a few mm over it, and touch it. Then the same for surface 2." :
                              starts_inside() ? "Before Start: put the probe between the two faces, already down at the depth to touch." :
                              "Before Start: put the probe above the middle of the workpiece, about 5 mm over it.") :
                      angles ? "Before Start: put the probe above the green dot, halfway between the touches, about 5 mm over the workpiece." :
                      starts_inside() ? "Before Start: put the probe in the pocket, near the green dot, already down at the depth to touch." :
                      "Before Start: put the probe above the green dot, about 5 mm over the workpiece.", -1, &r, DT_WORDBREAK | DT_NOPREFIX);
    }
    for(int i = 0; i < F_Fields; i++) {
        if(row_of[i] < 0)
            continue;
        int fx = x + lw - gui_px(FIELD_W + UNIT_W), fy = row_of[i] + gui_px((ROW_H - FIELD_H) / 2);
        const char *label = i == F_Inset ? (sides[selected].x && sides[selected].y ? "Inside the corner, X and Y" : "Inside the edge") : fields[i].label;
        gui_text(dc, false, p->text, label, x, row_of[i], fx - x - gui_px(4), gui_px(ROW_H), DT_END_ELLIPSIS);
        gui_fill(dc, fx, fy, gui_px(FIELD_W), gui_px(FIELD_H), GetFocus() == edits[i] ? p->accent : p->line);
        gui_fill(dc, fx + 1, fy + 1, gui_px(FIELD_W) - 2, gui_px(FIELD_H) - 2, p->surface);
        gui_text(dc, false, p->muted, fields[i].unit, fx + gui_px(FIELD_W + 6), row_of[i], gui_px(i == F_Feed || i == F_Slow ? 80 : UNIT_W - 6), gui_px(ROW_H), 0);
    }

    if(cycles && have_result) {
        const COLORREF amber = p->warn;
        line_t lines[5];
        int bx = rx + gui_px(24), bw = lw - gui_px(24), y = result_y + gui_px(8), rows = result_lines(lines);
        int h = gui_px(8 + TITLE_H + 4 + (dims || angles ? 4 : 28 + 10)) + rows * gui_px(RESULT_ROW);     // room for the button
        char text[40];
        gui_fill(dc, bx, result_y, bw, h, p->dark ? RGB(43, 38, 24) : RGB(255, 247, 224));
        gui_fill(dc, bx, result_y, gui_px(4), h, amber);
        gui_text(dc, true, amber, "Result", bx + gui_px(16), y, gui_px(100), gui_px(TITLE_H), 0);
        gui_text(dc, false, p->muted, angles ? "" : dims && !is_height() ? "mm" : "machine position, mm", bx + gui_px(16), y, bw - gui_px(28), gui_px(TITLE_H), DT_RIGHT);
        y += gui_px(TITLE_H);
        for(int i = 0; i < rows; i++, y += gui_px(RESULT_ROW)) {
            gui_text(dc, false, p->text, lines[i].name, bx + gui_px(16), y, gui_px(100), gui_px(RESULT_ROW), 0);
            snprintf(text, sizeof(text), "%.3f%s", lines[i].value, lines[i].unit ? lines[i].unit : "");
            gui_text(dc, true, amber, text, bx + gui_px(60), y, bw - gui_px(72), gui_px(RESULT_ROW), DT_RIGHT);
        }
    }

    // Bottom: state of the probe, then the buttons, then the message
    int fy = height - gui_px(ATC_FOOTER_H), mx = gui_px(MARGIN);
    gui_fill(dc, 0, fy, width, 1, p->line);
    if(cycles) {
        if(hand_test) {
            bool ok = info_ok && info.tested && !info.touching;
            gui_fill(dc, mx, fy + gui_px((ATC_FOOTER_H - 18) / 2), gui_px(18), gui_px(18), ok ? RGB(34, 165, 91) : RGB(220, 38, 38));
            gui_text(dc, false, p->text, !info_ok ? "No controller" : info.touching ? "Release the probe" : ok ? "Probe OK" : "Touch the probe by hand",
                     mx + gui_px(26), fy, gui_px(156), gui_px(ATC_FOOTER_H), 0);
            mx += gui_px(186);
        }
        mx += gui_px(108 + 80 + 14);
    } else if(category == Cat_Tool && changer_on)
        mx += gui_px(80 + 14);
    const char *text = message;
    bool down = info_ok && info.down;
    if(down)
        text = info.down == Probe_Down ? "The probe is still down: raise it in Z first. All other moves are blocked."
                                       : "The probe is still down: raise it in Z, then click The probe is clear. All other moves are blocked.";
    else if((cycles || (category == Cat_Tool && changer_on)) && !*text && machine_ok && !machine.homed)
        text = HOME_FIRST;
    else if(cycles && !*text && info_ok && info.tool.asked)
        text = TOOL_FIRST;
    else if(category == Cat_Edges && !*text && info_ok && changer_on && (!info.tool.measured || info.tool.tool <= pockets) && (is_top_only() || (top && !inside)))
        text = MEASURE_FIRST;
    RECT r = { mx, fy + gui_px(down ? 4 : 10), width - gui_px(down ? 2 * MARGIN + CLEAR_W : MARGIN), height - gui_px(2) };
    SelectObject(dc, gui_font(false));
    SetTextColor(dc, down ? p->red : text == HOME_FIRST || text == TOOL_FIRST || text == MEASURE_FIRST || message_kind == Msg_Todo ? p->warn : message_kind == Msg_Bad ? p->red : message_kind == Msg_Good ? p->accent : p->muted);
    DrawTextA(dc, text, -1, &r, DT_WORDBREAK | DT_NOPREFIX | DT_END_ELLIPSIS);
}

void probing_page_layout (int top_y, int w, int h)
{
    page_top = top_y;
    width = w;
    height = h;
    arrange();
}

void probing_page_theme (void)
{
    for(int i = 0; i < F_Fields; i++)
        InvalidateRect(edits[i], NULL, TRUE);
}

void probing_page_timer (void)
{
    probe_state_info_t i;
    atc_machine_t m;
    char text[80], axes[16];

    if(!visible)
        return;
    bool iok = probe_link_get(&i), mok = atc_link_get(&m);
    bool changed = iok != info_ok || mok != machine_ok || (iok && memcmp(&i, &info, sizeof(i))) ||
                   (mok && (m.idle != machine.idle || m.homed != machine.homed));

    if(!changed)
        return;
    info_ok = iok;
    machine_ok = mok;
    if(iok)
        info = i;
    if(mok)
        machine = m;
    if(have_result && machine_ok && !machine.homed)
        drop_result();        // the machine position means nothing any more
    if(info.cycles != seen_cycles) {
        seen_cycles = info.cycles;
        show_outcome();
    }
    if(info.zeros != seen_zeros) {
        seen_zeros = info.zeros;
        axes_text(axes, sizeof(axes));
        snprintf(text, sizeof(text), "%s zero set in %s.", axes, wcs_names[info.wcs]);
        say(Msg_Good, text);
    }
    arrange();
}

void probing_page_create (HWND parent)
{
    HINSTANCE inst = GetModuleHandleA(NULL);

    page = parent;
    for(int i = 0; i < Cats; i++)
        categories[i] = atc_button(category_names[i], ID_CATEGORY + i);
    btn_outside = atc_button("Outside", ID_OUTSIDE);
    btn_inside = atc_button("Inside", ID_INSIDE);
    for(int i = 0; i < 9; i++)
        pictures[i] = atc_button(sides[i].name, ID_PICTURE + i);
    for(int i = 0; i < F_Fields; i++) {
        if(i == F_Inset)
            chk_top = atc_button("Then touch the top (Z)", ID_TOP);
        edits[i] = CreateWindowA("EDIT", "", WS_CHILD | WS_TABSTOP | ES_AUTOHSCROLL | ES_RIGHT, 0, 0, 0, 0, parent, (HMENU)(INT_PTR)(ID_FIELD + i), inst, NULL);
        SendMessageA(edits[i], EM_SETLIMITTEXT, 10, 0);
        SendMessageA(edits[i], WM_SETFONT, (WPARAM)gui_font(false), TRUE);
        row_of[i] = -1;
    }
    chk_hand = atc_button("Test the probe by hand before a measurement", ID_HAND_TEST);
    btn_zero = atc_button("Set zero", ID_ZERO);
    btn_start = atc_button("Start", ID_START);
    btn_stop = atc_button("Stop", ID_STOP);
    btn_along[0] = atc_button("Along X", ID_ALONG_X);
    btn_along[1] = atc_button("Along Y", ID_ALONG_Y);
    btn_touch[0] = atc_button("Touch 1", ID_TOUCH_1);
    btn_touch[1] = atc_button("Touch 2", ID_TOUCH_2);
    btn_tool[0] = atc_button("3D probe or hand-fitted tool", ID_TOOL_HAND);
    btn_tool[1] = atc_button("Same tool, measure again", ID_TOOL_AGAIN);
    btn_tool[2] = atc_button("Yes, restore it", ID_TOOL_YES);
    btn_tool[3] = atc_button("No, forget it", ID_TOOL_FORGET);
    btn_clear = atc_button("The probe is clear", ID_CLEAR);
}

bool probing_page_question (void)
{
    probe_state_info_t i;

    if(question_seen || !probe_link_get(&i))
        return false;
    question_seen = true;       // only a start of the bridge asks it
    if(i.tool.asked)
        category = Cat_Tool;

    return i.tool.asked;
}

void probing_page_show (bool show)
{
    if(show && !visible) {
        say(Msg_Info, "");
        load_page();
        // What happened while the page was hidden is not news
        if((info_ok = probe_link_get(&info))) {
            seen_cycles = info.cycles;
            seen_zeros = info.zeros;
        }
        machine_ok = atc_link_get(&machine);
        if(!info_ok || !machine_ok || !machine.homed)
            drop_result();
    }
    visible = show;
    arrange();
}
