/*
  gui_atc.c - tool changer page of the GRBL2MACH window (Windows)

  Part of GRBL2MACH. GPL-3.0-or-later.

  Shows the few settings that depend on the machine and writes them to P600.macro in the SD
  folder; the other heights are deduced from the contact between the spindle and the nut. The
  machine is moved from the sender: Grab copies its position, this page never moves anything.
  Switching the changer on or off adds or renames tc.macro and restarts the bridge (grblHAL looks
  for it only when it starts).
*/

#ifndef _WIN32_WINNT
#define _WIN32_WINNT 0x0A00
#endif
#include <windows.h>
#include <shellapi.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "gui_atc.h"
#include "atc_link.h"

#define WIKI_URL        "https://github.com/manuprendlair/GRBL2MACH/wiki/ATC"

#define MAX_POCKETS     50
#define SENSOR_RADIUS   10.0    // a touch further than this from G59.3 was not on the sensor

enum { F_Count, F_FirstX, F_FirstY, F_LastX, F_LastY, F_Contact, F_ManualX, F_ManualY, F_Stick, F_Touch, F_Fields };
enum { R_Switch, R_Count, R_First, R_Last, R_Contact, R_Manual, R_Limiter, R_Section, R_Stick, R_Touch, R_Result, R_Rows };
enum { ID_FIELD = ID_PAGE_ATC, ID_SWITCH = ID_PAGE_ATC + 20, ID_APPLY, ID_REVERT, ID_HELP_CONTACT, ID_HELP_SENSOR, ID_LIMITER, ID_OPEN_ADVANCED,
       ID_GRAB = ID_PAGE_ATC + 40 };    // ID_GRAB + row

typedef struct {
    const char *setting;    // NULL: not stored as such
    int row, column;        // column 0 or 1
    const char *label;      // in front of the field
} field_t;

static const field_t fields[F_Fields] = {
    [F_Count]    = { "_atc_pockets", R_Count, 0, "" },
    [F_FirstX]   = { "_atc_p1_x", R_First, 0, "X" },
    [F_FirstY]   = { "_atc_p1_y", R_First, 1, "Y" },
    [F_LastX]    = { "_atc_pn_x", R_Last, 0, "X" },
    [F_LastY]    = { "_atc_pn_y", R_Last, 1, "Y" },
    [F_Contact]  = { "_atc_thread_z", R_Contact, 0, "Z" },
    [F_ManualX]  = { "_atc_manual_x", R_Manual, 0, "X" },
    [F_ManualY]  = { "_atc_manual_y", R_Manual, 1, "Y" },
    [F_Stick]    = { NULL, R_Stick, 0, "" },
    [F_Touch]    = { NULL, R_Touch, 0, "Z" },
};
static const char *const row_labels[R_Rows] = {
    "Tool changer", "Number of pockets", "First pocket", "Last pocket", "Spindle touches the nut",
    "Manual change position", "Torque limiter switch", "Tool length sensor calibration (once)", "Cutter below the nut", "Sensor touched at", "Nut on the sensor"
};
static const int grab_rows[] = { R_First, R_Last, R_Contact, R_Manual, R_Touch };
#define GRABS ((int)(sizeof(grab_rows) / sizeof(grab_rows[0])))

// Layout, in pixels at 96 dpi
#define MARGIN      20
#define ROW_H       32
#define FIELD_X     186
#define FIELD_W     78
#define FIELD_STEP  102
#define FIELD_H     26
#define GRAB_X      (FIELD_X + 2 * FIELD_STEP - 6)
#define GRAB_W      60
#define HELP_X      (GRAB_X + GRAB_W + 6)
#define SKETCH_X    (HELP_X + 26 + 20)

static HWND page, edits[F_Fields], grabs[GRABS], btn_switch, btn_apply, btn_revert, btn_help_contact, btn_help_sensor, btn_limiter, btn_advanced;
static bool advanced;           // the advanced part is shown instead of the main settings
static bool visible, loading, dirty, on, can_grab;
static bool limiter;            // _atc_limiter as shown, written by Apply
static int top, width, height, active_row = -1;
static double nut_z;            // _atc_nut_z in use, 0 = not calibrated
static char message[240];
static enum { Msg_Info, Msg_Good, Msg_Bad } message_kind;

/* --- Files -------------------------------------------------------------------------------------- */

static bool file_exists (const char *path)
{
    return GetFileAttributesA(path) != INVALID_FILE_ATTRIBUTES;
}

bool atc_sd_path (char *path, size_t size, const char *name)
{
    char dir[MAX_PATH];

    return gui_sd_dir(dir, sizeof(dir)) && snprintf(path, size, "%s\\%s", dir, name) < (int)size;
}

// The macros shipped with the program (or those of the source tree, for a build folder)
static bool template_path (char *path, size_t size, const char *name)
{
    static const char *const dirs[] = { "macros\\atc", "..\\macros\\atc" };

    for(int i = 0; i < 2; i++) {
        snprintf(path, size, "%s%s\\%s", gui_program_dir(), dirs[i], name);
        if(file_exists(path))
            return true;
    }

    return false;
}

bool atc_load_settings (atc_config_t *cfg)
{
    char path[MAX_PATH * 2];

    if(atc_sd_path(path, sizeof(path), "P600.macro") && file_exists(path))
        return atc_config_load(cfg, path);

    return template_path(path, sizeof(path), "P600.macro") && atc_config_load(cfg, path);
}

/* --- Fields ------------------------------------------------------------------------------------- */

static void say (int kind, const char *text)
{
    message_kind = kind;
    snprintf(message, sizeof(message), "%s", text);
    if(visible)
        InvalidateRect(page, NULL, FALSE);
}

static void put (int field, double value)
{
    char text[40];

    atc_config_number(text, sizeof(text), value);
    SetWindowTextA(edits[field], text);
}

// A decimal comma is accepted
int atc_take (HWND edit, double *value)
{
    char text[40], *p = text, *end;

    GetWindowTextA(edit, text, sizeof(text));
    for(char *c = text; *c; c++)
        if(*c == ',')
            *c = '.';
    p += strspn(p, " \t");
    if(!*p)
        return 0;
    if(strspn(p, "+-.0123456789 \t") != strlen(p))
        return -1;
    *value = strtod(p, &end);
    end += strspn(end, " \t");

    return end > p && !*end ? 1 : -1;
}

static int take (int field, double *value)
{
    return atc_take(edits[field], value);
}

static int pockets (void)
{
    double n;

    return take(F_Count, &n) == 1 && n >= 1 && n <= MAX_POCKETS && n == floor(n) ? (int)n : 0;
}

static void update_controls (void)
{
    bool several = pockets() != 1;

    EnableWindow(edits[F_LastX], several);
    EnableWindow(edits[F_LastY], several);
    for(int i = 0; i < GRABS; i++)
        EnableWindow(grabs[i], can_grab && (several || grab_rows[i] != R_Last));
    SetWindowTextA(btn_limiter, limiter ? "On" : "Off");
    InvalidateRect(btn_limiter, NULL, FALSE);
    EnableWindow(btn_apply, dirty);
    EnableWindow(btn_revert, dirty);
}

static void load_page (void)
{
    atc_config_t cfg;
    double v, contact = 0, x = 0, y = 0;
    char path[MAX_PATH * 2];

    on = atc_sd_path(path, sizeof(path), "tc.macro") && file_exists(path);
    loading = true;
    for(int i = 0; i < F_Fields; i++)
        SetWindowTextA(edits[i], "");
    nut_z = 0;
    limiter = true;
    if(atc_load_settings(&cfg)) {
        if(atc_config_get(&cfg, "_atc_limiter", &v))
            limiter = v == 1;       // as tc.macro tests it
        atc_config_get(&cfg, "_atc_nut_z", &nut_z);
        atc_config_get(&cfg, "_atc_thread_z", &contact);
        atc_config_get(&cfg, "_atc_p1_x", &x);
        atc_config_get(&cfg, "_atc_p1_y", &y);
        // Never set yet: empty fields rather than zeros that look like a position
        bool fresh = contact == 0 && x == 0 && y == 0;
        for(int i = 0; i < F_Fields; i++)
            if(fields[i].setting && (!fresh || i == F_Count) && atc_config_get(&cfg, fields[i].setting, &v))
                put(i, v);
        atc_config_free(&cfg);
        say(Msg_Info, on ? "" : "Fill in the page, press Apply, then switch the tool changer on.");
    } else
        say(Msg_Bad, "P600.macro not found, neither in the SD folder nor in macros\\atc.");
    dirty = loading = false;
    SetWindowTextA(btn_switch, on ? "On" : "Off");
    update_controls();
}

bool atc_page_unsaved (void)
{
    return dirty || atc_advanced_unsaved();
}

// Distance between two pockets, 0 if it cannot be told
static double pitch (void)
{
    double x1, y1, xn, yn;
    int n = pockets();

    if(n < 2 || take(F_FirstX, &x1) != 1 || take(F_FirstY, &y1) != 1 || take(F_LastX, &xn) != 1 || take(F_LastY, &yn) != 1)
        return 0;

    return hypot(xn - x1, yn - y1) / (n - 1);
}

// Machine Z of the spindle with the face of the nut on the sensor: from the two fields, else the
// value in use. 1: known, 0: not calibrated, -1: one field missing or wrong
static int calibration (double *z)
{
    double stick, touch;
    int a = take(F_Stick, &stick), b = take(F_Touch, &touch);

    if(!a && !b) {
        *z = nut_z;
        return nut_z != 0;
    }
    if(a != 1 || b != 1 || stick <= 0 || stick > 200)
        return -1;
    *z = touch - stick;

    return *z != 0 ? 1 : -1;
}

/* --- Actions ------------------------------------------------------------------------------------ */

static bool refuse (int field, const char *text)
{
    say(Msg_Bad, text);
    if(field >= 0) {
        SetFocus(edits[field]);
        SendMessageA(edits[field], EM_SETSEL, 0, -1);
    }

    return false;
}

static bool inside (const atc_machine_t *m, int axis, double v)
{
    return v >= m->min[axis] - 0.01 && v <= m->max[axis] + 0.01;
}

static bool apply (void)
{
    double v[F_Fields] = { 0 }, z, old_contact = 0, old_entry = 0, old_lock = 0, travel = 3, above = 5;
    double entry_above = ENTRY_ABOVE, unscrew_below = UNSCREW_BELOW;
    char text[200], path[MAX_PATH * 2];
    atc_machine_t m;
    atc_config_t cfg;
    int n = pockets();

    if(!n)
        return refuse(F_Count, "Number of pockets: a whole number from 1 to 50.");
    for(int i = 0; i < F_Fields; i++) {
        if(!fields[i].setting || (n == 1 && (i == F_LastX || i == F_LastY)))
            continue;
        if(take(i, &v[i]) != 1) {
            snprintf(text, sizeof(text), "%s %s: a value in mm is needed.", row_labels[fields[i].row], fields[i].label);
            return refuse(i, text);
        }
    }
    if(n == 1) {
        v[F_LastX] = v[F_FirstX];
        v[F_LastY] = v[F_FirstY];
    } else if(pitch() < 1)
        return refuse(F_LastX, "The first and last pockets are at the same place.");
    if(v[F_Contact] == 0)
        return refuse(F_Contact, "Spindle touches the nut: Z cannot be 0.");
    int calibrated = calibration(&z);
    if(calibrated < 0)
        return refuse(F_Stick, "Sensor calibration: fill in both the cutter length below the nut and the Z of the touch.");
    if(gui_machine_moving())
        return refuse(-1, "The machine is moving: apply once it is at rest.");
    if(!atc_load_settings(&cfg))
        return refuse(-1, "P600.macro cannot be read.");

    // Offsets of this changer, kept when the contact height changes
    atc_config_get(&cfg, "_atc_thread_z", &old_contact);
    atc_config_get(&cfg, "_atc_entry_z", &old_entry);
    atc_config_get(&cfg, "_atc_lock_z", &old_lock);
    if(old_contact != 0 && old_entry != 0)
        entry_above = old_entry - old_contact;
    if(old_contact != 0 && old_lock != 0)
        unscrew_below = old_contact - old_lock;
    atc_config_get(&cfg, "_atc_load_travel", &travel);
    atc_config_get(&cfg, "_atc_spin_above", &above);
    double entry = v[F_Contact] + entry_above, lock = v[F_Contact] - unscrew_below;

    bool checked = atc_link_get(&m) && m.homed;
    if(checked) {
        static const int xy[] = { F_FirstX, F_FirstY, F_LastX, F_LastY, F_ManualX, F_ManualY };
        for(int i = 0; i < 6; i++) {
            int axis = fields[xy[i]].column;
            if(!inside(&m, axis, v[xy[i]])) {
                snprintf(text, sizeof(text), "%s %s is outside the machine travel (%.1f to %.1f).",
                         row_labels[fields[xy[i]].row], fields[xy[i]].label, m.min[axis], m.max[axis]);
                atc_config_free(&cfg);
                return refuse(xy[i], text);
            }
        }
        double low = fmin(lock, v[F_Contact] - travel), high = fmax(entry, v[F_Contact]) + above;
        if(!inside(&m, 2, low) || !inside(&m, 2, high)) {
            snprintf(text, sizeof(text), "This contact height needs Z from %.1f to %.1f, the travel is %.1f to %.1f.", low, high, m.min[2], m.max[2]);
            atc_config_free(&cfg);
            return refuse(F_Contact, text);
        }
    }

    bool ok = true;
    for(int i = 0; i < F_Fields; i++)
        if(fields[i].setting)
            ok = ok && atc_config_set(&cfg, fields[i].setting, v[i]);
    ok = ok && atc_config_set(&cfg, "_atc_entry_z", entry) && atc_config_set(&cfg, "_atc_lock_z", lock) &&
         atc_config_set(&cfg, "_atc_limiter", limiter ? 1 : 0);
    if(calibrated)
        ok = ok && atc_config_set(&cfg, "_atc_nut_z", z);
    // The changer needs the tool length sensor: check and measure at every change
    ok = ok && atc_config_set(&cfg, "_atc_check", 1) && atc_config_set(&cfg, "_atc_measure", 1);
    ok = ok && atc_sd_path(path, sizeof(path), "P600.macro") && atc_config_save(&cfg, path);
    atc_config_free(&cfg);
    if(!ok)
        return refuse(-1, "P600.macro could not be written in the SD folder.");
    atc_link_reload();
    printf("[atc] settings applied: %d pocket%s, contact Z %.3f, nut entry %.3f, unscrew %.3f, torque limiter %s\n",
           n, n > 1 ? "s" : "", v[F_Contact], entry, lock, limiter ? "on" : "off");

    load_page();
    say(Msg_Good, !checked ? "Applied. Positions not checked against the travel: the machine is not homed." :
                  !calibrated ? "Applied. Still to do: the sensor calibration." :
                  on ? "Applied: used from the next tool change." : "Applied. You can switch the tool changer on.");

    return true;
}

static void grab (int row)
{
    atc_machine_t m;

    if(!atc_link_get(&m) || !m.idle || !m.homed) {
        say(Msg_Bad, "Grab needs a homed machine at rest.");
        return;
    }
    if(row == R_Touch) {
        if(m.sensor[0] == 0 && m.sensor[1] == 0)
            say(Msg_Bad, "Set the position of the tool length sensor first (G59.3).");
        else if(!m.probe_ok || hypot(m.probe[0] - m.sensor[0], m.probe[1] - m.sensor[1]) > SENSOR_RADIUS)
            say(Msg_Bad, "The last probing did not touch the sensor (G59.3): probe it with the cutter from the sender.");
        else
            put(F_Touch, m.probe[2]);
        return;
    }
    for(int i = 0; i < F_Fields; i++)
        if(fields[i].row == row)
            put(i, m.pos[row == R_Contact ? 2 : fields[i].column]);
}

// What keeps the changer from being switched on, NULL if nothing
static const char *missing (void)
{
    atc_config_t cfg;
    atc_machine_t m;
    double contact = 0, nut = 0;
    char path[MAX_PATH * 2];

    if(dirty)
        return "Apply the settings first.";
    if(atc_sd_path(path, sizeof(path), "P600.macro") && atc_config_load(&cfg, path)) {
        atc_config_get(&cfg, "_atc_thread_z", &contact);
        atc_config_get(&cfg, "_atc_nut_z", &nut);
        atc_config_free(&cfg);
    }
    if(contact == 0)
        return "Fill in the page and press Apply first.";
    if(!atc_link_get(&m))
        return "The controller must be connected first.";
    if(!m.toolsetter)
        return "A tool length sensor is needed: set its input in $450.";
    if(m.sensor[0] == 0 && m.sensor[1] == 0)
        return "Set the position of the tool length sensor first (G59.3).";
    if(nut == 0)
        return "Calibrate the tool length sensor first (once).";

    return NULL;
}

static bool install (const char *name, bool replace)
{
    char from[MAX_PATH * 2], to[MAX_PATH * 2];

    if(!atc_sd_path(to, sizeof(to), name))
        return false;
    if(!replace && file_exists(to))
        return true;

    return template_path(from, sizeof(from), name) && CopyFileA(from, to, FALSE);
}

static void switch_changer (void)
{
    char tc[MAX_PATH * 2], off[MAX_PATH * 2];
    const char *why = on ? NULL : missing();

    if(gui_machine_moving())
        why = "The machine is moving: stop the job from the sender first.";
    if(why) {
        say(Msg_Bad, why);
        return;
    }
    if(!atc_sd_path(tc, sizeof(tc), "tc.macro") || !atc_sd_path(off, sizeof(off), "tc.macro.off"))
        return;

    if(MessageBoxA(page, on ?
                   "Switch the tool changer off?\n\nGRBL2MACH will restart: connect the sender again and home the machine.\n\n"
                   "In gSender (Config > Tool Changing), turn Passthrough off and choose your usual strategy." :
                   "Switch the tool changer on?\n\nGRBL2MACH will restart: connect the sender again and home the machine.\n\n"
                   "In gSender (Config > Tool Changing), turn Passthrough on and choose the Ignore strategy.\n\n"
                   "If a tool is in the spindle, send M61 Q<its number> before the first tool change.",
                   "GRBL2MACH", MB_OKCANCEL | MB_ICONQUESTION) != IDOK)
        return;

    bool ok;
    if(on)
        ok = MoveFileExA(tc, off, MOVEFILE_REPLACE_EXISTING);
    else {
        // tc.macro last: its presence is what switches the changer on
        ok = install("P601.macro", false) && install("P602.macro", false) &&
             (file_exists(off) ? MoveFileExA(off, tc, 0) != 0 : install("tc.macro", false));
        if(ok) {
            atc_machine_t m;
            atc_link_run_on_t0();       // M6 T0 must run the macro too ($675)
            for(int i = 0; i < 20 && atc_link_get(&m) && !m.run_on_t0; i++)
                Sleep(50);
            Sleep(300);                 // written to EEPROM.DAT by the core when idle
        }
    }
    if(!ok) {
        say(Msg_Bad, "The macros could not be changed in the SD folder.");
        return;
    }
    printf("[atc] tool changer switched %s, restarting\n", on ? "off" : "on");
    gui_restart();
    load_page();
}

void atc_open_help (const char *anchor)
{
    char url[200];

    snprintf(url, sizeof(url), "%s#%s", WIKI_URL, anchor);
    ShellExecuteA(page, "open", url, NULL, NULL, SW_SHOWNORMAL);
}

static void show_main (bool show);

void atc_show_main (void)
{
    atc_advanced_show(false);
    advanced = false;
    show_main(true);
    InvalidateRect(page, NULL, FALSE);
}

void atc_page_command (int id, int code)
{
    if(id >= ID_ADVANCED) {
        atc_advanced_command(id, code);
        return;
    }
    if(id >= ID_FIELD && id < ID_FIELD + F_Fields) {
        if(code == EN_CHANGE && !loading) {
            dirty = true;
            say(Msg_Info, "Not applied yet.");
            update_controls();
        } else if(code == EN_SETFOCUS) {
            active_row = fields[id - ID_FIELD].row;
            InvalidateRect(page, NULL, FALSE);
        } else if(code == EN_KILLFOCUS)
            InvalidateRect(page, NULL, FALSE);
        return;
    }
    if(code != BN_CLICKED)
        return;
    if(id >= ID_GRAB && id < ID_GRAB + R_Rows) {
        active_row = id - ID_GRAB;
        InvalidateRect(page, NULL, FALSE);
        grab(id - ID_GRAB);
        return;
    }
    switch(id) {
        case ID_SWITCH: switch_changer(); break;
        case ID_LIMITER:
            limiter = !limiter;
            dirty = true;
            say(Msg_Info, limiter ? "Not applied yet. On: tightening stops when the limiter switch trips." :
                                    "Not applied yet. Off: tightening goes down to the full travel, no switch checked.");
            update_controls();
            break;
        case ID_OPEN_ADVANCED:
            show_main(false);
            advanced = true;
            atc_advanced_show(true);
            InvalidateRect(page, NULL, FALSE);
            break;
        case ID_APPLY: apply(); break;
        case ID_REVERT: load_page(); break;
        case ID_HELP_CONTACT: atc_open_help("spindle-touches-the-nut"); break;
        case ID_HELP_SENSOR: atc_open_help("tool-length-sensor-calibration"); break;
    }
}

bool atc_page_accent (int id)
{
    if(id >= ID_ADVANCED)
        return atc_advanced_accent(id);

    return (id == ID_SWITCH && on) || (id == ID_LIMITER && limiter) || (id == ID_APPLY && dirty);
}

/* --- Sketches ----------------------------------------------------------------------------------- */

// Outlines on a 200 x 190 grid (scaled to the room there is), one dimension in colour. Straight
// lines only: sharp at every size.
static HDC sk_dc;
static double sk_scale;
static int sk_x, sk_y;

static int sx (double v) { return sk_x + (int)lround(v * sk_scale); }
static int sy (double v) { return sk_y + (int)lround(v * sk_scale); }

void sk_begin (HDC dc, int x, int y, double scale)
{
    sk_dc = dc;
    sk_x = x;
    sk_y = y;
    sk_scale = scale;
}

void sk_box (double x, double y, double w, double h, COLORREF fill, COLORREF edge)
{
    HBRUSH br = CreateSolidBrush(fill);
    HPEN pen = CreatePen(PS_SOLID, gui_px(1), edge);
    HGDIOBJ old_brush = SelectObject(sk_dc, br), old_pen = SelectObject(sk_dc, pen);

    Rectangle(sk_dc, sx(x), sy(y), sx(x + w) + 1, sy(y + h) + 1);
    SelectObject(sk_dc, old_brush);
    SelectObject(sk_dc, old_pen);
    DeleteObject(br);
    DeleteObject(pen);
}

void sk_line (double x1, double y1, double x2, double y2, COLORREF col, int style)
{
    HPEN pen = CreatePen(style, 1, col);
    HGDIOBJ old = SelectObject(sk_dc, pen);

    MoveToEx(sk_dc, sx(x1), sy(y1), NULL);
    LineTo(sk_dc, sx(x2), sy(y2));
    SelectObject(sk_dc, old);
    DeleteObject(pen);
}

void sk_arrow (double x, double y, int dir, COLORREF col)
{
    int s = gui_px(4), px = sx(x), py = sy(y);
    POINT p[3] = { { px, py }, { px - s, py - dir * 2 * s }, { px + s, py - dir * 2 * s } };
    HBRUSH br = CreateSolidBrush(col);
    HPEN pen = CreatePen(PS_SOLID, 1, col);
    HGDIOBJ old_brush = SelectObject(sk_dc, br), old_pen = SelectObject(sk_dc, pen);

    Polygon(sk_dc, p, 3);
    SelectObject(sk_dc, old_brush);
    SelectObject(sk_dc, old_pen);
    DeleteObject(br);
    DeleteObject(pen);
}

void sk_label (const char *s, double x, double y, COLORREF col)
{
    int h = gui_px(18);

    gui_text(sk_dc, false, col, s, sx(x), sy(y) - h / 2, gui_px(140), h, 0);
}

static void sketch_contact (const palette_t *p)
{
    // spindle nose with its thread, just touching the nut that waits in its pocket
    sk_box(55, 8, 60, 40, p->surface, p->muted);
    sk_box(68, 48, 34, 44, p->surface, p->muted);
    for(int y = 54; y < 92; y += 7)
        sk_line(68, y, 102, y - 4, p->muted, PS_SOLID);
    sk_box(30, 104, 110, 60, p->bg, p->muted);         // pocket
    sk_box(55, 92, 60, 46, p->surface_down, p->muted); // nut
    sk_line(68, 92, 68, 138, p->muted, PS_DOT);
    sk_line(102, 92, 102, 138, p->muted, PS_DOT);
    sk_label("spindle", 120, 26, p->muted);
    sk_label("nut", 144, 126, p->muted);
    sk_line(20, 92, 150, 92, p->accent, PS_SOLID);
    sk_line(85, 60, 85, 86, p->accent, PS_SOLID);
    sk_arrow(85, 92, 1, p->accent);
    sk_label("Z", 154, 92, p->accent);
}

static void sketch_sensor (const palette_t *p, bool touch)
{
    COLORREF stick_col = touch ? p->muted : p->accent, touch_col = touch ? p->accent : p->muted;

    sk_box(55, 8, 60, 34, p->surface, p->muted);       // spindle
    sk_box(48, 42, 74, 30, p->surface_down, p->muted); // nut
    sk_box(80, 72, 10, 70, p->surface, p->muted);      // cutter
    sk_box(45, 142, 80, 26, p->surface, p->muted);     // sensor
    sk_label("nut", 127, 57, p->muted);
    sk_label("sensor", 130, 157, p->muted);
    sk_line(90, 142, 150, 142, touch_col, PS_SOLID);
    sk_line(122, 72, 150, 72, stick_col, PS_SOLID);
    sk_line(140, 74, 140, 140, stick_col, PS_SOLID);
    sk_arrow(140, 72, -1, stick_col);
    sk_arrow(140, 142, 1, stick_col);
    if(touch) {
        sk_line(30, 142, 90, 142, touch_col, PS_SOLID);
        sk_label("Z", 18, 142, touch_col);
    } else
        sk_label("mm", 148, 107, stick_col);
}

static void paint_sketch (HDC dc, const palette_t *p)
{
    int x = gui_px(SKETCH_X), w = width - x - gui_px(MARGIN), y = top + gui_px(ROW_H + 8), h = gui_px(210);

    if(active_row != R_Contact && active_row != R_Stick && active_row != R_Touch)
        return;
    if(w < gui_px(150))
        return;
    sk_begin(dc, x, y, fmin(w / 200.0, h / 190.0));
    if(active_row == R_Contact)
        sketch_contact(p);
    else
        sketch_sensor(p, active_row == R_Touch);

    RECT r = { x, y + h, x + w, y + h + gui_px(70) };
    SelectObject(dc, gui_font(false));
    SetTextColor(dc, p->muted);
    DrawTextA(dc, active_row == R_Contact ? "Empty spindle over the first pocket: lower it until it just touches the nut, then Grab." :
                  active_row == R_Stick ? "Any cutter: measure once, with a caliper, what sticks out of the nut." :
                  "Probe the sensor with that same cutter from the sender, then Grab.", -1, &r, DT_WORDBREAK | DT_NOPREFIX);
}

/* --- Page --------------------------------------------------------------------------------------- */

static int row_y (int row)
{
    return top + gui_px(row * ROW_H);
}

void atc_page_paint (HDC dc)
{
    if(advanced) {
        atc_advanced_paint(dc);
        return;
    }

    const palette_t *p = gui_palette();
    char text[160];
    double z;

    for(int r = 0; r < R_Rows; r++) {
        bool section = r == R_Section, off = r == R_Last && pockets() == 1;
        gui_text(dc, section, off ? p->line : section ? p->text : p->muted, row_labels[r], gui_px(MARGIN), row_y(r),
                 gui_px(section ? 280 : FIELD_X - MARGIN), gui_px(ROW_H), 0);
    }
    for(int i = 0; i < F_Fields; i++) {
        RECT r;
        GetWindowRect(edits[i], &r);
        MapWindowPoints(NULL, page, (POINT *)&r, 2);
        int fx = gui_px(FIELD_X + fields[i].column * FIELD_STEP), fy = row_y(fields[i].row) + gui_px((ROW_H - FIELD_H) / 2);
        COLORREF edge = GetFocus() == edits[i] ? p->accent : p->line;
        gui_text(dc, false, p->muted, fields[i].label, fx - gui_px(16), row_y(fields[i].row), gui_px(14), gui_px(ROW_H), 0);
        gui_fill(dc, fx, fy, gui_px(FIELD_W), gui_px(FIELD_H), edge);
        gui_fill(dc, fx + 1, fy + 1, gui_px(FIELD_W) - 2, gui_px(FIELD_H) - 2, IsWindowEnabled(edits[i]) ? p->surface : p->bg);
    }

    int after = gui_px(FIELD_X + FIELD_W + 10);
    double d = pitch();
    if(d > 0) {
        snprintf(text, sizeof(text), "%.2f mm between pockets", d);
        gui_text(dc, false, p->text, text, after, row_y(R_Count), gui_px(200), gui_px(ROW_H), 0);
    }
    gui_text(dc, false, p->muted, "mm", after, row_y(R_Stick), gui_px(40), gui_px(ROW_H), 0);
    int known = calibration(&z);
    if(known > 0)
        snprintf(text, sizeof(text), "Z %.2f", z);
    else
        snprintf(text, sizeof(text), "%s", known ? "both values are needed" : "not calibrated yet");
    gui_text(dc, false, known > 0 ? p->text : p->warn, text, gui_px(FIELD_X), row_y(R_Result), gui_px(240), gui_px(ROW_H), 0);

    paint_sketch(dc, p);

    gui_text(dc, false, message_kind == Msg_Bad ? p->red : message_kind == Msg_Good ? p->accent : p->muted, message,
             gui_px(MARGIN), height - gui_px(ATC_FOOTER_H + 26), width - gui_px(2 * MARGIN), gui_px(24), DT_END_ELLIPSIS);
}

void atc_page_layout (int page_top, int w, int h)
{
    int bh = gui_px(26), text_h = gui_px(17);

    atc_advanced_layout(page_top, w, h);
    top = page_top;
    width = w;
    height = h;
    for(int i = 0; i < F_Fields; i++)
        MoveWindow(edits[i], gui_px(FIELD_X + fields[i].column * FIELD_STEP + 6), row_y(fields[i].row) + (gui_px(ROW_H) - text_h) / 2,
                   gui_px(FIELD_W - 12), text_h, TRUE);
    for(int i = 0; i < GRABS; i++)
        MoveWindow(grabs[i], gui_px(GRAB_X), row_y(grab_rows[i]) + gui_px(3), gui_px(GRAB_W), bh, TRUE);
    MoveWindow(btn_switch, gui_px(FIELD_X), row_y(R_Switch) + gui_px(3), gui_px(FIELD_W), bh, TRUE);
    MoveWindow(btn_limiter, gui_px(FIELD_X), row_y(R_Limiter) + gui_px(3), gui_px(FIELD_W), bh, TRUE);
    MoveWindow(btn_help_contact, gui_px(HELP_X), row_y(R_Contact) + gui_px(3), bh, bh, TRUE);
    MoveWindow(btn_help_sensor, gui_px(HELP_X), row_y(R_Section) + gui_px(3), bh, bh, TRUE);
    int by = h - gui_px(ATC_FOOTER_H) + gui_px((ATC_FOOTER_H - 30) / 2);
    MoveWindow(btn_apply, gui_px(MARGIN), by, gui_px(100), gui_px(30), TRUE);
    MoveWindow(btn_advanced, w - gui_px(MARGIN + 100), by, gui_px(100), gui_px(30), TRUE);
    MoveWindow(btn_revert, gui_px(MARGIN + 108), by, gui_px(100), gui_px(30), TRUE);
}

void atc_page_theme (void)
{
    atc_advanced_theme();
    for(int i = 0; i < F_Fields; i++)
        InvalidateRect(edits[i], NULL, TRUE);
}

// Grab depends on the machine: homed and at rest
void atc_page_timer (void)
{
    atc_machine_t m;
    bool ok = atc_link_get(&m) && m.idle && m.homed;

    if(ok != can_grab) {
        can_grab = ok;
        update_controls();
    }
}

HWND atc_button (const char *text, int id)
{
    return CreateWindowA("BUTTON", text, WS_CHILD | WS_TABSTOP | BS_OWNERDRAW, 0, 0, 0, 0, page, (HMENU)(INT_PTR)id, GetModuleHandleA(NULL), NULL);
}

void atc_page_create (HWND parent)
{
    page = parent;
    // In the order of the Tab key: each row's fields, then its Grab button
    btn_switch = atc_button("Off", ID_SWITCH);
    for(int r = 0; r < R_Rows; r++) {
        for(int i = 0; i < F_Fields; i++)
            if(fields[i].row == r) {
                edits[i] = CreateWindowA("EDIT", "", WS_CHILD | WS_TABSTOP | ES_AUTOHSCROLL, 0, 0, 0, 0, parent,
                                         (HMENU)(INT_PTR)(ID_FIELD + i), GetModuleHandleA(NULL), NULL);
                SendMessageA(edits[i], EM_SETLIMITTEXT, 12, 0);
                SendMessageA(edits[i], WM_SETFONT, (WPARAM)gui_font(false), TRUE);
            }
        for(int i = 0; i < GRABS; i++)
            if(grab_rows[i] == r)
                grabs[i] = atc_button("Grab", ID_GRAB + r);
        if(r == R_Contact)
            btn_help_contact = atc_button("?", ID_HELP_CONTACT);
        if(r == R_Limiter)
            btn_limiter = atc_button("On", ID_LIMITER);
        if(r == R_Section)
            btn_help_sensor = atc_button("?", ID_HELP_SENSOR);
    }
    btn_apply = atc_button("Apply", ID_APPLY);
    btn_revert = atc_button("Revert", ID_REVERT);
    btn_advanced = atc_button("Advanced", ID_OPEN_ADVANCED);
    atc_advanced_create(parent);
}

static void show_main (bool show)
{
    int cmd = show ? SW_SHOW : SW_HIDE;

    visible = show;
    if(show && !dirty)
        load_page();
    for(int i = 0; i < F_Fields; i++)
        ShowWindow(edits[i], cmd);
    for(int i = 0; i < GRABS; i++)
        ShowWindow(grabs[i], cmd);
    HWND others[] = { btn_switch, btn_apply, btn_revert, btn_help_contact, btn_help_sensor, btn_limiter, btn_advanced };
    for(int i = 0; i < 7; i++)
        ShowWindow(others[i], cmd);
    atc_page_timer();
}

void atc_page_show (bool show)
{
    if(advanced)
        atc_advanced_show(show);
    else
        show_main(show);
}
