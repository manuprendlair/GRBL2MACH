/*
  gui_atc_advanced.c - advanced settings of the tool changer page (Windows)

  Part of GRBL2MACH. GPL-3.0-or-later.

  Speeds, waits, retries and the heights given from the reference height, all with defaults that
  worked on the prototype. Written to P600.macro like the main settings.
*/

#ifndef _WIN32_WINNT
#define _WIN32_WINNT 0x0A00
#endif
#include <windows.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "gui_atc.h"
#include "atc_link.h"

enum { G_Unload, G_Load, G_Moves, G_Sensor, G_Groups };
enum { K_Number, K_Whole, K_Switch, K_Above, K_Below };     // Above, Below: stored as a height, shown from the reference
enum {
    A_Entry, A_Unscrew, A_UnloadRpm, A_UnloadWait, A_UnloadDwell, A_UnloadRetries,
    A_Travel, A_LoadRpm, A_LoadWait, A_StopWait, A_LoadRetries, A_StopLoose,
    A_SpinAbove, A_Feed, A_XySpeed, A_SafeZ, A_Confirm,
    A_StartZ, A_SeekFeed, A_SetFeed, A_Retract, A_LengthTol, A_EmptyZ, A_Count
};
enum { ID_ITEM = ID_ADVANCED, ID_HELP = ID_ADVANCED + 30, ID_APPLY = ID_ADVANCED + 40, ID_REVERT, ID_DEFAULTS, ID_BACK };

typedef struct {
    const char *setting;
    int group, kind;
    const char *label, *unit;
    double def, min, max;
} item_t;

static const item_t items[A_Count] = {
    [A_Entry]         = { "_atc_entry_z", G_Unload, K_Above, "Nut reaches pocket top", "mm above ref.", ENTRY_ABOVE, 0, 100 },
    [A_Unscrew]       = { "_atc_lock_z", G_Unload, K_Below, "Unscrew down to", "mm below ref.", UNSCREW_BELOW, 0, 50 },
    [A_UnloadRpm]     = { "_atc_unload_rpm", G_Unload, K_Number, "Spindle speed", "rpm", 1500, 1, 60000 },
    [A_UnloadWait]    = { "_atc_unload_spin_wait", G_Unload, K_Number, "Wait for spindle", "s", 3, 0, 60 },
    [A_UnloadDwell]   = { "_atc_unload_dwell", G_Unload, K_Number, "Wait at the bottom", "s", 0, 0, 60 },
    [A_UnloadRetries] = { "_atc_unload_retries", G_Unload, K_Whole, "Retries", "", 0, 0, 10 },
    [A_Travel]        = { "_atc_load_travel", G_Load, K_Number, "Tighten down to", "mm below ref.", 3, 0.1, 50 },
    [A_LoadRpm]       = { "_atc_load_rpm", G_Load, K_Number, "Spindle speed", "rpm", 1500, 1, 60000 },
    [A_LoadWait]      = { "_atc_load_spin_wait", G_Load, K_Number, "Wait for spindle", "s", 3, 0, 60 },
    [A_StopWait]      = { "_atc_load_stop_wait", G_Load, K_Number, "Wait after spindle stop", "s", 1, 0, 60 },
    [A_LoadRetries]   = { "_atc_load_retries", G_Load, K_Whole, "Retries", "", 2, 0, 10 },
    [A_StopLoose]     = { "_atc_no_trip_pause", G_Load, K_Switch, "Stop if tool not tight", "", 1, 0, 1 },
    [A_SpinAbove]     = { "_atc_spin_above", G_Moves, K_Number, "Spindle starts above", "mm", 5, 0, 100 },
    [A_Feed]          = { "_atc_feed", G_Moves, K_Number, "Z feed to tool", "mm/min", 850, 1, 10000 },
    [A_XySpeed]       = { "_atc_xy_speed", G_Moves, K_Number, "X Y speed to ATC", "% of rapid", 95, 1, 100 },
    [A_SafeZ]         = { "_atc_safe_z", G_Moves, K_Number, "Safe Z", "mm, 0 = top", 0, -500, 0 },
    [A_Confirm]       = { "_atc_confirm", G_Moves, K_Switch, "Pause after each change", "", 0, 0, 1 },
    [A_StartZ]        = { "_atc_measure_start_z", G_Sensor, K_Number, "Probing starts at Z", "mm, 0 = top", 0, -500, 0 },
    [A_SeekFeed]      = { "_atc_seek_feed", G_Sensor, K_Number, "First touch", "mm/min", 300, 1, 5000 },
    [A_SetFeed]       = { "_atc_set_feed", G_Sensor, K_Number, "Second touch", "mm/min", 40, 1, 5000 },
    [A_Retract]       = { "_atc_retract_dist", G_Sensor, K_Number, "Retract between them", "mm", 2, 0.1, 50 },
    [A_LengthTol]     = { "_atc_length_tol", G_Sensor, K_Number, "Alarm on length change", "mm, 0 = off", 0, 0, 50 },
    [A_EmptyZ]        = { "_atc_empty_z", G_Sensor, K_Number, "Bare spindle (no nut) Z", "mm, 0 = never", 0, -500, 0 },
};
static const char *const group_names[G_Groups] = { "Unloading", "Loading", "Moves", "Tool length sensor" };
static const char *const anchors[G_Groups] = { "advanced-unloading", "advanced-loading", "advanced-moves", "advanced-sensor" };

// Layout, in pixels at 96 dpi: two columns of groups, then the sketch
#define MARGIN      20
#define ROW_H       26
#define COLUMN_W    348
#define FIELD_X     170     // in a column
#define FIELD_W     64
#define FIELD_H     22
#define SKETCH_X    (MARGIN + 2 * COLUMN_W + 4)
#define SKETCH_W    230
#define WINDOW_W    (SKETCH_X + SKETCH_W + MARGIN + 16)

static HWND page, controls[A_Count], helps[G_Groups], btn_apply, btn_revert, btn_defaults, btn_back;
static bool visible, loading, dirty, limiter, switches[A_Count];
static int top, width, height, active = -1;
static double reference;        // _atc_thread_z in use, 0 = not set
static char message[240];
static enum { Msg_Info, Msg_Good, Msg_Bad } message_kind;

static void say (int kind, const char *text)
{
    message_kind = kind;
    snprintf(message, sizeof(message), "%s", text);
    if(visible)
        InvalidateRect(page, NULL, FALSE);
}

static int column (int group)
{
    return group >= G_Moves;
}

// Row in its column: a title row, then the settings of the group
static int row_of (int group, int item)
{
    int row = 0;

    for(int g = column(group) * G_Moves; g < group; g++) {
        row++;
        for(int i = 0; i < A_Count; i++)
            row += items[i].group == g;
    }
    if(item < 0)
        return row;
    for(int i = 0; i <= item; i++)
        row += items[i].group == group;

    return row;
}

static int column_x (int group)
{
    return gui_px(MARGIN + column(group) * COLUMN_W);
}

static int row_y (int row)
{
    return top + gui_px(4 + row * ROW_H);
}

static void put (int item, double value)
{
    char text[40];

    if(items[item].kind == K_Switch) {
        switches[item] = value != 0;
        SetWindowTextA(controls[item], switches[item] ? "On" : "Off");
    } else {
        atc_config_number(text, sizeof(text), value);
        SetWindowTextA(controls[item], text);
    }
}

static void update_controls (void)
{
    EnableWindow(controls[A_StopLoose], limiter);
    InvalidateRect(controls[A_StopLoose], NULL, FALSE);
    EnableWindow(btn_apply, dirty);
    EnableWindow(btn_revert, dirty);
}

static void load_part (void)
{
    atc_config_t cfg;
    double v;
    bool ok = atc_load_settings(&cfg);

    loading = true;
    reference = 0;
    limiter = true;
    if(ok) {
        atc_config_get(&cfg, "_atc_thread_z", &reference);
        if(atc_config_get(&cfg, "_atc_limiter", &v))
            limiter = v == 1;
    }
    for(int i = 0; i < A_Count; i++) {
        double value = items[i].def;
        if(ok && atc_config_get(&cfg, items[i].setting, &v)) {
            if(items[i].kind != K_Above && items[i].kind != K_Below)
                value = v;
            else if(reference != 0 && v != 0)
                value = items[i].kind == K_Above ? v - reference : reference - v;
        }
        put(i, value);
    }
    if(ok)
        atc_config_free(&cfg);
    dirty = loading = false;
    if(!ok)
        say(Msg_Bad, "P600.macro not found, neither in the SD folder nor in macros\\atc.");
    else
        say(Msg_Info, reference == 0 ? "Fill in the main settings first: the heights here are given from them." : "");
    update_controls();
}

static bool refuse (int item, const char *text)
{
    say(Msg_Bad, text);
    if(item >= 0) {
        SetFocus(controls[item]);
        SendMessageA(controls[item], EM_SETSEL, 0, -1);
    }

    return false;
}

static bool apply (void)
{
    double v[A_Count], nut = 0;
    char text[200], a[40], b[40], path[MAX_PATH * 2];
    atc_machine_t m;
    atc_config_t cfg;

    if(reference == 0)
        return refuse(-1, "Fill in the main settings and apply them first.");
    for(int i = 0; i < A_Count; i++) {
        const item_t *it = &items[i];
        if(it->kind == K_Switch) {
            v[i] = switches[i];
            continue;
        }
        if(atc_take(controls[i], &v[i]) != 1 || v[i] < it->min || v[i] > it->max || (it->kind == K_Whole && v[i] != floor(v[i]))) {
            atc_config_number(a, sizeof(a), it->min);
            atc_config_number(b, sizeof(b), it->max);
            snprintf(text, sizeof(text), "%s, %s: a %snumber from %s to %s is needed.", group_names[it->group], it->label,
                     it->kind == K_Whole ? "whole " : "", a, b);
            return refuse(i, text);
        }
    }

    // Heights of the spindle, from the lowest to the highest
    double entry = reference + v[A_Entry], unscrew = reference - v[A_Unscrew], low = fmin(unscrew, reference - v[A_Travel]);
    double high = entry + v[A_SpinAbove];
    if(v[A_SafeZ] < high) {
        snprintf(text, sizeof(text), "Safe Z must be above the height where the spindle starts (%.1f).", high);
        return refuse(high > 0 ? A_SpinAbove : A_SafeZ, text);
    }
    if(atc_link_get(&m) && m.homed) {
        if(low < m.min[2] - 0.01 || high > m.max[2] + 0.01) {
            snprintf(text, sizeof(text), "These heights need Z from %.1f to %.1f, the travel is %.1f to %.1f.", low, high, m.min[2], m.max[2]);
            return refuse(low < m.min[2] - 0.01 ? (unscrew < reference - v[A_Travel] ? A_Unscrew : A_Travel) : A_SpinAbove, text);
        }
        for(int k = 0; k < 2; k++) {
            int i = k ? A_StartZ : A_SafeZ;
            if(v[i] < m.min[2]) {
                snprintf(text, sizeof(text), "%s is below the travel (%.1f).", items[i].label, m.min[2]);
                return refuse(i, text);
            }
        }
    }
    if(gui_machine_moving())
        return refuse(-1, "The machine is moving: apply once it is at rest.");
    if(!atc_load_settings(&cfg))
        return refuse(-1, "P600.macro cannot be read.");
    atc_config_get(&cfg, "_atc_nut_z", &nut);
    if(nut != 0 && v[A_StartZ] <= nut) {
        atc_config_free(&cfg);
        return refuse(A_StartZ, "Probing must start above the height where the nut touches the sensor.");
    }

    bool ok = true;
    for(int i = 0; i < A_Count; i++)
        ok = ok && atc_config_set(&cfg, items[i].setting, i == A_Entry ? entry : i == A_Unscrew ? unscrew : v[i]);
    ok = ok && atc_sd_path(path, sizeof(path), "P600.macro") && atc_config_save(&cfg, path);
    atc_config_free(&cfg);
    if(!ok)
        return refuse(-1, "P600.macro could not be written in the SD folder.");
    atc_link_reload();
    printf("[atc] advanced settings applied: nut entry %.3f, unscrew %.3f\n", entry, unscrew);
    load_part();
    say(Msg_Good, "Applied: used from the next tool change.");

    return true;
}

static void changed (const char *text)
{
    dirty = true;
    say(Msg_Info, text);
    update_controls();
}

static void load_defaults (void)
{
    loading = true;
    for(int i = 0; i < A_Count; i++)
        put(i, items[i].def);
    loading = false;
    changed("Default values: press Apply to use them, Revert to go back.");
}

void atc_advanced_command (int id, int code)
{
    if(id >= ID_ITEM && id < ID_ITEM + A_Count) {
        int item = id - ID_ITEM;
        if(items[item].kind == K_Switch) {
            if(code == BN_CLICKED) {
                put(item, !switches[item]);
                InvalidateRect(controls[item], NULL, FALSE);
                changed("Not applied yet.");
            }
        } else if(code == EN_CHANGE && !loading)
            changed("Not applied yet.");
        else if(code == EN_SETFOCUS || code == EN_KILLFOCUS) {
            if(code == EN_SETFOCUS)
                active = item;
            InvalidateRect(page, NULL, FALSE);
        }
        return;
    }
    if(code != BN_CLICKED)
        return;
    if(id >= ID_HELP && id < ID_HELP + G_Groups)
        atc_open_help(anchors[id - ID_HELP]);
    else switch(id) {
        case ID_APPLY: apply(); break;
        case ID_REVERT: load_part(); break;
        case ID_DEFAULTS: load_defaults(); break;
        case ID_BACK: atc_show_main(); break;
    }
}

bool atc_advanced_accent (int id)
{
    if(id >= ID_ITEM && id < ID_ITEM + A_Count)
        return items[id - ID_ITEM].kind == K_Switch && switches[id - ID_ITEM] && IsWindowEnabled(controls[id - ID_ITEM]);

    return id == ID_APPLY && dirty;
}

bool atc_advanced_unsaved (void)
{
    return dirty;
}

/* --- Sketch ------------------------------------------------------------------------------------- */

// Heights of the spindle nose around the pocket; the one of the field being edited is in colour
static void paint_sketch (HDC dc, const palette_t *p)
{
    enum { H_Start, H_Entry, H_Reference, H_Tighten, H_Unscrew, H_Heights };
    static const double at[H_Heights] = { 36, 66, 90, 112, 130 };
    static const char *const names[H_Heights] = { "start", "pocket top", "reference", "tighten", "unscrew" };
    static const char *const captions[H_Heights] = {
        "The spindle starts turning here, before it goes down (unloading; when loading, as far above the reference).",
        "Unloading: the nut on the spindle reaches the top of its pocket.",
        "Reference height: the empty spindle just touches the nut in its pocket (main settings).",
        "Loading: lowest point, if the limiter switch does not trip before.",
        "Unloading: the spindle goes down to here, turning in reverse."
    };
    int h = active == A_SpinAbove ? H_Start : active == A_Entry ? H_Entry : active == A_Travel ? H_Tighten :
            active == A_Unscrew ? H_Unscrew : H_Reference;
    bool carries = h == H_Start || h == H_Entry || h == H_Unscrew;
    double tip = at[h], entry = 0, z = reference, v = 0;
    char text[260];

    if(width < gui_px(SKETCH_X + SKETCH_W))
        return;
    sk_begin(dc, gui_px(SKETCH_X), row_y(1), gui_px(100) / 100.0);
    sk_box(20, 98, 90, 76, p->bg, p->muted);                        // pocket
    if(!carries)
        sk_box(38, 90, 54, 44, p->surface_down, p->muted);          // the nut waits in it
    sk_box(50, tip - 34, 30, 34, p->surface, p->muted);             // threaded nose
    sk_box(40, tip - 62, 50, 28, p->surface, p->muted);             // spindle
    if(carries)
        sk_box(38, tip - 12, 54, 44, p->surface_down, p->muted);    // the nut is on it
    for(int i = 0; i < H_Heights; i++) {
        COLORREF col = i == h ? p->accent : p->muted;
        sk_line(i == h ? 10 : 112, at[i], 134, at[i], col, i == h ? PS_SOLID : PS_DOT);
        sk_label(names[i], 138, at[i], col);
    }
    if(h != H_Reference) {
        int from = h == H_Start ? H_Entry : H_Reference;            // what the field is counted from
        sk_line(126, at[from], 126, at[h], p->accent, PS_SOLID);
        sk_arrow(126, at[h], at[h] > at[from] ? 1 : -1, p->accent);
    }

    int known = reference != 0;
    if(h == H_Entry || h == H_Start)
        known = known && atc_take(controls[A_Entry], &entry) == 1;
    if(h == H_Entry)
        z = reference + entry;
    else if(h == H_Start && known && (known = atc_take(controls[A_SpinAbove], &v) == 1))
        z = reference + entry + v;
    else if((h == H_Tighten || h == H_Unscrew) && known && (known = atc_take(controls[active], &v) == 1))
        z = reference - v;
    int n = snprintf(text, sizeof(text), "%s", captions[h]);
    if(known)
        snprintf(text + n, sizeof(text) - (size_t)n, "\n\nSpindle at Z %.2f", z);
    RECT r = { gui_px(SKETCH_X), row_y(1) + gui_px(184), gui_px(SKETCH_X + SKETCH_W), row_y(1) + gui_px(310) };
    SelectObject(dc, gui_font(false));
    SetTextColor(dc, p->muted);
    DrawTextA(dc, text, -1, &r, DT_WORDBREAK | DT_NOPREFIX);
}

/* --- Page --------------------------------------------------------------------------------------- */

void atc_advanced_paint (HDC dc)
{
    const palette_t *p = gui_palette();

    for(int g = 0; g < G_Groups; g++)
        gui_text(dc, true, p->text, group_names[g], column_x(g), row_y(row_of(g, -1)), gui_px(200), gui_px(ROW_H), 0);
    for(int i = 0; i < A_Count; i++) {
        const item_t *it = &items[i];
        int x = column_x(it->group), y = row_y(row_of(it->group, i));
        gui_text(dc, false, i == A_StopLoose && !limiter ? p->line : p->muted, it->label, x, y, gui_px(FIELD_X - 4), gui_px(ROW_H), 0);
        gui_text(dc, false, p->muted, it->unit, x + gui_px(FIELD_X + FIELD_W + 8), y, gui_px(96), gui_px(ROW_H), 0);
        if(it->kind == K_Switch)
            continue;
        int fx = x + gui_px(FIELD_X), fy = y + gui_px((ROW_H - FIELD_H) / 2);
        gui_fill(dc, fx, fy, gui_px(FIELD_W), gui_px(FIELD_H), GetFocus() == controls[i] ? p->accent : p->line);
        gui_fill(dc, fx + 1, fy + 1, gui_px(FIELD_W) - 2, gui_px(FIELD_H) - 2, p->surface);
    }
    paint_sketch(dc, p);
    gui_text(dc, false, message_kind == Msg_Bad ? p->red : message_kind == Msg_Good ? p->accent : p->muted, message,
             gui_px(MARGIN), height - gui_px(ATC_FOOTER_H + 20), width - gui_px(2 * MARGIN), gui_px(22), DT_END_ELLIPSIS);
}

void atc_advanced_layout (int page_top, int w, int h)
{
    int text_h = gui_px(17), bh = gui_px(FIELD_H), by = h - gui_px(ATC_FOOTER_H) + gui_px((ATC_FOOTER_H - 30) / 2);

    top = page_top;
    width = w;
    height = h;
    for(int i = 0; i < A_Count; i++) {
        int x = column_x(items[i].group) + gui_px(FIELD_X), y = row_y(row_of(items[i].group, i));
        if(items[i].kind == K_Switch)
            MoveWindow(controls[i], x, y + gui_px((ROW_H - FIELD_H) / 2), gui_px(FIELD_W), bh, TRUE);
        else
            MoveWindow(controls[i], x + gui_px(6), y + (gui_px(ROW_H) - text_h) / 2, gui_px(FIELD_W - 12), text_h, TRUE);
    }
    for(int g = 0; g < G_Groups; g++)
        MoveWindow(helps[g], column_x(g) + gui_px(FIELD_X + FIELD_W + 8), row_y(row_of(g, -1)) + gui_px((ROW_H - FIELD_H) / 2), bh, bh, TRUE);
    MoveWindow(btn_apply, gui_px(MARGIN), by, gui_px(100), gui_px(30), TRUE);
    MoveWindow(btn_revert, gui_px(MARGIN + 108), by, gui_px(100), gui_px(30), TRUE);
    MoveWindow(btn_defaults, gui_px(MARGIN + 216), by, gui_px(100), gui_px(30), TRUE);
    MoveWindow(btn_back, w - gui_px(MARGIN + 120), by, gui_px(120), gui_px(30), TRUE);
}

void atc_advanced_theme (void)
{
    for(int i = 0; i < A_Count; i++)
        InvalidateRect(controls[i], NULL, TRUE);
}

void atc_advanced_create (HWND parent)
{
    page = parent;
    // In the order of the Tab key
    for(int i = 0; i < A_Count; i++) {
        if(!i || items[i].group != items[i - 1].group)
            helps[items[i].group] = atc_button("?", ID_HELP + items[i].group);
        if(items[i].kind == K_Switch)
            controls[i] = atc_button("Off", ID_ITEM + i);
        else {
            controls[i] = CreateWindowA("EDIT", "", WS_CHILD | WS_TABSTOP | ES_AUTOHSCROLL, 0, 0, 0, 0, parent,
                                        (HMENU)(INT_PTR)(ID_ITEM + i), GetModuleHandleA(NULL), NULL);
            SendMessageA(controls[i], EM_SETLIMITTEXT, 12, 0);
            SendMessageA(controls[i], WM_SETFONT, (WPARAM)gui_font(false), TRUE);
        }
    }
    btn_apply = atc_button("Apply", ID_APPLY);
    btn_revert = atc_button("Revert", ID_REVERT);
    btn_defaults = atc_button("Defaults", ID_DEFAULTS);
    btn_back = atc_button("Main settings", ID_BACK);
}

// Room for the sketch: the window is made wider when the screen allows it
static void widen (void)
{
    MONITORINFO mi = { .cbSize = sizeof(mi) };
    RECT r;
    int w = gui_px(WINDOW_W);

    if(IsZoomed(page) || IsIconic(page) || !GetWindowRect(page, &r) || r.right - r.left >= w ||
       !GetMonitorInfoA(MonitorFromWindow(page, MONITOR_DEFAULTTONEAREST), &mi) || mi.rcWork.right - mi.rcWork.left < w)
        return;
    int x = max(mi.rcWork.left, min(r.left, mi.rcWork.right - w));
    SetWindowPos(page, NULL, x, r.top, w, r.bottom - r.top, SWP_NOZORDER | SWP_NOACTIVATE);
}

void atc_advanced_show (bool show)
{
    int cmd = show ? SW_SHOW : SW_HIDE;
    HWND others[] = { btn_apply, btn_revert, btn_defaults, btn_back };

    visible = show;
    if(show) {
        active = -1;
        if(!dirty)
            load_part();
        widen();
    }
    for(int i = 0; i < A_Count; i++)
        ShowWindow(controls[i], cmd);
    for(int g = 0; g < G_Groups; g++)
        ShowWindow(helps[g], cmd);
    for(int i = 0; i < 4; i++)
        ShowWindow(others[i], cmd);
}
