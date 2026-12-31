/*
  gui_page.h - what the pages of the status window share (Windows)

  Part of GRBL2MACH. GPL-3.0-or-later.

  gui_win.c owns the window, the header and the tabs; a page owns the controls between the tabs
  and the bottom of the window. All of it runs on the window's thread.
*/

#ifndef gui_page_h
#define gui_page_h

#include <stdbool.h>
#include <windows.h>

typedef struct {
    COLORREF bg, surface, surface_down, text, muted, line, warn, red, accent;
    bool dark;
} palette_t;

#define ID_PAGE_ATC     200     // control ids of the tool changer page: 200..299
#define ID_PAGE_PROBING 300     // control ids of the probing page: 300..399

int gui_px (int v);                         // pixels at 96 dpi -> pixels
const palette_t *gui_palette (void);
HFONT gui_font (bool bold);
void gui_text (HDC dc, bool bold, COLORREF col, const char *s, int x, int y, int w, int h, UINT flags);
void gui_fill (HDC dc, int x, int y, int w, int h, COLORREF col);
const char *gui_program_dir (void);         // ends with a backslash
bool gui_sd_dir (char *path, size_t size);  // folder used as the SD card; false until the core has started
bool gui_machine_moving (void);
void gui_restart (void);                    // ends this bridge and starts it again; returns only on a failure

// Tool changer page (gui_atc.c)
void atc_page_create (HWND parent);
void atc_page_show (bool show);
void atc_page_layout (int top, int w, int h);
void atc_page_paint (HDC dc);
void atc_page_theme (void);
void atc_page_timer (void);
void atc_page_command (int id, int code);
bool atc_page_accent (int id);              // button drawn in the accent colour
bool atc_page_unsaved (void);               // values typed and not applied

// Probing page (gui_probing.c)
void probing_page_create (HWND parent);
void probing_page_show (bool show);
void probing_page_layout (int top, int w, int h);
void probing_page_paint (HDC dc);
void probing_page_theme (void);
void probing_page_timer (void);
void probing_page_command (int id, int code);
bool probing_page_accent (int id);
bool probing_page_question (void);          // true once: the user must be asked something, the page is ready to show
bool probing_page_draw (const DRAWITEMSTRUCT *di);  // false: an ordinary button

#endif
