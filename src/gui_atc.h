/*
  gui_atc.h - what the two parts of the tool changer page share (Windows)

  Part of GRBL2MACH. GPL-3.0-or-later.

  gui_atc.c is the page itself, gui_atc_advanced.c what its Advanced button opens.
*/

#ifndef gui_atc_h
#define gui_atc_h

#include "gui_page.h"
#include "atc_config.h"

// Heights deduced from the reference height (the empty spindle touches the nut waiting in its
// pocket) when P600.macro does not say otherwise (mm)
#define ENTRY_ABOVE     5.7     // the nut on the spindle enters its pocket
#define UNSCREW_BELOW   4.3     // the spindle goes down to there to unscrew it

#define ID_ADVANCED     (ID_PAGE_ATC + 50)      // control ids of the advanced part: 250..299
#define ATC_FOOTER_H    56

// Helpers of gui_atc.c
bool atc_sd_path (char *path, size_t size, const char *name);
bool atc_load_settings (atc_config_t *cfg);     // from the SD folder, else the macros shipped with the program
int atc_take (HWND edit, double *value);        // 1: a number, 0: empty, -1: something else
void atc_open_help (const char *anchor);
HWND atc_button (const char *text, int id);
void atc_show_main (void);                      // back from the advanced part

// Sketches: outlines on a 200 x 190 grid, straight lines only
void sk_begin (HDC dc, int x, int y, double scale);
void sk_box (double x, double y, double w, double h, COLORREF fill, COLORREF edge);
void sk_line (double x1, double y1, double x2, double y2, COLORREF col, int style);
void sk_arrow (double x, double y, int dir, COLORREF col);      // tip at x, y; dir 1: pointing down
void sk_label (const char *s, double x, double y, COLORREF col);

// Advanced part (gui_atc_advanced.c)
void atc_advanced_create (HWND parent);
void atc_advanced_show (bool show);
void atc_advanced_layout (int top, int w, int h);
void atc_advanced_paint (HDC dc);
void atc_advanced_theme (void);
void atc_advanced_command (int id, int code);
bool atc_advanced_accent (int id);
bool atc_advanced_unsaved (void);

#endif
