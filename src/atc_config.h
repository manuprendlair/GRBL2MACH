/*
  atc_config.h - reads and rewrites the tool changer settings (P600.macro)

  Part of GRBL2MACH. GPL-3.0-or-later.

  One setting per line, "#<_atc_name> = value". Only the value of the lines asked for is
  changed: comments, order, line ends and every other line stay as they are.
*/

#ifndef atc_config_h
#define atc_config_h

#include <stdbool.h>
#include <stddef.h>

typedef struct {
    char *text;     // whole file, 0 terminated
    size_t len;
} atc_config_t;

bool atc_config_load (atc_config_t *cfg, const char *path);
void atc_config_free (atc_config_t *cfg);
// name: without the brackets, "_atc_pockets". False if there is no such line or no plain number in it.
bool atc_config_get (const atc_config_t *cfg, const char *name, double *value);
// A missing setting is added before the end of the settings. False: out of memory.
bool atc_config_set (atc_config_t *cfg, const char *name, double value);
// Writes a new file, then puts it in place of the old one, kept as <path>.bak
bool atc_config_save (const atc_config_t *cfg, const char *path);
// "-26.61": at most 3 decimals, no trailing zeros
void atc_config_number (char *buf, size_t size, double value);

#endif
