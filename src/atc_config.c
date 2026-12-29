/*
  atc_config.c - reads and rewrites the tool changer settings (P600.macro)

  Part of GRBL2MACH. GPL-3.0-or-later.
*/

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef WIN32
#include <windows.h>
#else
#include <unistd.h>
#endif

#include "atc_config.h"

bool atc_config_load (atc_config_t *cfg, const char *path)
{
    FILE *f = fopen(path, "rb");
    long size;

    cfg->text = NULL;
    cfg->len = 0;
    if(!f)
        return false;
    if(!fseek(f, 0, SEEK_END) && (size = ftell(f)) >= 0 && size < 1024 * 1024 && !fseek(f, 0, SEEK_SET) &&
       (cfg->text = malloc((size_t)size + 1))) {
        cfg->len = fread(cfg->text, 1, (size_t)size, f);
        cfg->text[cfg->len] = 0;
        if(cfg->len != (size_t)size)
            atc_config_free(cfg);
    }
    fclose(f);

    return cfg->text != NULL;
}

void atc_config_free (atc_config_t *cfg)
{
    free(cfg->text);
    cfg->text = NULL;
    cfg->len = 0;
}

// Finds the line "#<name> = value": start and end of the value (up to a comment or the end of
// the line, trailing blanks left out)
static bool find (const atc_config_t *cfg, const char *name, size_t *from, size_t *to)
{
    size_t n = strlen(name);

    for(const char *line = cfg->text; line && *line; ) {
        const char *p = line + strspn(line, " \t");
        if(!strncmp(p, "#<", 2) && !strncmp(p + 2, name, n) && p[2 + n] == '>') {
            p += n + 3;
            p += strspn(p, " \t");
            if(*p == '=') {
                p++;
                p += strspn(p, " \t");
                const char *end = p + strcspn(p, ";(\r\n");
                while(end > p && (end[-1] == ' ' || end[-1] == '\t'))
                    end--;
                *from = (size_t)(p - cfg->text);
                *to = (size_t)(end - cfg->text);
                return true;
            }
        }
        line = strchr(line, '\n');
        if(line)
            line++;
    }

    return false;
}

bool atc_config_get (const atc_config_t *cfg, const char *name, double *value)
{
    size_t from, to;
    char *end;

    if(!cfg->text || !find(cfg, name, &from, &to) || from == to)
        return false;
    double v = strtod(cfg->text + from, &end);
    if(end != cfg->text + to || !isfinite(v))
        return false;
    *value = v;

    return true;
}

void atc_config_number (char *buf, size_t size, double value)
{
    snprintf(buf, size, "%.3f", value);
    if(strchr(buf, '.')) {
        char *end = buf + strlen(buf);
        while(end[-1] == '0')
            *--end = 0;
        if(end[-1] == '.')
            *--end = 0;
    }
    if(!strcmp(buf, "-0"))
        strcpy(buf, "0");
}

// Replaces the characters from..to
static bool splice (atc_config_t *cfg, size_t from, size_t to, const char *with)
{
    size_t n = strlen(with), len = cfg->len - (to - from) + n;
    char *text = malloc(len + 1);

    if(!text)
        return false;
    memcpy(text, cfg->text, from);
    memcpy(text + from, with, n);
    memcpy(text + from + n, cfg->text + to, cfg->len - to + 1);
    free(cfg->text);
    cfg->text = text;
    cfg->len = len;

    return true;
}

bool atc_config_set (atc_config_t *cfg, const char *name, double value)
{
    size_t from, to;
    char number[40], line[120];
    double old;

    if(!cfg->text)
        return false;
    atc_config_number(number, sizeof(number), value);
    if(find(cfg, name, &from, &to)) {
        if(atc_config_get(cfg, name, &old) && fabs(old - value) < 0.0005)
            return true;
        return splice(cfg, from, to, number);
    }

    // Before the line that tells tc.macro the settings are loaded, else at the top
    const char *eol = strstr(cfg->text, "\r\n") ? "\r\n" : "\n", *at = strstr(cfg->text, "\n#1600");
    snprintf(line, sizeof(line), "#<%s> = %s%s", name, number, eol);
    from = at ? (size_t)(at + 1 - cfg->text) : 0;

    return splice(cfg, from, from, line);
}

bool atc_config_save (const atc_config_t *cfg, const char *path)
{
    char tmp[1100], bak[1100];
    FILE *f;

    if(!cfg->text ||
       snprintf(tmp, sizeof(tmp), "%s.tmp", path) >= (int)sizeof(tmp) ||
       snprintf(bak, sizeof(bak), "%s.bak", path) >= (int)sizeof(bak) || !(f = fopen(tmp, "wb")))
        return false;
    bool ok = fwrite(cfg->text, 1, cfg->len, f) == cfg->len;
    ok = fclose(f) == 0 && ok;
#ifdef WIN32
    if(ok && GetFileAttributesA(path) != INVALID_FILE_ATTRIBUTES)
        ok = CopyFileA(path, bak, FALSE);
    ok = ok && MoveFileExA(tmp, path, MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH);
#else
    if(ok) {
        remove(bak);
        if(link(path, bak)) {}      // no old file: nothing to keep
        ok = rename(tmp, path) == 0;
    }
#endif
    if(!ok)
        remove(tmp);

    return ok;
}
