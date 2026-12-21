/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

/*
 * Global settings: defaults, text file parser and writer, shared and BT task
 * copies. See cfg.h for the file format.
 */

#include <exec/types.h>
#include <exec/execbase.h>
#include <dos/dos.h>
#include <proto/exec.h>
#include <proto/dos.h>

#include "dev.h"
#include "libc_min.h"

static struct BTConfig   cfg_shared;       /* any task, Forbid                 */
static struct BTConfig   cfg_task;         /* BT task view                     */
static struct CfgStartOpts cfg_opts;
static BOOL              cfg_inited;

#define PATH_ENV      BT_ENV_DIR "/" BT_SETTINGS_FILE
#define PATH_ENVARC   BT_ENVARC_DIR "/" BT_SETTINGS_FILE
#define PATH_OPTS     BT_ENV_DIR "/" BT_START_OPTS_FILE

/* ---- helpers ------------------------------------------------------------ */

static void ensure_init(void)
{
    if (!cfg_inited) {
        cfg_defaults(&cfg_shared);
        cfg_task = cfg_shared;
        cfg_inited = TRUE;
    }
}

static BOOL is_process(void)
{
    return FindTask(NULL)->tc_Node.ln_Type == NT_PROCESS;
}

static int lower(int c)
{
    return (c >= 'A' && c <= 'Z') ? c + 32 : c;
}

static BOOL ieq(const char *a, const char *b)
{
    while (*a && *b) {
        if (lower((UBYTE)*a) != lower((UBYTE)*b))
            return FALSE;
        a++;
        b++;
    }
    return *a == *b;
}

static void copy_str(char *dst, const char *src, ULONG size)
{
    ULONG n = strlen(src);

    if (n >= size)
        n = size - 1;
    memcpy(dst, src, n);
    dst[n] = 0;
}

/* Decimal, 0x hex or $ hex. */
static BOOL parse_num(const char *s, ULONG *out)
{
    ULONG v = 0;
    unsigned base = 10;
    BOOL any = FALSE;

    if (*s == '$') {
        base = 16;
        s++;
    } else if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        base = 16;
        s += 2;
    }
    for (; *s; s++) {
        unsigned d;

        if (*s >= '0' && *s <= '9') d = (unsigned)(*s - '0');
        else if (base == 16 && lower((UBYTE)*s) >= 'a' && lower((UBYTE)*s) <= 'f')
            d = (unsigned)(lower((UBYTE)*s) - 'a' + 10);
        else
            return FALSE;
        v = v * base + d;
        any = TRUE;
    }
    if (!any)
        return FALSE;
    *out = v;
    return TRUE;
}

static BOOL parse_signed(const char *s, LONG *out)
{
    BOOL neg = FALSE;
    ULONG v;

    if (*s == '-') {
        neg = TRUE;
        s++;
    }
    if (!parse_num(s, &v))
        return FALSE;
    *out = neg ? -(LONG)v : (LONG)v;
    return TRUE;
}

static char *trim(char *s)
{
    char *e;

    while (*s == ' ' || *s == '\t')
        s++;
    e = s + strlen(s);
    while (e > s && (e[-1] == ' ' || e[-1] == '\t' || e[-1] == '\n' || e[-1] == '\r'))
        e--;
    *e = 0;
    return s;
}

/* Removes a comment: '#' at the start or after white space. */
static void cut_comment(char *line)
{
    char *s;

    for (s = line; *s; s++) {
        if (*s == '#' && (s == line || s[-1] == ' ' || s[-1] == '\t')) {
            *s = 0;
            break;
        }
    }
}

/* ---- enumerations ------------------------------------------------------- */

struct EnumName {
    const char *name;
    UBYTE       value;
};

static const struct EnumName en_scan[] = {
    { "OFF", BTSCAN_OFF }, { "CONNECTABLE", BTSCAN_CONNECTABLE },
    { "VISIBLE", BTSCAN_VISIBLE }, { NULL, 0 }
};
static const struct EnumName en_pairing[] = {
    { "ASK", BTPAIRMODE_ASK }, { "AUTO", BTPAIRMODE_AUTO }, { NULL, 0 }
};
static const struct EnumName en_quality[] = {
    { "LOW", BTAQ_LOW }, { "STANDARD", BTAQ_STANDARD }, { "HIGH", BTAQ_HIGH }, { NULL, 0 }
};
static const struct EnumName en_transport[] = {
    { "AUTO", BTTRANS_AUTO }, { "POLL", BTTRANS_POLL }, { "IRQ", BTTRANS_IRQ },
    { "DMA", BTTRANS_DMA }, { NULL, 0 }
};
static const struct EnumName en_loglevel[] = {
    { "ERROR", BTLOG_ERROR }, { "WARN", BTLOG_WARN }, { "INFO", BTLOG_INFO },
    { "DEBUG", BTLOG_DEBUG }, { NULL, 0 }
};
static const struct EnumName en_padmode[] = {
    { "MERGE", BTPP_MERGE }, { "REPLACE", BTPP_REPLACE }, { NULL, 0 }
};

static BOOL enum_parse(const struct EnumName *t, const char *s, UBYTE *out)
{
    for (; t->name; t++) {
        if (ieq(t->name, s)) {
            *out = t->value;
            return TRUE;
        }
    }
    return FALSE;
}

static const char *enum_name(const struct EnumName *t, UBYTE v)
{
    for (; t->name; t++)
        if (t->value == v)
            return t->name;
    return t->name ? t->name : "?";
}

/* ---- defaults and validation -------------------------------------------- */

void cfg_defaults(struct BTConfig *c)
{
    memset(c, 0, sizeof(*c));
    c->bc_Version = BTCONFIG_VERSION;
    c->bc_Size = sizeof(*c);
    copy_str(c->bc_Name, BT_DEFAULT_NAME, sizeof(c->bc_Name));
    c->bc_ScanMode = BTSCAN_CONNECTABLE;
    c->bc_AutoReconnect = 1;
    c->bc_VisibleTimeout = BT_DEFAULT_VISIBLE_S;
    c->bc_RebootKeys = 1;
    c->bc_PadPatch = 0;
    c->bc_MouseSpeed = CFG_DEFAULT_MOUSESPEED;
    c->bc_PairingMode = BTPAIRMODE_ASK;
    c->bc_LegacyPin = 1;
    c->bc_AudioQuality = BTAQ_HIGH;
    c->bc_Wideband = 1;
    c->bc_Transport = BTTRANS_AUTO;
    c->bc_LogLevel = CFG_DEFAULT_LOGLEVEL;
    c->bc_Snoop = 0;
    c->bc_TaskPri = BT_TASK_PRI_DEFAULT;
    c->bc_Baud = 0;
    copy_str(c->bc_SnoopFile, BT_SNOOP_DEFAULT, sizeof(c->bc_SnoopFile));
    c->bc_PadSlotPort[0] = 1;
    c->bc_PadSlotPort[1] = 0;
    c->bc_PadSlotPort[2] = 2;
    c->bc_PadSlotPort[3] = 3;
    c->bc_KeyRepeat = 1;
    c->bc_SerialService = 1;
}

static BOOL clamp_u8(UBYTE *v, UBYTE max, UBYTE def)
{
    if (*v > max) {
        *v = def;
        return TRUE;
    }
    return FALSE;
}

BOOL cfg_validate(struct BTConfig *c)
{
    BOOL ch = FALSE;
    ULONG i;
    UBYTE *b;

    if (c->bc_Version != BTCONFIG_VERSION || c->bc_Size != sizeof(*c)) {
        c->bc_Version = BTCONFIG_VERSION;
        c->bc_Size = sizeof(*c);
        ch = TRUE;
    }
    if (memchr(c->bc_Name, 0, sizeof(c->bc_Name)) == NULL) {
        c->bc_Name[sizeof(c->bc_Name) - 1] = 0;
        ch = TRUE;
    }
    if (c->bc_Name[0] == 0) {
        copy_str(c->bc_Name, BT_DEFAULT_NAME, sizeof(c->bc_Name));
        ch = TRUE;
    }
    ch |= clamp_u8(&c->bc_ScanMode, BTSCAN_VISIBLE, BTSCAN_CONNECTABLE);
    if (c->bc_VisibleTimeout > BT_MAX_VISIBLE_S) {
        c->bc_VisibleTimeout = BT_MAX_VISIBLE_S;
        ch = TRUE;
    }
    if (c->bc_MouseSpeed < CFG_MOUSESPEED_MIN) {
        c->bc_MouseSpeed = CFG_MOUSESPEED_MIN;
        ch = TRUE;
    } else if (c->bc_MouseSpeed > CFG_MOUSESPEED_MAX) {
        c->bc_MouseSpeed = CFG_MOUSESPEED_MAX;
        ch = TRUE;
    }
    ch |= clamp_u8(&c->bc_AutoReconnect, 1, 1);
    ch |= clamp_u8(&c->bc_RebootKeys, 1, 1);
    ch |= clamp_u8(&c->bc_PadPatch, 1, 0);
    ch |= clamp_u8(&c->bc_PairingMode, BTPAIRMODE_AUTO, BTPAIRMODE_ASK);
    ch |= clamp_u8(&c->bc_LegacyPin, 1, 1);
    ch |= clamp_u8(&c->bc_AudioQuality, BTAQ_LOW, BTAQ_HIGH);
    ch |= clamp_u8(&c->bc_Wideband, 1, 1);
    ch |= clamp_u8(&c->bc_Transport, BTTRANS_DMA, BTTRANS_AUTO);
    ch |= clamp_u8(&c->bc_LogLevel, BTLOG_DEBUG, BTLOG_DEBUG);
    ch |= clamp_u8(&c->bc_Snoop, 1, 0);
    ch |= clamp_u8(&c->bc_KeyRepeat, 1, 1);
    ch |= clamp_u8(&c->bc_SerialService, 1, 1);
    if (c->bc_TaskPri < BT_TASK_PRI_MIN) {
        c->bc_TaskPri = BT_TASK_PRI_MIN;
        ch = TRUE;
    } else if (c->bc_TaskPri > BT_TASK_PRI_MAX) {
        c->bc_TaskPri = BT_TASK_PRI_MAX;
        ch = TRUE;
    }
    if (c->bc_Baud > 3000000UL) {
        c->bc_Baud = 3000000UL;
        ch = TRUE;
    } else if (c->bc_Baud != 0 && c->bc_Baud < 115200UL) {
        c->bc_Baud = 115200UL;
        ch = TRUE;
    }
    if (memchr(c->bc_SnoopFile, 0, sizeof(c->bc_SnoopFile)) == NULL) {
        c->bc_SnoopFile[sizeof(c->bc_SnoopFile) - 1] = 0;
        ch = TRUE;
    }
    if (c->bc_SnoopFile[0] == 0) {
        copy_str(c->bc_SnoopFile, BT_SNOOP_DEFAULT, sizeof(c->bc_SnoopFile));
        ch = TRUE;
    }
    for (i = 0; i < 4; i++) {
        if (c->bc_PadSlotPort[i] > 3 && c->bc_PadSlotPort[i] != BTPAD_PORT_NONE) {
            c->bc_PadSlotPort[i] = BTPAD_PORT_NONE;
            ch = TRUE;
        }
        ch |= clamp_u8(&c->bc_PadPortMode[i], BTPP_REPLACE, BTPP_MERGE);
    }
    if (c->bc_Pad[0] || c->bc_Pad[1]) {
        c->bc_Pad[0] = c->bc_Pad[1] = 0;
        ch = TRUE;
    }
    b = c->bc_Reserved;
    for (i = 0; i < sizeof(c->bc_Reserved); i++) {
        if (b[i]) {
            b[i] = 0;
            ch = TRUE;
        }
    }
    return ch;
}

/* ---- file parsing ------------------------------------------------------- */

static BOOL parse_list4(const char *val, UBYTE out[4], const struct EnumName *names, BOOL allow_none)
{
    char buf[64];
    char *p, *tok;
    int n = 0;
    UBYTE res[4];

    copy_str(buf, val, sizeof(buf));
    p = buf;
    while (n < 4) {
        char *comma = strchr(p, ',');
        ULONG num;

        if (comma)
            *comma = 0;
        tok = trim(p);
        if (names && enum_parse(names, tok, &res[n])) {
        } else if (allow_none && ieq(tok, "NONE")) {
            res[n] = BTPAD_PORT_NONE;
        } else if (parse_num(tok, &num) && num <= 255) {
            res[n] = (UBYTE)num;
        } else {
            return FALSE;
        }
        n++;
        if (!comma)
            break;
        p = comma + 1;
    }
    if (n != 4)
        return FALSE;
    memcpy(out, res, 4);
    return TRUE;
}

static BOOL apply_kv(struct BTConfig *c, const char *key, const char *val)
{
    ULONG n;
    LONG sn;
    UBYTE e;

    if (ieq(key, "VERSION"))
        return parse_num(val, &n) && n == BTCONFIG_VERSION;
    if (ieq(key, "NAME")) {
        if (!*val)
            return FALSE;
        copy_str(c->bc_Name, val, sizeof(c->bc_Name));
        return TRUE;
    }
    if (ieq(key, "SCAN")) {
        if (!enum_parse(en_scan, val, &e)) return FALSE;
        c->bc_ScanMode = e;
        return TRUE;
    }
    if (ieq(key, "VISIBLETIMEOUT")) {
        if (!parse_num(val, &n)) return FALSE;
        c->bc_VisibleTimeout = n > 0xFFFF ? 0xFFFF : (UWORD)n;
        return TRUE;
    }
    if (ieq(key, "AUTORECONNECT")) { if (!parse_num(val, &n)) return FALSE; c->bc_AutoReconnect = n != 0; return TRUE; }
    if (ieq(key, "REBOOTKEYS"))    { if (!parse_num(val, &n)) return FALSE; c->bc_RebootKeys = n != 0; return TRUE; }
    if (ieq(key, "PADPATCH"))      { if (!parse_num(val, &n)) return FALSE; c->bc_PadPatch = n != 0; return TRUE; }
    if (ieq(key, "KEYREPEAT"))     { if (!parse_num(val, &n)) return FALSE; c->bc_KeyRepeat = n != 0; return TRUE; }
    if (ieq(key, "LEGACYPIN"))     { if (!parse_num(val, &n)) return FALSE; c->bc_LegacyPin = n != 0; return TRUE; }
    if (ieq(key, "WIDEBAND"))      { if (!parse_num(val, &n)) return FALSE; c->bc_Wideband = n != 0; return TRUE; }
    if (ieq(key, "SNOOP"))         { if (!parse_num(val, &n)) return FALSE; c->bc_Snoop = n != 0; return TRUE; }
    if (ieq(key, "SERIALSERVICE")) { if (!parse_num(val, &n)) return FALSE; c->bc_SerialService = n != 0; return TRUE; }
    if (ieq(key, "MOUSESPEED")) {
        if (!parse_num(val, &n)) return FALSE;
        c->bc_MouseSpeed = n > 0xFFFF ? 0xFFFF : (UWORD)n;
        return TRUE;
    }
    if (ieq(key, "PADPORTS"))
        return parse_list4(val, c->bc_PadSlotPort, NULL, TRUE);
    if (ieq(key, "PADMODES"))
        return parse_list4(val, c->bc_PadPortMode, en_padmode, FALSE);
    if (ieq(key, "PAIRING")) {
        if (!enum_parse(en_pairing, val, &e)) return FALSE;
        c->bc_PairingMode = e;
        return TRUE;
    }
    if (ieq(key, "AUDIOQUALITY")) {
        if (!enum_parse(en_quality, val, &e)) return FALSE;
        c->bc_AudioQuality = e;
        return TRUE;
    }
    if (ieq(key, "TRANSPORT")) {
        if (!enum_parse(en_transport, val, &e)) return FALSE;
        c->bc_Transport = e;
        return TRUE;
    }
    if (ieq(key, "LOGLEVEL")) {
        if (!enum_parse(en_loglevel, val, &e)) return FALSE;
        c->bc_LogLevel = e;
        return TRUE;
    }
    if (ieq(key, "BAUD")) {
        if (!parse_num(val, &n)) return FALSE;
        c->bc_Baud = n;
        return TRUE;
    }
    if (ieq(key, "SNOOPFILE")) {
        if (!*val) return FALSE;
        copy_str(c->bc_SnoopFile, val, sizeof(c->bc_SnoopFile));
        return TRUE;
    }
    if (ieq(key, "TASKPRI")) {
        if (!parse_signed(val, &sn)) return FALSE;
        c->bc_TaskPri = sn < -128 ? -128 : (sn > 127 ? 127 : (BYTE)sn);
        return TRUE;
    }
    BT_LOG(BTLOG_WARN, BTMOD_CFG, "unknown setting %s ignored", key);
    return TRUE;
}

BTErr cfg_read_file(CONST_STRPTR path, struct BTConfig *c)
{
    BPTR fh;
    char line[256];

    cfg_defaults(c);
    fh = Open((STRPTR)path, MODE_OLDFILE);
    if (!fh)
        return BTERR_FILE;
    while (FGets(fh, line, sizeof(line))) {
        char *eq, *key, *val;

        cut_comment(line);
        key = trim(line);
        if (!*key)
            continue;
        eq = strchr(key, '=');
        if (!eq) {
            BT_LOG(BTLOG_WARN, BTMOD_CFG, "%s: line without '=' ignored", path);
            continue;
        }
        *eq = 0;
        val = trim(eq + 1);
        key = trim(key);
        if (!apply_kv(c, key, val))
            BT_LOG(BTLOG_WARN, BTMOD_CFG, "%s: bad value for %s, default used", path, key);
    }
    Close(fh);
    cfg_validate(c);
    return BT_OK;
}

/* ---- file writing ------------------------------------------------------- */

static ULONG build_text(char *out, ULONG size, const struct BTConfig *c)
{
    ULONG n = 0;

#define PUT(...) \
    do { int r_ = snprintf(out + n, size - n, __VA_ARGS__); \
         if (r_ > 0 && (ULONG)r_ < size - n) n += (ULONG)r_; } while (0)

    PUT("# BoingTooth settings - written by SYS:Prefs/BoingTooth\n");
    PUT("VERSION=%u\n", (unsigned)BTCONFIG_VERSION);
    PUT("NAME=%s\n", c->bc_Name);
    PUT("SCAN=%s\n", enum_name(en_scan, c->bc_ScanMode));
    PUT("VISIBLETIMEOUT=%u\n", (unsigned)c->bc_VisibleTimeout);
    PUT("AUTORECONNECT=%u\n", (unsigned)c->bc_AutoReconnect);
    PUT("REBOOTKEYS=%u\n", (unsigned)c->bc_RebootKeys);
    PUT("MOUSESPEED=%u\n", (unsigned)c->bc_MouseSpeed);
    PUT("PADPATCH=%u\n", (unsigned)c->bc_PadPatch);
    {
        char a[40], b[40];
        int i, la = 0, lb = 0;

        for (i = 0; i < 4; i++) {
            if (c->bc_PadSlotPort[i] == BTPAD_PORT_NONE)
                la += snprintf(a + la, sizeof(a) - la, "%sNONE", i ? "," : "");
            else
                la += snprintf(a + la, sizeof(a) - la, "%s%u", i ? "," : "", (unsigned)c->bc_PadSlotPort[i]);
            lb += snprintf(b + lb, sizeof(b) - lb, "%s%s", i ? "," : "",
                           enum_name(en_padmode, c->bc_PadPortMode[i]));
        }
        PUT("PADPORTS=%s\n", a);
        PUT("PADMODES=%s\n", b);
    }
    PUT("KEYREPEAT=%u\n", (unsigned)c->bc_KeyRepeat);
    PUT("PAIRING=%s\n", enum_name(en_pairing, c->bc_PairingMode));
    PUT("LEGACYPIN=%u\n", (unsigned)c->bc_LegacyPin);
    PUT("AUDIOQUALITY=%s\n", enum_name(en_quality, c->bc_AudioQuality));
    PUT("WIDEBAND=%u\n", (unsigned)c->bc_Wideband);
    PUT("TRANSPORT=%s\n", enum_name(en_transport, c->bc_Transport));
    PUT("BAUD=%lu\n", (unsigned long)c->bc_Baud);
    PUT("LOGLEVEL=%s\n", enum_name(en_loglevel, c->bc_LogLevel));
    PUT("SNOOP=%u\n", (unsigned)c->bc_Snoop);
    PUT("SNOOPFILE=%s\n", c->bc_SnoopFile);
    PUT("TASKPRI=%d\n", (int)c->bc_TaskPri);
    PUT("SERIALSERVICE=%u\n", (unsigned)c->bc_SerialService);
#undef PUT
    return n;
}

static void ensure_dir(const char *path)
{
    char dir[128];
    const char *slash = strrchr(path, '/');
    ULONG n;
    BPTR lock;

    if (!slash)
        return;
    n = (ULONG)(slash - path);
    if (n >= sizeof(dir))
        return;
    memcpy(dir, path, n);
    dir[n] = 0;
    lock = Lock(dir, ACCESS_READ);
    if (lock) {
        UnLock(lock);
        return;
    }
    lock = CreateDir(dir);
    if (lock)
        UnLock(lock);
}

/* ENVARC: gets the safe write: a .tmp file renamed over the old one. ENV: is
   rewritten in place: on AmigaOS 3.2 RAM:ENV is a link to ENVARC:, and there a
   Rename onto a name just deleted fails with ERROR_OBJECT_EXISTS (measured
   with dos.library 47.30). */
BTErr cfg_write_file(CONST_STRPTR path, const struct BTConfig *c)
{
    char text[1536];
    char tmp[140];
    const char *target = (const char *)path;
    BOOL in_place = strncmp((const char *)path, "ENV:", 4) == 0;
    ULONG n;
    BPTR fh;
    BOOL ok;

    if (strlen((const char *)path) + 5 > sizeof(tmp))
        return BTERR_BADPARAM;
    ensure_dir((const char *)path);
    snprintf(tmp, sizeof(tmp), "%s.tmp", (const char *)path);
    if (!in_place)
        target = tmp;
    n = build_text(text, sizeof(text), c);
    fh = Open((CONST_STRPTR)target, MODE_NEWFILE);
    if (!fh)
        return BTERR_FILE;
    ok = Write(fh, text, (LONG)n) == (LONG)n;
    if (!Close(fh))
        ok = FALSE;
    if (!ok) {
        DeleteFile((CONST_STRPTR)target);
        return BTERR_FILE;
    }
    if (in_place)
        return BT_OK;
    DeleteFile((STRPTR)path);
    if (!Rename(tmp, (STRPTR)path)) {
        DeleteFile(tmp);
        return BTERR_FILE;
    }
    return BT_OK;
}

/* ---- shared state ------------------------------------------------------- */

void cfg_copy(struct BTConfig *out)
{
    Forbid();
    ensure_init();
    *out = cfg_shared;
    Permit();
}

const struct BTConfig *cfg_get(void)
{
    ensure_init();
    return &cfg_task;
}

void cfg_refresh(void)
{
    Forbid();
    ensure_init();
    cfg_task = cfg_shared;
    Permit();
}

BTErr cfg_set(const struct BTConfig *in, ULONG flags, ULONG *clamped)
{
    struct BTConfig c = *in;
    BOOL ch;
    BTErr err = BT_OK;

    if ((flags & (BTCFGF_USE | BTCFGF_SAVE)) && !is_process())
        return BTERR_UNSUPPORTED;
    ch = cfg_validate(&c);
    if (clamped)
        *clamped = ch ? 1 : 0;

    Forbid();
    ensure_init();
    cfg_shared = c;
    Permit();
    log_set_level(c.bc_LogLevel);

    if (flags & (BTCFGF_USE | BTCFGF_SAVE)) {
        err = cfg_write_file((CONST_STRPTR)PATH_ENV, &c);
        if (err == BT_OK && (flags & BTCFGF_SAVE))
            err = cfg_write_file((CONST_STRPTR)PATH_ENVARC, &c);
        if (err != BT_OK)
            BT_LOG(BTLOG_ERROR, BTMOD_CFG, "cannot write settings: %s", err_name(err));
    }
    if (DevBase && DevBase->db_Task &&
        (DevBase->db_RunState == BTRUN_STARTING || DevBase->db_RunState == BTRUN_RUNNING))
        dev_ctl_signal(DCF_CONFIG);
    return err;
}

BTErr cfg_get_for_client(struct BTConfig *out, ULONG which)
{
    if (which & BTCFGF_DEFAULTS) {
        cfg_defaults(out);
        return BT_OK;
    }
    if (which & BTCFGF_SAVED) {
        BPTR lock;

        if (!is_process())
            return BTERR_UNSUPPORTED;
        lock = Lock((CONST_STRPTR)PATH_ENVARC, ACCESS_READ);
        if (!lock) {
            cfg_defaults(out);
            return BT_OK;
        }
        UnLock(lock);
        return cfg_read_file((CONST_STRPTR)PATH_ENVARC, out);
    }
    cfg_copy(out);
    return BT_OK;
}

void cfg_set_snoop_file(CONST_STRPTR file)
{
    Forbid();
    ensure_init();
    copy_str(cfg_shared.bc_SnoopFile, (const char *)file, sizeof(cfg_shared.bc_SnoopFile));
    copy_str(cfg_task.bc_SnoopFile, (const char *)file, sizeof(cfg_task.bc_SnoopFile));
    Permit();
}

const struct CfgStartOpts *cfg_start_opts(void)
{
    return &cfg_opts;
}

/* ---- loading ------------------------------------------------------------ */

static void load_start_options(struct BTConfig *c)
{
    BPTR fh;
    char line[256];

    memset(&cfg_opts, 0, sizeof(cfg_opts));
    fh = Open((CONST_STRPTR)PATH_OPTS, MODE_OLDFILE);
    if (!fh)
        return;
    while (FGets(fh, line, sizeof(line))) {
        char *eq, *key, *val;
        ULONG n;

        key = trim(line);
        if (!*key || *key == '#')
            continue;
        eq = strchr(key, '=');
        val = "";
        if (eq) {
            *eq = 0;
            val = trim(eq + 1);
        }
        key = trim(key);
        if (ieq(key, "FIRMWARE"))
            copy_str(cfg_opts.so_Firmware, val, sizeof(cfg_opts.so_Firmware));
        else if (ieq(key, "BTLOG") && parse_num(val, &n))
            cfg_opts.so_BtLogMask = n;
        else if (ieq(key, "NODMA"))   cfg_opts.so_Flags |= CSO_NODMA;
        else if (ieq(key, "NOIRQ"))   cfg_opts.so_Flags |= CSO_NOIRQ;
        else if (ieq(key, "NOFLOW"))  cfg_opts.so_Flags |= CSO_NOFLOW;
        else if (ieq(key, "NOPARK"))  cfg_opts.so_Flags |= CSO_NOPARK;
        else if (ieq(key, "RESET"))   cfg_opts.so_Flags |= CSO_RESET;
        else if (ieq(key, "BAUD") && parse_num(val, &n))
            c->bc_Baud = n;
        else if (ieq(key, "SNOOP")) {
            c->bc_Snoop = 1;
            if (*val)
                copy_str(c->bc_SnoopFile, val, sizeof(c->bc_SnoopFile));
        } else
            BT_LOG(BTLOG_WARN, BTMOD_CFG, "unknown start option %s ignored", key);
    }
    Close(fh);
    DeleteFile((CONST_STRPTR)PATH_OPTS);
}

BTErr cfg_load(void)
{
    struct BTConfig c;
    BTErr err;

    err = cfg_read_file((CONST_STRPTR)PATH_ENV, &c);
    if (err != BT_OK) {
        err = cfg_read_file((CONST_STRPTR)PATH_ENVARC, &c);
        if (err == BT_OK) {
            if (cfg_write_file((CONST_STRPTR)PATH_ENV, &c) != BT_OK)
                BT_LOG(BTLOG_WARN, BTMOD_CFG, "cannot copy settings to ENV:");
        } else {
            cfg_defaults(&c);
            BT_LOG(BTLOG_INFO, BTMOD_CFG, "no settings file, defaults used");
        }
    }
    load_start_options(&c);
    cfg_validate(&c);

    Forbid();
    cfg_shared = c;
    cfg_task = c;
    cfg_inited = TRUE;
    Permit();
    log_set_level(c.bc_LogLevel);
    return err == BT_OK ? BT_OK : BTERR_FILE;
}
