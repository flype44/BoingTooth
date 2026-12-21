/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

/*
 * BTstack port, package P2: btstack_tlv_t on files in ENV:BoingTooth and
 * ENVARC:BoingTooth. The file format is the one of BTstack's POSIX TLV
 * back end: "BTstack" + status byte, then records tag (BE32), len (BE32),
 * value; len 0 is a deletion; a later record of a tag replaces an earlier one.
 */

#include "device/dispatch.h"
#include "common/libc_min.h"
#include "common/config.h"

#include <proto/exec.h>
#include <proto/dos.h>
#include <dos/dos.h>
#include <dos/dosextens.h>

#include "btstack_config.h"
#include "btstack_util.h"
#include "btstack_tlv.h"
#include "port_internal.h"

#define TLV_MAX_VALUE   2048
#define TLV_MAX_FILE    (256UL * 1024UL)
#define TLV_HEADER_LEN  8
#define TLV_WBUF        8192

struct TlvEntry {
    struct TlvEntry *next;
    ULONG            tag;
    ULONG            len;
    UBYTE            value[];
};

static struct TlvEntry *entries;
static APTR             pool;

static const char path_env[]    = BT_ENV_DIR "/btstack.tlv";
static const char path_envarc[] = BT_ENVARC_DIR "/btstack.tlv";
static const char magic[TLV_HEADER_LEN] = { 'B', 'T', 's', 't', 'a', 'c', 'k', 0 };

static UBYTE wbuf[TLV_WBUF];

/* ---- entries ------------------------------------------------------------- */

static struct TlvEntry *tlv_find(ULONG tag)
{
    struct TlvEntry *e;

    for (e = entries; e != NULL; e = e->next)
        if (e->tag == tag)
            return e;
    return NULL;
}

static void tlv_unlink(struct TlvEntry *victim)
{
    struct TlvEntry **pp;

    for (pp = &entries; *pp != NULL; pp = &(*pp)->next) {
        if (*pp == victim) {
            *pp = victim->next;
            FreePooled(pool, victim, sizeof(struct TlvEntry) + victim->len);
            return;
        }
    }
}

static struct TlvEntry *tlv_add(ULONG tag, const UBYTE *data, ULONG len)
{
    struct TlvEntry *e = AllocPooled(pool, sizeof(struct TlvEntry) + len), *tail;

    if (e == NULL)
        return NULL;
    e->next = NULL;
    e->tag = tag;
    e->len = len;
    if (len > 0)
        memcpy(e->value, data, len);
    if (entries == NULL) {
        entries = e;
    } else {
        for (tail = entries; tail->next != NULL; tail = tail->next)
            ;
        tail->next = e;
    }
    return e;
}

static void tlv_update_info(void)
{
    struct TlvEntry *e;
    ULONG n = 0, bytes = 0;

    for (e = entries; e != NULL; e = e->next) {
        if (e->len == 0)
            continue;
        n++;
        bytes += 8 + e->len;
    }
    port_info.tlv_entries = n;
    port_info.tlv_bytes = bytes + TLV_HEADER_LEN;
}

/* ---- files --------------------------------------------------------------- */

static void tlv_make_dir(const char *dir)
{
    BPTR lock = Lock((CONST_STRPTR)dir, ACCESS_READ);

    if (lock != 0) {
        UnLock(lock);
        return;
    }
    lock = CreateDir((CONST_STRPTR)dir);
    if (lock != 0)
        UnLock(lock);
}

/* Parses a file into the entry list. Returns 0 = no such file, 1 = parsed
   completely, 2 = file present but damaged (entries read so far are kept).
   *dirty is set when compaction is wanted. */
static int tlv_load_file(const char *path, BOOL *dirty)
{
    BPTR fh = Open((CONST_STRPTR)path, MODE_OLDFILE);
    LONG size, got;
    UBYTE *buf;
    ULONG pos;
    int result = 2;

    if (fh == 0)
        return 0;
    Seek(fh, 0, OFFSET_END);
    size = Seek(fh, 0, OFFSET_BEGINNING);
    if (size < TLV_HEADER_LEN || (ULONG)size > TLV_MAX_FILE) {
        Close(fh);
        *dirty = TRUE;
        return 2;
    }
    buf = AllocPooled(pool, (ULONG)size);
    if (buf == NULL) {
        Close(fh);
        return 0;
    }
    got = Read(fh, buf, size);
    Close(fh);
    if (got != size || memcmp(buf, magic, 7) != 0) {
        FreePooled(pool, buf, (ULONG)size);
        *dirty = TRUE;
        return 2;
    }
    pos = TLV_HEADER_LEN;
    for (;;) {
        ULONG tag, len;
        struct TlvEntry *old;

        if (pos == (ULONG)size) {
            result = 1;
            break;
        }
        if ((ULONG)size - pos < 8)
            break;
        tag = big_endian_read_32(buf, (int)pos);
        len = big_endian_read_32(buf, (int)pos + 4);
        pos += 8;
        if (len > TLV_MAX_VALUE || (ULONG)size - pos < len)
            break;
        old = tlv_find(tag);
        if (old != NULL) {
            tlv_unlink(old);
            *dirty = TRUE;
        }
        if (len > 0) {
            if (tlv_add(tag, &buf[pos], len) == NULL)
                break;
        } else {
            *dirty = TRUE;
        }
        pos += len;
    }
    FreePooled(pool, buf, (ULONG)size);
    if (result != 1)
        *dirty = TRUE;
    return result;
}

static BOOL tlv_flush(BPTR fh, ULONG *fill)
{
    BOOL ok = TRUE;

    if (*fill > 0 && Write(fh, wbuf, (LONG)*fill) != (LONG)*fill)
        ok = FALSE;
    *fill = 0;
    return ok;
}

/* Writes the entries to path. ENVARC: gets the safe write: a .new file, then
   renamed over the old one, kept as .bak until then. ENV: is rewritten in
   place: on AmigaOS 3.2 RAM:ENV is a link to ENVARC:, and there a Rename onto
   a name just deleted or renamed away fails with ERROR_OBJECT_EXISTS (measured
   with dos.library 47.30); ENVARC: holds the copy that survives a reboot. */
static BOOL tlv_write_file(const char *path, BOOL in_place)
{
    char tmp[64], bak[64];
    const char *target = path;
    BPTR fh;
    struct TlvEntry *e;
    ULONG fill = 0;
    BOOL ok = TRUE;

    snprintf(tmp, sizeof(tmp), "%s.new", path);
    snprintf(bak, sizeof(bak), "%s.bak", path);
    if (!in_place)
        target = tmp;
    fh = Open((CONST_STRPTR)target, MODE_NEWFILE);
    if (fh == 0)
        return FALSE;
    memcpy(wbuf, magic, TLV_HEADER_LEN);
    fill = TLV_HEADER_LEN;
    for (e = entries; e != NULL && ok; e = e->next) {
        if (e->len == 0)
            continue;
        if (fill + 8 + e->len > TLV_WBUF)
            ok = tlv_flush(fh, &fill);
        big_endian_store_32(wbuf, (uint16_t)fill, e->tag);
        big_endian_store_32(wbuf, (uint16_t)(fill + 4), e->len);
        memcpy(&wbuf[fill + 8], e->value, e->len);
        fill += 8 + e->len;
    }
    if (ok)
        ok = tlv_flush(fh, &fill);
    if (!Close(fh))
        ok = FALSE;
    if (!ok) {
        DeleteFile((CONST_STRPTR)target);
        return FALSE;
    }
    if (in_place)
        return TRUE;
    DeleteFile((CONST_STRPTR)bak);
    Rename((CONST_STRPTR)path, (CONST_STRPTR)bak);      /* absent on the first save */
    if (!Rename((CONST_STRPTR)tmp, (CONST_STRPTR)path)) {
        Rename((CONST_STRPTR)bak, (CONST_STRPTR)path);  /* put the old file back */
        return FALSE;
    }
    DeleteFile((CONST_STRPTR)bak);
    return TRUE;
}

static void tlv_save(void)
{
    struct Process *me = (struct Process *)FindTask(NULL);
    APTR old_win = me->pr_WindowPtr;
    BOOL ok_env, ok_arc;

    me->pr_WindowPtr = (APTR)-1;
    ok_env = tlv_write_file(path_env, TRUE);
    ok_arc = tlv_write_file(path_envarc, FALSE);
    me->pr_WindowPtr = old_win;
    tlv_update_info();
    if (ok_env && ok_arc) {
        port_info.tlv_error = BT_OK;
    } else {
        port_info.tlv_error = BTERR_FILE;
        BT_LOG(BTLOG_ERROR, BTMOD_PORT, "TLV write failed (ENV: %s, ENVARC: %s): kept in RAM",
               ok_env ? "ok" : "error", ok_arc ? "ok" : "error");
    }
}

/* ---- btstack_tlv_t ------------------------------------------------------- */

static int tlv_get_tag(void *context, uint32_t tag, uint8_t *buffer, uint32_t buffer_size)
{
    struct TlvEntry *e = tlv_find(tag);
    ULONG n;

    (void)context;
    if (e == NULL)
        return 0;
    if (buffer == NULL)
        return (int)e->len;
    n = e->len < buffer_size ? e->len : buffer_size;
    memcpy(buffer, e->value, n);
    return (int)n;
}

static int tlv_store_tag(void *context, uint32_t tag, const uint8_t *data, uint32_t data_size)
{
    struct TlvEntry *old;

    (void)context;
    if (data_size > TLV_MAX_VALUE) {
        BT_LOG(BTLOG_ERROR, BTMOD_PORT, "TLV value of %lu bytes refused", (unsigned long)data_size);
        return -1;
    }
    old = tlv_find(tag);
    if (tlv_add(tag, data, data_size) == NULL)
        return -1;
    if (old != NULL)
        tlv_unlink(old);
    tlv_save();
    return 0;
}

static void tlv_delete_tag(void *context, uint32_t tag)
{
    struct TlvEntry *e = tlv_find(tag);

    (void)context;
    if (e == NULL)
        return;
    tlv_unlink(e);
    tlv_save();
}

static const btstack_tlv_t port_tlv = {
    tlv_get_tag,
    tlv_store_tag,
    tlv_delete_tag,
};

const btstack_tlv_t *port_tlv_instance(void)
{
    return &port_tlv;
}

void *port_tlv_context(void)
{
    return &entries;
}

BTErr port_tlv_open(void)
{
    static const char *const files[] = {
        path_env, path_envarc,
        BT_ENV_DIR "/btstack.tlv.new", BT_ENVARC_DIR "/btstack.tlv.new",
        BT_ENV_DIR "/btstack.tlv.bak", BT_ENVARC_DIR "/btstack.tlv.bak",
    };
    struct Process *me = (struct Process *)FindTask(NULL);
    APTR old_win = me->pr_WindowPtr;
    BOOL dirty = FALSE;
    UBYTE i;

    pool = CreatePool(MEMF_ANY, 2048, 256);
    if (pool == NULL)
        return BTERR_NOMEM;
    entries = NULL;
    port_info.tlv_error = BT_OK;

    me->pr_WindowPtr = (APTR)-1;
    tlv_make_dir(BT_ENV_DIR);
    tlv_make_dir(BT_ENVARC_DIR);
    for (i = 0; i < sizeof(files) / sizeof(files[0]); i++) {
        int r = tlv_load_file(files[i], &dirty);

        if (r != 0) {
            if (i != 0)
                dirty = TRUE;       /* came from ENVARC: or a leftover: write ENV: and compact */
            break;
        }
    }
    me->pr_WindowPtr = old_win;
    tlv_update_info();
    if (dirty)
        tlv_save();
    BT_LOG(BTLOG_INFO, BTMOD_PORT, "TLV: %lu entries, %lu bytes", (unsigned long)port_info.tlv_entries,
           (unsigned long)port_info.tlv_bytes);
    return BT_OK;
}

void port_tlv_close(void)
{
    if (pool != NULL)
        DeletePool(pool);
    pool = NULL;
    entries = NULL;
}
