/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

/*
 * C:BoingTooth - START, STOP, INFO, LOG and SNOOP for boingtooth.device.
 * Return codes: 0 ok, 5 warning, 10 error, 20 the device cannot be opened.
 * Ctrl+Alt+Del reboots is a per-keyboard setting of the preferences (BTDCF_REBOOT_KEYS), not
 * of this command.
 */

#include <exec/types.h>
#include <exec/memory.h>
#include <dos/dos.h>
#include <dos/rdargs.h>
#include <workbench/startup.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <proto/utility.h>

#include "btclient.h"
#include "config.h"
#include "libc_min.h"

extern struct ExecBase *SysBase;
extern struct DosLibrary *DOSBase;
extern struct Library *UtilityBase;

/* The DOS and utility.library string parameters are unsigned (CONST_STRPTR); this command's
   strings are plain C strings, so the one conversion is done here. */
#define BT_Printf(fmt, ...)   Printf((CONST_STRPTR)(fmt), ##__VA_ARGS__)
#define BT_FPrintf(fh, fmt, ...) FPrintf((fh), (CONST_STRPTR)(fmt), ##__VA_ARGS__)
#define BT_PutStr(s)          PutStr((CONST_STRPTR)(s))
#define BT_Stricmp(a, b)      Stricmp((CONST_STRPTR)(a), (CONST_STRPTR)(b))

static const char version[] __attribute__((used)) = VERSION_STRING;

#define TEMPLATE \
    "START/S,STOP/S,INFO/S,LOG/S,SNOOP/S,WAIT/S,TIMEOUT/K/N,FORCE/S,FOLLOW/S," \
    "TO/K,LEVEL/K,ON/S,OFF/S,FILE/K,QUIET/S," \
    "BAUD/K/N,FIRMWARE/K,BTLOG/K/N,RESET/S,NOPARK/S,NODMA/S,NOIRQ/S,NOFLOW/S"

enum {
    A_START, A_STOP, A_INFO, A_LOG, A_SNOOP, A_WAIT, A_TIMEOUT, A_FORCE, A_FOLLOW,
    A_TO, A_LEVEL, A_ON, A_OFF, A_FILE, A_QUIET,
    A_BAUD, A_FIRMWARE, A_BTLOG, A_RESET, A_NOPARK, A_NODMA, A_NOIRQ, A_NOFLOW,
    A_COUNT
};

#define USAGE \
    "Usage: BoingTooth START [WAIT] [TIMEOUT=n] [QUIET] [BAUD=n] [FIRMWARE=file]\n" \
    "                       [SNOOP [FILE=path]] [BTLOG=mask] [RESET] [NOPARK] [NODMA] [NOIRQ]\n" \
    "                       [NOFLOW]\n" \
    "       BoingTooth STOP [FORCE]\n" \
    "       BoingTooth INFO\n" \
    "       BoingTooth LOG [FOLLOW] [TO=file] [LEVEL=error|warn|info|debug]\n" \
    "       BoingTooth SNOOP ON|OFF [FILE=path]\n" \
    "       BoingTooth RESET [NOPARK]      (debug: force a chip recovery)\n" \
    "Settings (name, Ctrl+Alt+Del reboots per keyboard, ...) are in SYS:Prefs/BoingTooth.\n"

static LONG args[A_COUNT];
static BOOL quiet;

/* iobt_BTError / bi_LastError form: -1..-23 are the device's own errors. */
static const char *lasterr_text(LONG e)
{
    if (e < 0 && e >= -23)
        return btc_errtext((BYTE)-e);
    if (e <= -0x100)
        return "Bluetooth status error";
    return "error";
}

static void say(const char *s)
{
    if (!quiet)
        BT_PutStr(s);
}

static LONG open_fail(BYTE err)
{
    BT_Printf("BoingTooth: cannot open %s: %s\n", (LONG)BOINGTOOTH_NAME, (LONG)btc_errtext(err));
    return 20;
}

/* ---- START ------------------------------------------------------------------ */

static BOOL build_start_opts(char *buf, LONG size)
{
    LONG n = 0;
    BOOL any = FALSE;
    char line[160];

#define ADD(...) do { \
        LONG l_; \
        snprintf(line, sizeof(line), __VA_ARGS__); \
        for (l_ = 0; line[l_] && n < size - 1; l_++) buf[n++] = line[l_]; \
        any = TRUE; } while (0)

    buf[0] = 0;
    if (args[A_BAUD])     ADD("BAUD=%ld\n", *(LONG *)args[A_BAUD]);
    if (args[A_FIRMWARE]) ADD("FIRMWARE=%s\n", (const char *)args[A_FIRMWARE]);
    if (args[A_BTLOG])    ADD("BTLOG=%ld\n", *(LONG *)args[A_BTLOG]);
    if (args[A_SNOOP] && args[A_FILE]) ADD("SNOOP=%s\n", (const char *)args[A_FILE]);
    else if (args[A_SNOOP])            ADD("SNOOP\n");
    if (args[A_RESET])    ADD("RESET\n");
    if (args[A_NOPARK])   ADD("NOPARK\n");
    if (args[A_NODMA])    ADD("NODMA\n");
    if (args[A_NOIRQ])    ADD("NOIRQ\n");
    if (args[A_NOFLOW])   ADD("NOFLOW\n");
#undef ADD
    buf[n] = 0;
    return any;
}

static LONG cmd_start(void)
{
    char opts[512];
    struct IOBTReq *io;
    struct BTInfo bi;
    BYTE err;
    LONG rc = 0;
    LONG timeout_s = args[A_TIMEOUT] ? *(LONG *)args[A_TIMEOUT] : 15;
    BOOL have_opts;

    /* A running stack ignores the options until its next start. */
    io = btc_open(BTOPF_NOSTART, &err);
    if (io) {
        if (btc_do(io, BTCMD_GETINFO, &bi, sizeof(bi)) == 0 && bi.bi_RunState == BTRUN_RUNNING) {
            if (build_start_opts(opts, sizeof(opts)))
                BT_PutStr("BoingTooth: already running, the options apply at the next start\n");
            else
                say("BoingTooth is already running\n");
            if (!args[A_WAIT]) {
                btc_close(io);
                return 0;
            }
            have_opts = FALSE;
        } else {
            have_opts = build_start_opts(opts, sizeof(opts));
        }
        btc_close(io);
    } else {
        have_opts = build_start_opts(opts, sizeof(opts));
    }
    if (have_opts && !btc_write_start_opts(opts)) {
        BT_PutStr("BoingTooth: cannot write ENV:BoingTooth/StartOptions\n");
        return 10;
    }

    io = btc_open(0, &err);
    if (!io)
        return open_fail(err);
    io->iobt_Req.io_Command = BTCMD_RESIDENT;
    io->iobt_Req.io_Flags = 0;
    io->iobt_Req.io_Length = 1;
    io->iobt_Req.io_Data = NULL;
    io->iobt_Arg1 = 0;
    DoIO((struct IORequest *)io);
    err = io->iobt_Req.io_Error;
    if (err) {
        BT_Printf("BoingTooth: cannot start: %s (see BoingTooth LOG)\n", (LONG)(io->iobt_BTError ? lasterr_text(io->iobt_BTError) : btc_errtext(err)));
        btc_close(io);
        return 10;
    }
    say("BoingTooth started\n");

    if (args[A_WAIT]) {
        LONG waited = 0;
        BOOL done = FALSE;

        while (!done) {
            if (btc_do(io, BTCMD_GETINFO, &bi, sizeof(bi)) != 0)
                break;
            if (bi.bi_CtrlState == BTCTRL_WORKING) {
                char a[BTC_ADDRSTR_LEN];

                btc_addrstr(bi.bi_Addr, a);
                if (!quiet)
                    BT_Printf("Bluetooth ready: %s %s\n", (LONG)bi.bi_Name, (LONG)a);
                done = TRUE;
            } else if (bi.bi_CtrlState == BTCTRL_ERROR || bi.bi_RunState == BTRUN_FAILED) {
                BT_Printf("BoingTooth: controller error: %s (see BoingTooth LOG)\n",
                       (LONG)lasterr_text(bi.bi_LastError ? bi.bi_LastError : -BTIOERR_HWFAIL));
                rc = 10;
                done = TRUE;
            } else if (waited >= timeout_s * 4) {
                BT_Printf("BoingTooth: controller not ready after %ld seconds\n", timeout_s);
                rc = 5;
                done = TRUE;
            } else if (SetSignal(0, SIGBREAKF_CTRL_C) & SIGBREAKF_CTRL_C) {
                BT_PutStr("***Break\n");
                rc = 5;
                done = TRUE;
            } else {
                Delay(12);
                waited++;
            }
        }
    }
    btc_close(io);         /* the stack stays: RESIDENT */
    return rc;
}

/* ---- STOP -------------------------------------------------------------------- */

static LONG cmd_stop(void)
{
    struct IOBTReq *io;
    BYTE err;

    io = btc_open(BTOPF_NOSTART, &err);
    if (!io)
        return open_fail(err);
    io->iobt_Req.io_Command = BTCMD_RESIDENT;
    io->iobt_Req.io_Flags = 0;
    io->iobt_Req.io_Length = 0;
    io->iobt_Req.io_Data = NULL;
    io->iobt_Arg1 = args[A_FORCE] ? BTRESF_FORCE : 0;
    DoIO((struct IORequest *)io);
    err = io->iobt_Req.io_Error;
    btc_close(io);
    if (err == -BTIOERR_INUSE) {
        BT_PutStr("BoingTooth: still in use by other programs; it stops when they close\n");
        return 5;
    }
    if (err) {
        BT_Printf("BoingTooth: cannot stop: %s\n", (LONG)btc_errtext(err));
        return 10;
    }
    say("BoingTooth stopped\n");
    return 0;
}

/* ---- INFO -------------------------------------------------------------------- */

static const char *btc_streamstate(UBYTE s)
{
    static const char *const n[] = { "closed", "connecting", "open", "starting", "streaming",
                                     "suspended", "preempted", "lost" };
    return s < 8 ? n[s] : "?";
}

static const char *btc_codec(UBYTE c)
{
    static const char *const n[] = { "none", "SBC", "CVSD", "mSBC" };
    return c < 4 ? n[c] : "?";
}

static void print_uptime(ULONG s)
{
    BT_Printf("%lu:%02lu:%02lu", s / 3600, (s / 60) % 60, s % 60);
}

static const char *addr_source(UBYTE s)
{
    switch (s) {
    case BTADDRSRC_CHIP:   return "from the chip";
    case BTADDRSRC_MAC:    return "from the board MAC";
    case BTADDRSRC_SERIAL: return "from the board serial";
    default:               return "source unknown";
    }
}

static const char *const mod_names[BTMOD_COUNT] = {
    "dev", "cfg", "hw", "port", "stack", "core", "hid", "input", "pad", "serial", "audio"
};

static void print_modules(ULONG mask)
{
    int i;
    BOOL any = FALSE;

    for (i = 0; i < BTMOD_COUNT; i++) {
        if (mask & (1UL << i)) {
            BT_Printf("%s%s", (LONG)(any ? " " : ""), (LONG)mod_names[i]);
            any = TRUE;
        }
    }
    if (!any)
        BT_PutStr("none");
}

static LONG cmd_info(void)
{
    struct IOBTReq *io;
    struct BTInfo bi;
    BYTE err;
    char a[BTC_ADDRSTR_LEN];
    ULONG xfer;

    io = btc_open(BTOPF_NOSTART, &err);
    if (!io)
        return open_fail(err);
    err = btc_do(io, BTCMD_GETINFO, &bi, sizeof(bi));
    if (err) {
        BT_Printf("BoingTooth: cannot read the state: %s\n", (LONG)btc_errtext(err));
        btc_close(io);
        return 10;
    }

    BT_Printf("BoingTooth %ld.%ld     stack: %s   controller: %s\n",
           (LONG)bi.bi_DevVersion, (LONG)bi.bi_DevRevision,
           (LONG)btc_runstate(bi.bi_RunState), (LONG)btc_ctrlstate(bi.bi_CtrlState));
    if (bi.bi_LastError)
        BT_Printf("Last error %s (%ld)\n", (LONG)lasterr_text(bi.bi_LastError), (LONG)bi.bi_LastError);
    if (bi.bi_RunState == BTRUN_STOPPED) {
        BT_PutStr("Stopped. Start it with: BoingTooth START\n");
        btc_close(io);
        return 0;
    }
    BT_Printf("Board      %s\n", (LONG)(bi.bi_Model[0] ? bi.bi_Model : "unknown"));
    BT_Printf("Chip       LMP subversion 0x%04lx, manufacturer %ld, HCI %ld.%ld\n",
           (LONG)bi.bi_LmpSubversion, (LONG)bi.bi_Manufacturer,
           (LONG)bi.bi_HciVersion, (LONG)bi.bi_HciRevision);
    BT_Printf("Firmware   %s\n", (LONG)(bi.bi_Firmware[0] ? bi.bi_Firmware : "none loaded"));
    btc_addrstr(bi.bi_Addr, a);
    BT_Printf("Address    %s (%s)   Name: %s\n", (LONG)a, (LONG)addr_source(bi.bi_AddrSource),
           (LONG)bi.bi_Name);
    xfer = bi.bi_Transport;
    BT_Printf("UART       at 0x%08lx, clock %lu Hz, %lu baud, ", (LONG)bi.bi_UartBase,
           (LONG)bi.bi_UartClock, (LONG)bi.bi_Baud);
    if (xfer & (BTTRF_DMA_TX | BTTRF_DMA_RX))
        BT_Printf("DMA tx %ld / rx %ld", (LONG)bi.bi_DmaTx, (LONG)bi.bi_DmaRx);
    else if (xfer & BTTRF_IRQ)
        BT_Printf("interrupts (irq %ld)", (LONG)bi.bi_Irq);
    else
        BT_PutStr("polling");
    BT_PutStr("\n");
    if (bi.bi_PowerPin != 0xFF)
        BT_Printf("Power      pin %ld%s%s%s\n", (LONG)bi.bi_PowerPin,
               (LONG)((bi.bi_PowerFlags & BTPWF_FROM_DT) ? " (device tree)" : ""),
               (LONG)((bi.bi_PowerFlags & BTPWF_SHARED) ? ", shared with Wi-Fi" : ""),
               (LONG)((bi.bi_PowerFlags & BTPWF_WAS_ON) ? ", was on" : ""));
    BT_Printf("Traffic    rx %lu tx %lu bytes, %lu errors, %lu chip resets\n",
           (LONG)bi.bi_RxBytes, (LONG)bi.bi_TxBytes, (LONG)bi.bi_RxErrors, (LONG)bi.bi_HwErrors);
    BT_Printf("Scan       %s        Connections %ld/%ld   Paired %ld\n",
           (LONG)btc_scan(bi.bi_ScanMode), (LONG)bi.bi_Connections,
           (LONG)bi.bi_MaxConnections, (LONG)bi.bi_Paired);
    BT_PutStr("Modules    ");
    print_modules(bi.bi_ModulesUp);
    BT_PutStr(" (failed: ");
    print_modules(bi.bi_ModulesFailed);
    BT_PutStr(")\n");
    BT_Printf("Stack      %lu of %lu bytes used        Uptime ", (LONG)bi.bi_StackUsed,
           (LONG)bi.bi_StackSize);
    print_uptime(bi.bi_Uptime);
    BT_PutStr("\n");
    BT_Printf("Timing     run loop timer late, worst %lu ms\n", (LONG)bi.bi_TimerLateMax);
    if (bi.bi_AudState & 0xFFFF0000UL) {
        BT_Printf("Audio      A2DP %s, HFP %s, codec %s, bitpool max %ld, %lu Hz, "
                  "underruns %lu, drops %lu\n",
               (LONG)btc_streamstate((UBYTE)(bi.bi_AudState >> 24)),
               (LONG)btc_streamstate((UBYTE)(bi.bi_AudState >> 16)),
               (LONG)btc_codec((UBYTE)(bi.bi_AudState >> 8)), (LONG)(bi.bi_AudState & 0xFF),
               (LONG)bi.bi_AudRate, (LONG)(bi.bi_AudLoss >> 16), (LONG)(bi.bi_AudLoss & 0xFFFF));
    }
    if (bi.bi_Snoop)
        BT_PutStr("HCI snoop  on\n");

    if (bi.bi_RunState == BTRUN_RUNNING) {
        struct BTDeviceInfo *list;
        ULONG max = 32;

        list = AllocVec(max * sizeof(*list), MEMF_PUBLIC | MEMF_CLEAR);
        if (list) {
            io->iobt_Arg1 = 0;
            io->iobt_Req.io_Command = BTCMD_LISTPAIRED;
            io->iobt_Req.io_Flags = 0;
            io->iobt_Req.io_Data = list;
            io->iobt_Req.io_Length = max * sizeof(*list);
            io->iobt_Arg1 = BTLISTF_PAIRED | BTLISTF_CONNECTED;
            io->iobt_Arg2 = 0;
            DoIO((struct IORequest *)io);
            if (!io->iobt_Req.io_Error) {
                ULONG n = io->iobt_Req.io_Actual / sizeof(*list), i;

                if (n)
                    BT_PutStr("Devices\n");
                for (i = 0; i < n; i++) {
                    btc_addrstr(list[i].bd_Addr, a);
                    BT_Printf("  %s  %-14s %-24s%s\n", (LONG)a, (LONG)btc_kind(list[i].bd_Kind),
                           (LONG)(list[i].bd_Config.dc_Alias[0] ? list[i].bd_Config.dc_Alias
                                                                : list[i].bd_Name),
                           (LONG)((list[i].bd_Flags & BTDF_CONNECTED) ? "  connected" : ""));
                }
            }
            FreeVec(list);
        }
    }
    btc_close(io);
    return 0;
}

/* ---- LOG --------------------------------------------------------------------- */

static LONG parse_level(const char *s)
{
    if (BT_Stricmp(s, "ERROR") == 0) return BTLOG_ERROR;
    if (BT_Stricmp(s, "WARN") == 0 || BT_Stricmp(s, "WARNING") == 0) return BTLOG_WARN;
    if (BT_Stricmp(s, "INFO") == 0) return BTLOG_INFO;
    if (BT_Stricmp(s, "DEBUG") == 0) return BTLOG_DEBUG;
    return -1;
}

static LONG cmd_log(void)
{
    struct IOBTReq *io;
    BYTE err;
    BPTR out = Output();
    BPTR tofile = 0;
    char *buf;
    ULONG next = 0;
    LONG rc = 0;
    static struct BTConfig cfg;

    io = btc_open(BTOPF_NOSTART, &err);
    if (!io)
        return open_fail(err);

    if (args[A_LEVEL]) {
        LONG lvl = parse_level((const char *)args[A_LEVEL]);

        if (lvl < 0) {
            BT_PutStr("BoingTooth: LEVEL must be ERROR, WARN, INFO or DEBUG\n");
            btc_close(io);
            return 10;
        }
        if (btc_do(io, BTCMD_GETCONFIG, &cfg, sizeof(cfg)) == 0) {
            cfg.bc_LogLevel = (UBYTE)lvl;
            if (btc_do(io, BTCMD_SETCONFIG, &cfg, sizeof(cfg)) != 0)
                BT_PutStr("BoingTooth: cannot set the log level\n");
        }
    }
    if (args[A_TO]) {
        tofile = Open((STRPTR)args[A_TO], MODE_NEWFILE);
        if (!tofile) {
            BT_Printf("BoingTooth: cannot write %s\n", (LONG)args[A_TO]);
            btc_close(io);
            return 10;
        }
        out = tofile;
    }
    buf = AllocVec(4096, MEMF_PUBLIC);
    if (!buf) {
        if (tofile) Close(tofile);
        btc_close(io);
        return 10;
    }

    for (;;) {
        BOOL got;

        if (SetSignal(0, SIGBREAKF_CTRL_C) & SIGBREAKF_CTRL_C) {
            rc = 5;
            break;
        }
        io->iobt_Req.io_Command = BTCMD_LOGREAD;
        io->iobt_Req.io_Flags = 0;
        io->iobt_Req.io_Data = buf;
        io->iobt_Req.io_Length = 4096;
        io->iobt_Req.io_Offset = next;
        io->iobt_Arg1 = io->iobt_Arg2 = 0;
        DoIO((struct IORequest *)io);
        if (io->iobt_Req.io_Error) {
            BT_Printf("BoingTooth: cannot read the log: %s\n", (LONG)btc_errtext(io->iobt_Req.io_Error));
            rc = 10;
            break;
        }
        if (io->iobt_Arg2)
            BT_FPrintf(out, "*** %lu records lost ***\n", (LONG)io->iobt_Arg2);
        got = io->iobt_Req.io_Actual > 0;
        if (got)
            Write(out, buf, (LONG)io->iobt_Req.io_Actual);
        next = io->iobt_Arg1;
        if (!got) {
            if (!args[A_FOLLOW])
                break;
            Delay(5);
        }
    }
    FreeVec(buf);
    if (tofile)
        Close(tofile);
    btc_close(io);
    return rc;
}

/* ---- SNOOP ------------------------------------------------------------------- */

static LONG cmd_snoop(void)
{
    struct IOBTReq *io;
    BYTE err;

    if (args[A_ON] == args[A_OFF]) {
        BT_PutStr("BoingTooth: SNOOP needs ON or OFF\n");
        return 10;
    }
    io = btc_open(0, &err);
    if (!io)
        return open_fail(err);
    io->iobt_Req.io_Command = BTCMD_SNOOP;
    io->iobt_Req.io_Flags = 0;
    io->iobt_Req.io_Length = args[A_ON] ? 1 : 0;
    io->iobt_Req.io_Data = (APTR)args[A_FILE];
    io->iobt_Arg1 = io->iobt_Arg2 = 0;
    DoIO((struct IORequest *)io);
    err = io->iobt_Req.io_Error;
    if (err) {
        BT_Printf("BoingTooth: snoop failed: %s\n", (LONG)btc_errtext(err));
        btc_close(io);
        return 10;
    }
    if (args[A_ON]) {
        static struct BTConfig cfg;

        if (btc_do(io, BTCMD_GETCONFIG, &cfg, sizeof(cfg)) == 0)
            BT_Printf("HCI snoop on, file %s\n", (LONG)cfg.bc_SnoopFile);
        else
            BT_PutStr("HCI snoop on\n");
    } else {
        BT_PutStr("HCI snoop off\n");
    }
    btc_close(io);
    return 0;
}

/* ---- RESET ------------------------------------------------------------------- */

/* Debug command (P2 R7.8, P2-T11, P2-T13): BTCMD_POWER with io_Length = BT_POWER_RESET makes
   the port start a chip recovery; NOPARK (iobt_Arg1) first turns off the UART parking. */
static LONG cmd_reset(void)
{
    struct IOBTReq *io;
    BYTE err;

    io = btc_open(0, &err);
    if (!io)
        return open_fail(err);
    io->iobt_Req.io_Command = BTCMD_POWER;
    io->iobt_Req.io_Flags = 0;
    io->iobt_Req.io_Length = BT_POWER_RESET;
    io->iobt_Req.io_Data = NULL;
    io->iobt_Arg1 = args[A_NOPARK] ? BT_POWERF_NOPARK : 0;
    io->iobt_Arg2 = 0;
    DoIO((struct IORequest *)io);
    err = io->iobt_Req.io_Error;
    if (err) {
        BT_Printf("BoingTooth: cannot reset: %s\n", (LONG)(io->iobt_BTError ? lasterr_text(io->iobt_BTError) : btc_errtext(err)));
        btc_close(io);
        return 10;
    }
    btc_close(io);
    say("Chip recovery started\n");
    return 0;
}

/* ---- main --------------------------------------------------------------------- */

LONG app_main(struct WBStartup *wb)
{
    struct RDArgs *rda;
    LONG rc;
    int actions;
    BOOL snoop_act, reset_act;

    if (wb)
        return RETURN_FAIL;     /* a shell command */

    rda = ReadArgs(TEMPLATE, args, NULL);
    if (!rda) {
        BT_PutStr(USAGE);
        return RETURN_ERROR;
    }
    quiet = args[A_QUIET] != 0;
    /* SNOOP is a START option when START is given; RESET and NOPARK alone are the debug command. */
    snoop_act = args[A_SNOOP] && !args[A_START];
    reset_act = (args[A_RESET] || args[A_NOPARK]) && !args[A_START] && !args[A_STOP] &&
                !args[A_INFO] && !args[A_LOG] && !snoop_act;
    actions = !!args[A_START] + !!args[A_STOP] + !!args[A_INFO] + !!args[A_LOG] + !!snoop_act +
              !!reset_act;
    if (actions != 1) {
        BT_PutStr(USAGE);
        FreeArgs(rda);
        return RETURN_ERROR;
    }
    if (args[A_START])      rc = cmd_start();
    else if (args[A_STOP])  rc = cmd_stop();
    else if (args[A_INFO])  rc = cmd_info();
    else if (args[A_LOG])   rc = cmd_log();
    else if (reset_act)     rc = cmd_reset();
    else                    rc = cmd_snoop();
    FreeArgs(rda);
    return rc;
}
