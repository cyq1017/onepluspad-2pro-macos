/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host test for UiPicker.c: language toggle redraws OS cards and countdown uses SlotLabel. */
#include <assert.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <wchar.h>

#include "../BootHandoff.h"
#include "../PickerLogic.h"

#define STATIC static
#define CONST  const
#define IN
#define OUT
#define VOID   void
#define TRUE   1
#define FALSE  0
#define ARRAY_SIZE(a) (sizeof (a) / sizeof ((a)[0]))
#define PICKER_CHAR16 wchar_t

typedef uint8_t   UINT8;
typedef int8_t    INT8;
typedef uint16_t  UINT16;
typedef uint32_t  UINT32;
typedef size_t    UINTN;
typedef ptrdiff_t INTN;
typedef uint8_t   BOOLEAN;
typedef char      CHAR8;
typedef wchar_t   CHAR16;
typedef uint64_t  EFI_STATUS;

#define EFI_SUCCESS 0

typedef struct {
    UINT8 Blue;
    UINT8 Green;
    UINT8 Red;
    UINT8 Reserved;
} EFI_GRAPHICS_OUTPUT_BLT_PIXEL;

typedef enum {
    EfiBltVideoFill = 0,
    EfiBltBufferToVideo = 1
} EFI_GRAPHICS_OUTPUT_BLT_OPERATION;

typedef struct _EFI_GRAPHICS_OUTPUT_PROTOCOL EFI_GRAPHICS_OUTPUT_PROTOCOL;
struct _EFI_GRAPHICS_OUTPUT_PROTOCOL {
    EFI_STATUS (*Blt)(EFI_GRAPHICS_OUTPUT_PROTOCOL *This,
                      EFI_GRAPHICS_OUTPUT_BLT_PIXEL *BltBuffer,
                      EFI_GRAPHICS_OUTPUT_BLT_OPERATION BltOperation,
                      UINTN SourceX, UINTN SourceY,
                      UINTN DestX, UINTN DestY,
                      UINTN Width, UINTN Height,
                      UINTN Delta);
};

typedef enum {
    UniXNUEntryXnu = 0,
    UniXNUEntryAction = 1
} UNIXNU_ENTRY_TYPE;

typedef enum {
    UniXNUActionNone = 0,
    UniXNUActionReset = 1,
    UniXNUActionShutdown = 2,
    UniXNUActionFastboot = 3,
    UniXNUActionTools = 4,
    UniXNUActionExit = 5
} UNIXNU_ACTION;

typedef enum {
    UniXNUUiText = 0,
    UniXNUUiGraphics = 1
} UNIXNU_UI_MODE;

typedef enum {
    UniXNUThemeDefault = 0,
    UniXNUThemePicker = 1
} UNIXNU_THEME;

typedef struct {
    CONST CHAR8       *Id;
    CONST CHAR16      *Title;
    UNIXNU_ENTRY_TYPE Type;
    UNIXNU_ACTION     Action;
} UNIXNU_ENTRY;

typedef struct {
    UINT8         Lang;
    UINTN         EntryCount;
    UNIXNU_ENTRY  *Entries;
    CONST CHAR16  *Title;
    CONST CHAR8   *Error;
    CONST CHAR8   *Notice;
    UINTN         FallbackTimeout;
} UNIXNU_CONFIG;

typedef struct {
    UNIXNU_UI_MODE                Mode;
    EFI_GRAPHICS_OUTPUT_PROTOCOL  *Gop;
    BOOLEAN                       Portrait;
    UINTN                         VisibleRows;
    UINT32                        Width;
    UINT32                        Height;
    UNIXNU_THEME                  Theme;
    CHAR16                        Notice[160];
} UNIXNU_UI;

static int StrCmp(CONST CHAR16 *A, CONST CHAR16 *B) { return wcscmp(A, B); }
static void fmt_expected(wchar_t *buf, size_t count, const wchar_t *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    size_t out = 0;
    for (size_t i = 0; fmt[i] != L'\0' && out + 1 < count; ++i) {
        if (fmt[i] == L'%' && fmt[i + 1] == L's') {
            const wchar_t *s = va_arg(ap, const wchar_t *);
            for (size_t k = 0; s && s[k] != L'\0' && out + 1 < count; ++k)
                buf[out++] = s[k];
            ++i;
        } else {
            buf[out++] = fmt[i];
        }
    }
    buf[out] = L'\0';
    va_end(ap);
}
static int AsciiStriCmp(CONST CHAR8 *A, CONST CHAR8 *B) { return strcasecmp(A, B); }

/* Record calls to UnicodeSPrint in UiPicker.c so countdown text is checked verbatim. */
static wchar_t gSprints[4][256];
static int gSprintCount;

static UINTN UnicodeSPrint(CHAR16 *Buf, UINTN BufBytes, CONST CHAR16 *Fmt, ...)
{
    va_list ap;
    va_start(ap, Fmt);
    size_t maxc = BufBytes / sizeof(CHAR16);
    size_t out = 0;
    for (size_t i = 0; Fmt[i] != L'\0' && out + 1 < maxc; ++i) {
        if (Fmt[i] == L'%' && Fmt[i + 1] == L's') {
            CONST CHAR16 *s = va_arg(ap, CONST CHAR16 *);
            for (size_t k = 0; s && s[k] != L'\0' && out + 1 < maxc; ++k)
                Buf[out++] = s[k];
            ++i;
        } else if (Fmt[i] == L'%' && Fmt[i + 1] == L'u') {
            unsigned int v = va_arg(ap, unsigned int);
            char tmp[32];
            int n = snprintf(tmp, sizeof(tmp), "%u", v);
            for (int k = 0; k < n && out + 1 < maxc; ++k)
                Buf[out++] = (CHAR16)(unsigned char)tmp[k];
            ++i;
        } else {
            Buf[out++] = Fmt[i];
        }
    }
    Buf[out] = L'\0';
    va_end(ap);
    if (gSprintCount < 4) {
        wcsncpy(gSprints[gSprintCount], Buf, 255);
        gSprints[gSprintCount][255] = L'\0';
    }
    gSprintCount++;
    return out;
}

static UINTN UnicodeSPrintAsciiFormat(CHAR16 *Buf, UINTN BufBytes, CONST CHAR8 *Fmt, ...)
{
    assert(strcmp(Fmt, "%a") == 0);
    va_list ap;
    va_start(ap, Fmt);
    CONST CHAR8 *s = va_arg(ap, CONST CHAR8 *);
    va_end(ap);
    size_t maxc = BufBytes / sizeof(CHAR16);
    size_t i = 0;
    for (; s && s[i] && i + 1 < maxc; ++i)
        Buf[i] = (CHAR16)(unsigned char)s[i];
    Buf[i] = L'\0';
    return i;
}

/* Capture GOP blts inside the slot rectangle to verify OS card redraws. */
struct blt_rect {
    UINTN x, y, w, h;
    EFI_GRAPHICS_OUTPUT_BLT_OPERATION op;
};

static struct blt_rect gBlts[2048];
static size_t gBltCount;

static EFI_STATUS MockBlt(EFI_GRAPHICS_OUTPUT_PROTOCOL *This,
                          EFI_GRAPHICS_OUTPUT_BLT_PIXEL *BltBuffer,
                          EFI_GRAPHICS_OUTPUT_BLT_OPERATION BltOperation,
                          UINTN SourceX, UINTN SourceY,
                          UINTN DestX, UINTN DestY,
                          UINTN Width, UINTN Height,
                          UINTN Delta)
{
    (void)This; (void)BltBuffer; (void)SourceX; (void)SourceY; (void)Delta;
    if (gBltCount < ARRAY_SIZE(gBlts))
        gBlts[gBltCount++] = (struct blt_rect){ DestX, DestY, Width, Height, BltOperation };
    return EFI_SUCCESS;
}

#include "../UiPicker.c"

static int blt_touched_slot(const struct picker_slot *s)
{
    for (size_t i = 0; i < gBltCount; ++i) {
        if (gBlts[i].x >= s->x && gBlts[i].x < s->x + s->w &&
            gBlts[i].y >= s->y && gBlts[i].y < s->y + s->h)
            return 1;
    }
    return 0;
}

static size_t count_glyph_blts_in_slot(const struct picker_slot *s)
{
    size_t n = 0;
    for (size_t i = 0; i < gBltCount; ++i) {
        if (gBlts[i].op == EfiBltBufferToVideo &&
            gBlts[i].x >= s->x && gBlts[i].x < s->x + s->w &&
            gBlts[i].y >= s->y && gBlts[i].y < s->y + s->h &&
            !(gBlts[i].w == PICKER_OS_ICON_PX && gBlts[i].h == PICKER_OS_ICON_PX) &&
            !(gBlts[i].w == PICKER_CORNER_R && gBlts[i].h == PICKER_CORNER_R))
            ++n;
    }
    return n;
}

int main(void)
{
    EFI_GRAPHICS_OUTPUT_PROTOCOL gop = { .Blt = MockBlt };
    UNIXNU_ENTRY entries[] = {
        { .Id = "macos", .Title = L"macOS", .Type = UniXNUEntryXnu, .Action = UniXNUActionNone },
        { .Id = BOOT_INSTALLER_ENTRY, .Title = L"RawInstallerTitle", .Type = UniXNUEntryXnu, .Action = UniXNUActionNone },
        { .Id = "reset", .Title = L"Restart", .Type = UniXNUEntryAction, .Action = UniXNUActionReset },
    };
    UNIXNU_CONFIG cfg = {
        .Lang = 0,
        .EntryCount = ARRAY_SIZE(entries),
        .Entries = entries,
        .Title = L"Boot",
        .Error = "",
        .Notice = "",
        .FallbackTimeout = 10,
    };
    UNIXNU_UI ui = {
        .Mode = UniXNUUiGraphics,
        .Gop = &gop,
        .Portrait = FALSE,
        .Width = 2560,
        .Height = 1600,
        .Theme = UniXNUThemePicker,
    };

    UniXNUUiPickerInit(&cfg, &ui);
    assert(UniXNUUiPickerIsActive(&ui));
    assert(mLay.slots[0].kind == PICKER_SLOT_OS);
    assert(mLay.slots[1].kind == PICKER_SLOT_OS);
    assert(mLay.slots[2].kind == PICKER_SLOT_UTIL);

    /* 1. Toggle language EN -> ZH: OS card for BOOT_INSTALLER_ENTRY must be redrawn with ZH label glyphs. */
    gBltCount = 0;
    UniXNUUiPickerToggleLang(&ui, &cfg, 0);
    assert(mLang == 1);
    assert(blt_touched_slot(&mLay.slots[0]));
    assert(blt_touched_slot(&mLay.slots[1]));
    size_t zh_installer_glyphs = count_glyph_blts_in_slot(&mLay.slots[1]);
    assert(zh_installer_glyphs > 0);

    /* 2. Countdown in ZH for BOOT_INSTALLER_ENTRY uses localized SlotLabel, not raw Title. */
    {
        wchar_t expected[128];
        gSprintCount = 0;
        UniXNUUiPickerDrawCountdown(&ui, &cfg, 1, FALSE, TRUE, 2500);
        assert(gSprintCount == 1);
        fmt_expected(expected, 128, L"3%s%s", gPickerStr[1][PICKER_STR_BOOT_MID],
                     gPickerStr[1][PICKER_STR_ENTRY_INSTALLER]);
        assert(wcscmp(gSprints[0], expected) == 0);

        /* Normal OS entry keeps its configured title. */
        gSprintCount = 0;
        UniXNUUiPickerDrawCountdown(&ui, &cfg, 0, FALSE, TRUE, 2500);
        assert(gSprintCount == 1);
        fmt_expected(expected, 128, L"3%s%s", gPickerStr[1][PICKER_STR_BOOT_MID], L"macOS");
        assert(wcscmp(gSprints[0], expected) == 0);
    }

    /* 3. Toggle back ZH -> EN: installer card redraws with more ASCII glyphs than 5 CJK glyphs. */
    gBltCount = 0;
    UniXNUUiPickerToggleLang(&ui, &cfg, 0);
    assert(mLang == 0);
    assert(blt_touched_slot(&mLay.slots[1]));
    size_t en_installer_glyphs = count_glyph_blts_in_slot(&mLay.slots[1]);
    assert(en_installer_glyphs > zh_installer_glyphs);

    /* 4. Countdown in EN for BOOT_INSTALLER_ENTRY uses localized SlotLabel, not raw Title. */
    {
        wchar_t expected[128];
        gSprintCount = 0;
        UniXNUUiPickerDrawCountdown(&ui, &cfg, 1, FALSE, TRUE, 2500);
        assert(gSprintCount == 1);
        fmt_expected(expected, 128, L"%s%s%s3%s", gPickerStr[0][PICKER_STR_BOOT_PRE],
                     gPickerStr[0][PICKER_STR_ENTRY_INSTALLER], gPickerStr[0][PICKER_STR_BOOT_MID],
                     gPickerStr[0][PICKER_STR_BOOT_SUF]);
        assert(wcscmp(gSprints[0], expected) == 0);

        /* Normal OS entry keeps its configured title. */
        gSprintCount = 0;
        UniXNUUiPickerDrawCountdown(&ui, &cfg, 0, FALSE, TRUE, 2500);
        assert(gSprintCount == 1);
        fmt_expected(expected, 128, L"%s%s%s3%s", gPickerStr[0][PICKER_STR_BOOT_PRE],
                     L"macOS", gPickerStr[0][PICKER_STR_BOOT_MID], gPickerStr[0][PICKER_STR_BOOT_SUF]);
        assert(wcscmp(gSprints[0], expected) == 0);
    }

    printf("test_ui_picker: PASS (zh_glyphs=%zu en_glyphs=%zu)\n", zh_installer_glyphs, en_installer_glyphs);
    return 0;
}
