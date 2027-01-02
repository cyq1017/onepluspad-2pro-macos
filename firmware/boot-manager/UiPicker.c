/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Dark minimalist EN/ZH graphical boot picker renderer for UniXNU. */
#include "Internal.h"
#include "PickerLogic.h"
#include "BootHandoff.h"
#include "PickerAssets.h"

#define PIX(r, g, b)  { (b), (g), (r), 0 }

enum { C_BG, C_IDLE, C_SEL, C_BDR, C_BDR_SEL, C_FG, C_MUTED, C_AMBER, C_OS_SEL, C_OS_BDR };
STATIC CONST EFI_GRAPHICS_OUTPUT_BLT_PIXEL  mPal[] = {
  PIX (0x0A, 0x0B, 0x0E), PIX (0x14, 0x16, 0x1B), PIX (0x20, 0x24, 0x2D),
  PIX (0x26, 0x2A, 0x33), PIX (0xE8, 0xEC, 0xF4),
  PIX (0xF2, 0xF4, 0xF8), PIX (0x8E, 0x94, 0xA0), PIX (0xF5, 0xB9, 0x71),
  PIX (0x1B, 0x28, 0x3D), PIX (0x9C, 0xBE, 0xFF),
};

/* Indexed by PICKER_OS_ICON. */
STATIC CONST EFI_GRAPHICS_OUTPUT_BLT_PIXEL  mOsColor[] = {
  PIX (0xA5, 0xD1, 0xFF), PIX (0xFF, 0x78, 0x46), PIX (0x82, 0xDA, 0xA4), PIX (0x8E, 0x94, 0xA0),
};

STATIC struct picker_layout           mLay;
STATIC BOOLEAN                        mActive;
STATIC UINT8                          mLang;
STATIC EFI_GRAPHICS_OUTPUT_BLT_PIXEL  mBuf[PICKER_OS_ICON_PX * PICKER_OS_ICON_PX];

STATIC EFI_GRAPHICS_OUTPUT_BLT_PIXEL Blend2 (
  EFI_GRAPHICS_OUTPUT_BLT_PIXEL Fg, EFI_GRAPHICS_OUTPUT_BLT_PIXEL Bg, UINT8 A)
{
  if (A == 0 || A >= 3)
    return (A == 0) ? Bg : Fg;
  return (EFI_GRAPHICS_OUTPUT_BLT_PIXEL){
    (UINT8)((Fg.Blue * A + Bg.Blue * (3 - A) + 1) / 3),
    (UINT8)((Fg.Green * A + Bg.Green * (3 - A) + 1) / 3),
    (UINT8)((Fg.Red * A + Bg.Red * (3 - A) + 1) / 3), 0
  };
}

STATIC VOID FillRect (EFI_GRAPHICS_OUTPUT_PROTOCOL *Gop, UINTN X, UINTN Y, UINTN W, UINTN H,
                      EFI_GRAPHICS_OUTPUT_BLT_PIXEL C)
{
  if (X >= mLay.w || Y >= mLay.h || W == 0 || H == 0)
    return;
  W = (W > mLay.w - X) ? (mLay.w - X) : W;
  H = (H > mLay.h - Y) ? (mLay.h - Y) : H;
  Gop->Blt (Gop, &C, EfiBltVideoFill, 0, 0, X, Y, W, H, 0);
}

STATIC VOID BlitRle (EFI_GRAPHICS_OUTPUT_PROTOCOL *Gop, UINTN X, UINTN Y, UINTN W, UINTN H,
                     CONST UINT8 *Rle, EFI_GRAPHICS_OUTPUT_BLT_PIXEL Fg, EFI_GRAPHICS_OUTPUT_BLT_PIXEL Bg)
{
  UINTN  Total = W * H;
  if (Total == 0 || Total > ARRAY_SIZE (mBuf) || X + W > mLay.w || Y + H > mLay.h)
    return;
  for (UINTN i = 0; i < Total; ) {
    UINT8                          b = *Rle++;
    UINTN                          n = (UINTN)(b >> 2) + 1U;
    EFI_GRAPHICS_OUTPUT_BLT_PIXEL  c = Blend2 (Fg, Bg, b & 3U);
    while (n-- > 0 && i < Total)
      mBuf[i++] = c;
  }
  Gop->Blt (Gop, mBuf, EfiBltBufferToVideo, 0, 0, X, Y, W, H, W * sizeof (mBuf[0]));
}

STATIC VOID DrawRoundBox (EFI_GRAPHICS_OUTPUT_PROTOCOL *Gop, UINTN X, UINTN Y, UINTN W, UINTN H,
                          EFI_GRAPHICS_OUTPUT_BLT_PIXEL Fill, EFI_GRAPHICS_OUTPUT_BLT_PIXEL Bdr,
                          EFI_GRAPHICS_OUTPUT_BLT_PIXEL Bg)
{
  CONST UINTN  R = PICKER_CORNER_R;
  FillRect (Gop, X + R, Y, W - 2 * R, H, Bdr);
  FillRect (Gop, X, Y + R, W, H - 2 * R, Bdr);
  FillRect (Gop, X + R, Y + 2, W - 2 * R, H - 4, Fill);
  FillRect (Gop, X + 2, Y + R, W - 4, H - 2 * R, Fill);
  for (UINTN q = 0; q < 4; ++q) {
    UINTN  Cx = (q & 1) ? (X + W - R) : X;
    UINTN  Cy = (q & 2) ? (Y + H - R) : Y;
    for (UINTN dy = 0; dy < R; ++dy) {
      UINTN  my = (q & 2) ? (R - 1 - dy) : dy;
      for (UINTN dx = 0; dx < R; ++dx) {
        UINTN    mx   = (q & 1) ? (R - 1 - dx) : dx;
        UINT8    a    = gPickerCornerMask[my][mx];
        BOOLEAN  Edge = a > 0 && (mx < 2 || my < 2 ||
                        gPickerCornerMask[my - 2][mx] == 0 || gPickerCornerMask[my][mx - 2] == 0);
        mBuf[dy * R + dx] = Blend2 (Edge ? Bdr : Fill, Bg, a);
      }
    }
    Gop->Blt (Gop, mBuf, EfiBltBufferToVideo, 0, 0, Cx, Cy, R, R, R * sizeof (mBuf[0]));
  }
}

STATIC CONST PICKER_GLYPH *FindGlyph (UINT16 Cp)
{
  UINTN  Lo = 0, Hi = PICKER_GLYPH_COUNT;
  while (Lo < Hi) {
    UINTN  Mid = Lo + (Hi - Lo) / 2;
    if (gPickerGlyphs[Mid].Cp == Cp)
      return &gPickerGlyphs[Mid];
    if (gPickerGlyphs[Mid].Cp < Cp)
      Lo = Mid + 1;
    else
      Hi = Mid;
  }
  return &gPickerGlyphs[0];
}

STATIC VOID DrawText (EFI_GRAPHICS_OUTPUT_PROTOCOL *Gop, UINTN X, UINTN Y, UINTN MaxX, CONST CHAR16 *S,
                      EFI_GRAPHICS_OUTPUT_BLT_PIXEL Fg, EFI_GRAPHICS_OUTPUT_BLT_PIXEL Bg)
{
  for (; S != NULL && *S != 0; ++S) {
    CONST PICKER_GLYPH  *G = FindGlyph (*S);
    INTN                Gx = (INTN)X + G->Dx, Gy = (INTN)Y + G->Dy;
    if (G->W > 0 && G->H > 0 && Gx >= 0 && Gy >= 0 &&
        (UINTN)Gx + G->W <= MaxX && (UINTN)Gy + G->H <= mLay.h)
      BlitRle (Gop, (UINTN)Gx, (UINTN)Gy, G->W, G->H, &gPickerGlyphRle[G->Off], Fg, Bg);
    X += G->Adv;
  }
}

STATIC VOID DrawBand (EFI_GRAPHICS_OUTPUT_PROTOCOL *Gop, UINTN Y, CONST CHAR16 *S,
                      EFI_GRAPHICS_OUTPUT_BLT_PIXEL Fg)
{
  FillRect (Gop, 0, Y, mLay.w, PICKER_FONT_HEIGHT + 8, mPal[C_BG]);
  if (S != NULL && *S != 0) {
    UINTN  W = 0;
    for (CONST CHAR16 *p = S; *p != 0; ++p)
      W += FindGlyph (*p)->Adv;
    DrawText (Gop, (W < mLay.w) ? (mLay.w - W) / 2 : 0, Y + 4, mLay.w, S, Fg, mPal[C_BG]);
  }
}

STATIC CONST CHAR16 *TrNotice (CONST CHAR16 *N)
{
  if (mLang != 0 && N != NULL)
    for (UINTN i = 0; i < PICKER_NOTICE_COUNT; ++i)
      if (StrCmp (N, gPickerNotices[i].En) == 0)
        return gPickerNotices[i].Zh;
  return N;
}

STATIC VOID DrawBanner (IN UNIXNU_UI *Ui, IN CONST UNIXNU_CONFIG *Config)
{
  CHAR16        Buf[160];
  CONST CHAR16  *Msg = NULL;

  if (Ui->Notice[0] != 0)
    Msg = TrNotice (Ui->Notice);
  else if (Config->Error[0] != 0 || Config->Notice[0] != 0) {
    UnicodeSPrintAsciiFormat (Buf, sizeof (Buf), "%a", (Config->Error[0] != 0) ? Config->Error : Config->Notice);
    Msg = (Config->Error[0] != 0) ? Buf : TrNotice (Buf);
  }
  DrawBand (Ui->Gop, mLay.notice_y, Msg, mPal[C_AMBER]);
}

STATIC BOOLEAN IsUtil (CONST UNIXNU_ENTRY *E)
{
  return E->Type == UniXNUEntryAction && (E->Action == UniXNUActionReset ||
         E->Action == UniXNUActionShutdown || E->Action == UniXNUActionFastboot);
}

STATIC CONST CHAR16 *SlotLabel (CONST UNIXNU_CONFIG *Cfg, UINTN Idx, UINTN *IconOut)
{
  if (Idx == mLay.lang_slot) {
    *IconOut = PickerUIconLang;
    return gPickerStr[mLang][PICKER_STR_LANG_LABEL];
  }
  CONST UNIXNU_ENTRY  *E = &Cfg->Entries[Idx];
  if (E->Id != NULL && AsciiStriCmp (E->Id, BOOT_INSTALLER_ENTRY) == 0) {
    *IconOut = PickerIconGeneric;
    return gPickerStr[mLang][PICKER_STR_ENTRY_INSTALLER];
  }
  if (IsUtil (E)) {
    *IconOut = (E->Action == UniXNUActionReset) ? PickerUIconReset :
               (E->Action == UniXNUActionShutdown) ? PickerUIconShutdown : PickerUIconFastboot;
    return gPickerStr[mLang][PICKER_STR_ACT_RESET + *IconOut];
  }
  *IconOut = (E->Id == NULL) ? PickerIconGeneric :
             (AsciiStriCmp (E->Id, "macos") == 0) ? PickerIconMacos :
             (AsciiStriCmp (E->Id, "linux") == 0) ? PickerIconLinux :
             (AsciiStriCmp (E->Id, "android") == 0) ? PickerIconAndroid : PickerIconGeneric;
  return (E->Title != NULL) ? E->Title : L"OS";
}

VOID UniXNUUiPickerInit (IN UNIXNU_CONFIG *Config, OUT UNIXNU_UI *Ui)
{
  mActive = FALSE;
  mLang   = (Config->Lang != 0) ? 1 : 0;
  if (Ui->Mode != UniXNUUiGraphics || Ui->Gop == NULL || Ui->Portrait)
    return;
  pkr_u32  Mask = 0U;
  for (UINTN i = 0; i < Config->EntryCount && i < PICKER_MAX_SLOTS; ++i) {
    if (Config->Entries[i].Type == UniXNUEntryAction &&
        (Config->Entries[i].Action == UniXNUActionTools || Config->Entries[i].Action == UniXNUActionExit))
      return;
    if (IsUtil (&Config->Entries[i]))
      Mask |= (1U << i);
  }
  if (picker_compute_layout (Ui->Width, Ui->Height, (pkr_u32)Config->EntryCount, Mask, &mLay) != 0) {
    mActive         = TRUE;
    Ui->VisibleRows = mLay.count;
  }
}

BOOLEAN UniXNUUiPickerIsActive (IN CONST UNIXNU_UI *Ui)
{
  return mActive && Ui != NULL && Ui->Mode == UniXNUUiGraphics && Ui->Theme == UniXNUThemePicker;
}

VOID UniXNUUiPickerDrawEntry (IN UNIXNU_UI *Ui, IN UNIXNU_CONFIG *Config, IN UINTN Index, IN BOOLEAN Selected)
{
  if (!UniXNUUiPickerIsActive (Ui) || Index >= mLay.count)
    return;
  CONST struct picker_slot       *S   = &mLay.slots[Index];
  UINTN                          Icon = 0;
  CONST CHAR16                   *Lbl = SlotLabel (Config, Index, &Icon);
  EFI_GRAPHICS_OUTPUT_BLT_PIXEL  Fill = mPal[Selected ? C_SEL : C_IDLE];
  EFI_GRAPHICS_OUTPUT_BLT_PIXEL  Bdr  = mPal[Selected ? C_BDR_SEL : C_BDR];
  EFI_GRAPHICS_OUTPUT_BLT_PIXEL  Fg   = mPal[Selected ? C_FG : C_MUTED];
  UINTN                          Tw   = 0;
  for (CONST CHAR16 *p = Lbl; p != NULL && *p != 0; ++p)
    Tw += FindGlyph (*p)->Adv;

  if (S->kind == PICKER_SLOT_OS && Selected) {
    Fill = mPal[C_OS_SEL];
    Bdr  = mPal[C_OS_BDR];
  }
  DrawRoundBox (Ui->Gop, S->x, S->y, S->w, S->h, Fill, Bdr, mPal[C_BG]);
  if (S->kind == PICKER_SLOT_OS) {
    UINTN  Wsz = (S->h >= 400U) ? 220U : 176U;
    UINTN  Wx = S->x + (S->w - Wsz) / 2, Wy = S->y + (S->h - Wsz) / 4;
    UINTN  Ty = Wy + Wsz + ((S->h > Wsz + PICKER_FONT_HEIGHT) ? (S->h - Wsz - PICKER_FONT_HEIGHT) / 3 : 8);
    BlitRle (Ui->Gop, Wx + (Wsz - PICKER_OS_ICON_PX) / 2, Wy + (Wsz - PICKER_OS_ICON_PX) / 2,
             PICKER_OS_ICON_PX, PICKER_OS_ICON_PX, &gPickerIconRle[gPickerOsIconOff[Icon]], mOsColor[Icon], Fill);
    DrawText (Ui->Gop, S->x + ((Tw < S->w) ? (S->w - Tw) / 2 : 0), Ty, S->x + S->w, Lbl, Fg, Fill);
  } else {
    UINTN  Tot = PICKER_UT_ICON_PX + 16 + Tw, Sx = S->x + ((Tot < S->w) ? (S->w - Tot) / 2 : 12);
    UINTN  Ty = S->y + ((S->h > PICKER_FONT_HEIGHT) ? (S->h - PICKER_FONT_HEIGHT) / 2 : 0);
    BlitRle (Ui->Gop, Sx, S->y + (S->h - PICKER_UT_ICON_PX) / 2, PICKER_UT_ICON_PX, PICKER_UT_ICON_PX,
             &gPickerIconRle[gPickerUtilIconOff[Icon]], Fg, Fill);
    DrawText (Ui->Gop, Sx + PICKER_UT_ICON_PX + 16, Ty, S->x + S->w - 8, Lbl, Fg, Fill);
  }
}

VOID UniXNUUiPickerDrawFrame (IN UNIXNU_UI *Ui, IN UNIXNU_CONFIG *Config)
{
  if (!UniXNUUiPickerIsActive (Ui))
    return;
  FillRect (Ui->Gop, 0, 0, mLay.w, mLay.h, mPal[C_BG]);
  CONST CHAR16  *Author = gPickerStr[0][PICKER_STR_AUTHOR];
  UINTN         Aw      = 0;
  for (CONST CHAR16 *p = Author; *p != 0; ++p)
    Aw += FindGlyph (*p)->Adv;
  DrawText (Ui->Gop, 72, (mLay.top_h - PICKER_FONT_HEIGHT) / 2, mLay.w - 72 - Aw - 48, Config->Title, mPal[C_FG], mPal[C_BG]);
  DrawText (Ui->Gop, mLay.w - 72 - Aw, (mLay.top_h - PICKER_FONT_HEIGHT) / 2, mLay.w - 72, Author, mPal[C_MUTED], mPal[C_BG]);
  FillRect (Ui->Gop, 0, mLay.top_h - 1, mLay.w, 1, mPal[C_BDR]);
  DrawBanner (Ui, Config);
}

VOID UniXNUUiPickerDrawStatus (IN UNIXNU_UI *Ui, IN UINTN Line, IN CONST CHAR16 *Text)
{
  if (!UniXNUUiPickerIsActive (Ui) || Line > 2)
    return;
  UINTN  Y[3] = { mLay.status_y, mLay.hint_y, mLay.notice_y };
  UINT8  C[3] = { C_FG, C_MUTED, C_AMBER };
  DrawBand (Ui->Gop, Y[Line], (Line == 2) ? TrNotice (Text) : Text, mPal[C[Line]]);
}

VOID UniXNUUiPickerToggleLang (IN UNIXNU_UI *Ui, IN UNIXNU_CONFIG *Config, IN UINTN Selected)
{
  mLang ^= 1U;
  if (!UniXNUUiPickerIsActive (Ui))
    return;
  DrawBanner (Ui, Config);
  for (UINTN i = 0; i < mLay.count; ++i)
    UniXNUUiPickerDrawEntry (Ui, Config, i, i == Selected);
}

VOID UniXNUUiPickerDrawCountdown (IN UNIXNU_UI *Ui, IN CONST UNIXNU_CONFIG *Config, IN UINTN TargetIdx,
                                  IN BOOLEAN Terminal, IN BOOLEAN HasInput, IN INTN RemMs)
{
  CHAR16  Buf[128];
  UINTN   IdleSec = (Config->FallbackTimeout > 0) ? Config->FallbackTimeout : 1;

  if (RemMs < 0) {
    UnicodeSPrint (Buf, sizeof (Buf), L"%s", gPickerStr[mLang][PICKER_STR_SELECT_OS]);
  } else {
    UINT32  S = (UINT32)((RemMs + 999) / 1000);
    UINTN   Icon = 0;
    CONST CHAR16  *Title = SlotLabel (Config, TargetIdx, &Icon);
    if (Terminal)
      UnicodeSPrint (Buf, sizeof (Buf), L"%s%u%s", gPickerStr[mLang][PICKER_STR_RECOV_PRE],
                     S, gPickerStr[mLang][PICKER_STR_RECOV_SUF]);
    else if (mLang == 0)
      UnicodeSPrint (Buf, sizeof (Buf), L"%s%s%s%u%s", gPickerStr[0][PICKER_STR_BOOT_PRE],
                     Title, gPickerStr[0][PICKER_STR_BOOT_MID],
                     S, gPickerStr[0][PICKER_STR_BOOT_SUF]);
    else
      UnicodeSPrint (Buf, sizeof (Buf), L"%u%s%s", S, gPickerStr[1][PICKER_STR_BOOT_MID],
                     Title);
  }
  DrawBand (Ui->Gop, mLay.status_y, Buf, mPal[C_FG]);
  if (!HasInput || RemMs >= 0) {
    CONST CHAR16  *H = gPickerStr[mLang][!HasInput ? PICKER_STR_HINT_NO_INPUT : PICKER_STR_HINT_TIMER];
    DrawBand (Ui->Gop, mLay.hint_y, H, mPal[C_MUTED]);
  } else {
    UnicodeSPrint (Buf, sizeof (Buf), gPickerStr[mLang][PICKER_STR_HINT_PAUSED], (UINT32)IdleSec);
    DrawBand (Ui->Gop, mLay.hint_y, Buf, mPal[C_MUTED]);
  }
}

INTN UniXNUUiPickerHitTest (IN UINT32 X, IN UINT32 Y)
{ return mActive ? (INTN)picker_hit_test (&mLay, X, Y) : -1; }

CONST CHAR16 *UniXNUUiPickerCancelStr (VOID)
{ return gPickerStr[mLang][PICKER_STR_CANCEL]; }
