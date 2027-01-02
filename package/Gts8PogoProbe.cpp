// SPDX-License-Identifier: BSD-2-Clause-Patent
// Samsung Galaxy Tab S8 (SM-X700, gts8wifi) magnetic POGO Book Cover Keyboard + Touchpad driver for macOS 27.3.
// Supports both EF-DT870 (Book Cover Keyboard with Touchpad, model_id=0) and EF-DT630 (Book Cover Keyboard Slim, model_id=1).
//
// Hardware (verified from stock SM-X700 dtbo.img fragment@80/81 & vendor_boot.img):
//   - I2C controller: qupv3_se18_i2c @ 0x0088c000 (QUPv3 wrapper 2 SE3, apps_smmu SID 0x483, 100 kHz from 19.2 MHz TCXO)
//   - GCC wrapper 2 votes: 0x62010 (core=0, s_ahb=1, m_ahb=2, core_2x=3, s3=7), CBCR s3=0x2e3a8, RCG s3=0x2e3b0/0x2e3b4
//   - Slave address: 0x2a (STM32 bridge MCU, runtime protocol v1: 3-byte LE [total_len, ep_id] header, separate TX/RX STOP)
//   - TLMM GPIOs (0x0f100000 + N * 0x1000):
//       GPIO 68 (SDA) / GPIO 69 (SCL): mux 1 (qup18), 2 mA, pull-up (CTL = 0x07)
//       GPIO 70 (stm32_vddo-supply, fixed_regulator@4): output HIGH = power on, LOW = power off
//       GPIO 71 (stm32,irq_gpio ATTN): input, active LOW when STM32 has an event/handshake packet ready
//       GPIO 59 (stm32,irq_conn CONN): input, HIGH = keyboard attached, LOW = detached
//       GPIO 97 (stm32,mcu_nrst): output HIGH (pulse LOW 3 ms -> HIGH 10 ms on I2C recovery)
//       GPIO 99 (stm32,mcu_swclk / BOOT0): output LOW (ensures main flash boot, never ROM bootloader)
//
// Boot arguments:
//   gts8-pogo=0        disable POGO keyboard/touchpad completely
//   gts8-pogo-debug=1  log raw handshake & packet hex summaries

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#ifndef GTS8_POGO_HOST_TEST
#include <IOKit/IOLib.h>
#include <libkern/libkern.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOUserClient.h>
#include <mach/mach_time.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include "SmmuBypass.h"
#include "QcomRpmh.h"
#include "Gts8Spmi.h"

extern "C" {
vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
void native_pogo_kbd_set_sink(void (*fn)(void *, uint64_t, uint32_t), void *ctx);
void native_pogo_mouse_set_sink(void (*fn)(void *, uint64_t, uint32_t), void *ctx);
bool gts8_pogo_start(void);
}
#else
#include <stdio.h>
#endif

namespace gts8_pogo {

// Exact keymaps extracted verbatim from SM-X700 stock dtbo.img (fragment@81 pogo_kpd):
//   kKeymap1: EF-DT870 (Book Cover Keyboard with Touchpad, model_id == 0)
//   kKeymap2: EF-DT630 (Book Cover Keyboard Slim, model_id == 1)
constexpr uint16_t kKeymap1[8][24] = {
    {0x0000, 0x0000, 0x0000, 0x0000, 0x002c, 0x0056, 0x0000, 0x002f, 0x0032, 0x006c, 0x0000, 0x0039, 0x0067, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0001, 0x0042, 0x02c2, 0x0000},
    {0x0000, 0x0000, 0x01d0, 0x007d, 0x001e, 0x002d, 0x0020, 0x0030, 0x0000, 0x0033, 0x0034, 0x0035, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x003b, 0x0043, 0x0066, 0x0000},
    {0x0000, 0x0000, 0x007a, 0x0000, 0x0010, 0x0000, 0x002e, 0x0021, 0x0024, 0x0025, 0x0026, 0x0027, 0x0000, 0x001c, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x003c, 0x0044, 0x0068, 0x0000},
    {0x0000, 0x0000, 0x0038, 0x0000, 0x000f, 0x0011, 0x0012, 0x0022, 0x0023, 0x0017, 0x0028, 0x0019, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x003d, 0x0057, 0x006d, 0x0000},
    {0x003a, 0x0064, 0x0000, 0x0000, 0x0002, 0x0003, 0x0004, 0x0013, 0x0016, 0x0009, 0x0018, 0x000b, 0x0000, 0x0000, 0x0000, 0x002b, 0x0000, 0x0000, 0x0000, 0x0000, 0x003e, 0x0058, 0x006b, 0x0000},
    {0x0000, 0x001d, 0x0000, 0x006a, 0x0029, 0x003e, 0x0041, 0x0014, 0x0015, 0x0044, 0x001a, 0x000e, 0x0000, 0x000c, 0x0000, 0x001b, 0x0000, 0x0000, 0x0000, 0x0000, 0x003f, 0x02bd, 0x0000, 0x0000},
    {0x0036, 0x0069, 0x0000, 0x0000, 0x003b, 0x003d, 0x0040, 0x0005, 0x0008, 0x0043, 0x000a, 0x0058, 0x0031, 0x0000, 0x0000, 0x0000, 0x007d, 0x0000, 0x0000, 0x0000, 0x0040, 0x006f, 0x0000, 0x0000},
    {0x002a, 0x02bd, 0x0000, 0x001f, 0x0001, 0x003c, 0x003f, 0x0006, 0x0007, 0x0042, 0x000d, 0x0057, 0x0000, 0x0063, 0x006f, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0041, 0x0214, 0x0213, 0x0000},
};

constexpr uint16_t kKeymap2[8][24] = {
    {0x0000, 0x0000, 0x0000, 0x0000, 0x002c, 0x0056, 0x0000, 0x002f, 0x0032, 0x006c, 0x0000, 0x0039, 0x0067, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0001, 0x0042, 0x02c2, 0x0000},
    {0x0000, 0x0000, 0x01d0, 0x007d, 0x001e, 0x002d, 0x0020, 0x0030, 0x0000, 0x0033, 0x0034, 0x0035, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x003b, 0x0043, 0x0066, 0x0000},
    {0x0000, 0x0000, 0x007a, 0x0000, 0x0010, 0x0000, 0x002e, 0x0021, 0x0024, 0x0025, 0x0026, 0x0027, 0x0000, 0x001c, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x003c, 0x0044, 0x0068, 0x0000},
    {0x0000, 0x0000, 0x0038, 0x0000, 0x000f, 0x0011, 0x0012, 0x0022, 0x0023, 0x0017, 0x0028, 0x0019, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x003d, 0x0057, 0x006d, 0x0000},
    {0x003a, 0x0064, 0x0000, 0x0000, 0x0002, 0x0003, 0x0004, 0x0013, 0x0016, 0x0009, 0x0018, 0x000b, 0x0000, 0x0000, 0x0000, 0x002b, 0x0000, 0x0000, 0x0000, 0x0000, 0x003e, 0x0058, 0x006b, 0x0000},
    {0x0000, 0x001d, 0x0000, 0x006a, 0x0029, 0x003e, 0x0041, 0x0014, 0x0015, 0x0044, 0x001a, 0x000e, 0x0000, 0x000c, 0x0000, 0x001b, 0x0000, 0x0000, 0x0000, 0x0000, 0x003f, 0x02bd, 0x0000, 0x0000},
    {0x0036, 0x0069, 0x0000, 0x0000, 0x003b, 0x003d, 0x0040, 0x0005, 0x0008, 0x0043, 0x000a, 0x0058, 0x0031, 0x0000, 0x0000, 0x0000, 0x007d, 0x0000, 0x0000, 0x0000, 0x0040, 0x0063, 0x0000, 0x0000},
    {0x002a, 0x02bd, 0x0000, 0x001f, 0x0001, 0x003c, 0x003f, 0x0006, 0x0007, 0x0042, 0x000d, 0x0057, 0x0000, 0x006f, 0x006f, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0041, 0x0000, 0x02c9, 0x0000},
};

// Protocol constants (Samsung stm32_pogo_i2c.h / stm32_pogo_keyboard.c / stm32_pogo_touchpad.c)
constexpr uint8_t kI2cAddr = 0x2a;
constexpr uint8_t kEpMcu = 0x01;
constexpr uint8_t kEpTouchpad = 0x02;
constexpr uint8_t kEpKeypad = 0x03;
constexpr uint8_t kEpHall = 0x04;
constexpr uint8_t kEpAccessory = 0x05;

constexpr uint8_t kCmdGetMode = 0x01;
constexpr uint8_t kCmdCheckVersion = 0x02;
constexpr uint8_t kCmdCheckCrc = 0x03;
constexpr uint8_t kCmdAbort = 0x17;
constexpr uint8_t kCmdGetTcFwVersion = 0x18;
constexpr uint8_t kCmdGetTcFwCrc16 = 0x19;
constexpr uint8_t kCmdGetTcResolution = 0x1a;

constexpr uint8_t kModeApp = 1;
constexpr uint8_t kModeException = 3;
constexpr uint8_t kHallLidNormal = 2;

// Touchpad packet status bits (stm32_pogo_touchpad.c)
constexpr uint16_t kTpBitPalm = 1u << 4;
constexpr uint16_t kTpBitPalmReject = 1u << 5;
constexpr uint16_t kTpBitReject = 1u << 10;
constexpr uint16_t kTpBitPtExist = 1u << 11;
constexpr uint16_t kTpBitIconEvent = 1u << 15;
constexpr uint8_t  kTpSubExist = 1u << 0;
constexpr uint8_t  kTpIconBtnDown = 1u << 0;

// Linux keycodes with special handling
constexpr uint16_t kLinuxFn = 0x01d0;
constexpr uint16_t kLinuxHangeul = 0x007a;
constexpr uint16_t kLinuxTouchpadOn = 0x0213;
constexpr uint16_t kLinuxTouchpadOff = 0x0214;
constexpr uint16_t kLinuxDex = 0x02bd;
constexpr uint16_t kLinuxSip = 0x02c2;

// Map Linux KEY_* code to USB HID modifier bitmask (0 if not a modifier).
// Note: (row=6, col=16) is right-side Command/Meta on Samsung matrix.
inline uint8_t linuxToHidMod(uint16_t lk, uint8_t row, uint8_t col) {
  switch (lk) {
    case 29:  return 0x01;                                  // KEY_LEFTCTRL  -> Left Control
    case 42:  return 0x02;                                  // KEY_LEFTSHIFT -> Left Shift
    case 56:  return 0x04;                                  // KEY_LEFTALT   -> Left Option
    case 125: return (row == 6 && col == 16) ? 0x80 : 0x08; // KEY_LEFTMETA  -> Left/Right Command
    case 54:  return 0x20;                                  // KEY_RIGHTSHIFT -> Right Shift
    case 100: return 0x40;                                  // KEY_RIGHTALT  -> Right Option
    default:  return 0;
  }
}

// Map Linux KEY_* code to standard USB HID Usage Page 0x07 code (0 if special/unmapped).
inline uint8_t linuxToHidKey(uint16_t lk) {
  switch (lk) {
    case 1:   return 0x29; // ESC
    case 2:   return 0x1e; case 3:  return 0x1f; case 4:  return 0x20; case 5:  return 0x21; case 6:  return 0x22;
    case 7:   return 0x23; case 8:  return 0x24; case 9:  return 0x25; case 10: return 0x26; case 11: return 0x27; // 1..0
    case 12:  return 0x2d; // -
    case 13:  return 0x2e; // =
    case 14:  return 0x2a; // BACKSPACE
    case 15:  return 0x2b; // TAB
    case 16:  return 0x14; case 17: return 0x1a; case 18: return 0x08; case 19: return 0x15; case 20: return 0x17; // Q W E R T
    case 21:  return 0x1c; case 22: return 0x18; case 23: return 0x0c; case 24: return 0x12; case 25: return 0x13; // Y U I O P
    case 26:  return 0x2f; // [
    case 27:  return 0x30; // ]
    case 28:  return 0x28; // ENTER
    case 30:  return 0x04; case 31: return 0x16; case 32: return 0x07; case 33: return 0x09; case 34: return 0x0a; // A S D F G
    case 35:  return 0x0b; case 36: return 0x0d; case 37: return 0x0e; case 38: return 0x0f;                       // H J K L
    case 39:  return 0x33; // ;
    case 40:  return 0x34; // apostrophe
    case 41:  return 0x35; // grave
    case 43:  return 0x31; // backslash
    case 44:  return 0x1d; case 45: return 0x1b; case 46: return 0x06; case 47: return 0x19; // Z X C V
    case 48:  return 0x05; case 49: return 0x11; case 50: return 0x10;                       // B N M
    case 51:  return 0x36; // ,
    case 52:  return 0x37; // .
    case 53:  return 0x38; // /
    case 57:  return 0x2c; // SPACE
    case 58:  return 0x39; // CAPSLOCK
    case 59:  return 0x3a; case 60: return 0x3b; case 61: return 0x3c; case 62: return 0x3d; case 63: return 0x3e; // F1..F5
    case 64:  return 0x3f; case 65: return 0x40; case 66: return 0x41; case 67: return 0x42; case 68: return 0x43; // F6..F10
    case 86:  return 0x64; // 102ND (ISO backslash)
    case 87:  return 0x44; // F11
    case 88:  return 0x45; // F12
    case 99:  return 0x46; // SYSRQ / PrintScreen
    case 102: return 0x4a; // HOME
    case 103: return 0x52; // UP
    case 104: return 0x4b; // PAGEUP
    case 105: return 0x50; // LEFT
    case 106: return 0x4f; // RIGHT
    case 107: return 0x4d; // END
    case 108: return 0x51; // DOWN
    case 109: return 0x4e; // PAGEDOWN
    case 111: return 0x4c; // DELETE (Forward Delete)
    default:  return 0;
  }
}

// Fn + F5..F12 -> macOS Consumer Control usages (brightness, media, volume)
inline uint16_t fnMediaUsage(uint16_t lk) {
  switch (lk) {
    case 63: return 0x0070; // Fn+F5  -> Brightness Decrement
    case 64: return 0x006f; // Fn+F6  -> Brightness Increment
    case 65: return 0x00b6; // Fn+F7  -> Scan Previous Track
    case 66: return 0x00cd; // Fn+F8  -> Play/Pause
    case 67: return 0x00b5; // Fn+F9  -> Scan Next Track
    case 68: return 0x00e2; // Fn+F10 -> Mute
    case 87: return 0x00ea; // Fn+F11 -> Volume Decrement
    case 88: return 0x00e9; // Fn+F12 -> Volume Increment
    default: return 0;
  }
}

using EmitFn = void (*)(void *ctx, const uint8_t *report, size_t len);
using SleepMsFn = void (*)(void *ctx, uint32_t ms);

struct PogoState {
  uint8_t modelId = 0; // 0 = EF-DT870, 1 = EF-DT630
  bool hallClosed = false;
  bool touchpadEnabled = true;
  bool fnDown = false;

  // Keyboard matrix state (8 rows x 24 cols)
  bool pressed[8][24] = {};
  uint16_t consumerHeld[8][24] = {};
  uint8_t lastKbdReport[9] = {1, 0, 0, 0, 0, 0, 0, 0, 0};
  uint16_t lastConsumer = 0;

  // Touchpad geometry & gesture state (EF-DT870)
  uint16_t resX = 1400; // raw X (before xy_switch)
  uint16_t resY = 804;  // raw Y (before xy_switch)
  uint8_t mouseButtons = 0;
  bool physBtnDown = false;
  uint8_t physBtnMask = 0;

  bool trackingMove = false;
  int moveFingerIdx = -1;
  int prevMoveX = 0;
  int prevMoveY = 0;
  int moveRemX = 0;
  int moveRemY = 0;

  bool scrolling = false;
  int prevScrollX = 0;
  int prevScrollY = 0;
  int scrollRemX = 0;
  int scrollRemY = 0;

  bool tapCandidate = false;
  uint8_t tapMaxFingers = 0;
  uint64_t tapStartMs = 0;
  int tapStartX = 0;
  int tapStartY = 0;
  int tapMaxTravel = 0;

  EmitFn emit = nullptr;
  SleepMsFn sleepMs = nullptr;
  void *cbCtx = nullptr;

  void sendRaw(const uint8_t *rep, size_t len) {
    if (emit) emit(cbCtx, rep, len);
  }

  void emitKeyboard(bool force = false) {
    uint8_t rep[9] = {1, 0, 0, 0, 0, 0, 0, 0, 0};
    unsigned slots = 0;
    const auto &km = (modelId == 1) ? kKeymap2 : kKeymap1;
    for (uint8_t r = 0; r < 8; ++r) {
      for (uint8_t c = 0; c < 24; ++c) {
        if (!pressed[r][c] || consumerHeld[r][c]) continue;
        const uint16_t lk = km[r][c];
        const uint8_t mod = linuxToHidMod(lk, r, c);
        if (mod) {
          rep[1] |= mod;
          continue;
        }
        const uint8_t hk = linuxToHidKey(lk);
        if (hk && slots < 6) {
          bool dup = false;
          for (unsigned k = 0; k < slots; ++k) if (rep[3 + k] == hk) dup = true;
          if (!dup) rep[3 + slots++] = hk;
        }
      }
    }
    if (force || memcmp(rep, lastKbdReport, 9) != 0) {
      memcpy(lastKbdReport, rep, 9);
      sendRaw(rep, 9);
    }
  }

  void emitConsumer(uint16_t usage) {
    if (usage == lastConsumer) return;
    lastConsumer = usage;
    const uint8_t rep[3] = {2, uint8_t(usage & 0xffu), uint8_t(usage >> 8)};
    sendRaw(rep, 3);
  }

  void emitMouse(uint8_t btn, int dx, int dy, int wheel, int pan) {
    if (dx > 32767) dx = 32767; else if (dx < -32767) dx = -32767;
    if (dy > 32767) dy = 32767; else if (dy < -32767) dy = -32767;
    if (wheel > 127) wheel = 127; else if (wheel < -127) wheel = -127;
    if (pan > 127) pan = 127; else if (pan < -127) pan = -127;
    mouseButtons = btn;
    const int16_t sx = int16_t(dx), sy = int16_t(dy);
    const uint8_t rep[8] = {
      3, btn,
      uint8_t(uint16_t(sx) & 0xffu), uint8_t(uint16_t(sx) >> 8),
      uint8_t(uint16_t(sy) & 0xffu), uint8_t(uint16_t(sy) >> 8),
      uint8_t(int8_t(wheel)), uint8_t(int8_t(pan))
    };
    sendRaw(rep, 8);
  }

  void sendKeyChordTap(uint8_t mod, uint8_t hidKey) {
    const uint8_t down[9] = {1, mod, 0, hidKey, 0, 0, 0, 0, 0};
    sendRaw(down, 9);
    if (sleepMs) sleepMs(cbCtx, 18);
    emitKeyboard(true);
  }

  void sendConsumerTap(uint16_t usage) {
    const uint8_t down[3] = {2, uint8_t(usage & 0xffu), uint8_t(usage >> 8)};
    const uint8_t up[3] = {2, 0, 0};
    sendRaw(down, 3);
    if (sleepMs) sleepMs(cbCtx, 18);
    sendRaw(up, 3);
    lastConsumer = 0;
  }

  void releaseAll() {
    bool hadKbd = (lastKbdReport[1] != 0);
    for (unsigned i = 3; i < 9; ++i) if (lastKbdReport[i] != 0) hadKbd = true;
    memset(pressed, 0, sizeof(pressed));
    memset(consumerHeld, 0, sizeof(consumerHeld));
    fnDown = false;
    if (hadKbd) emitKeyboard(true);
    if (lastConsumer) emitConsumer(0);
    if (mouseButtons) emitMouse(0, 0, 0, 0, 0);
    physBtnDown = false;
    physBtnMask = 0;
    trackingMove = false;
    moveFingerIdx = -1;
    scrolling = false;
    tapCandidate = false;
    moveRemX = moveRemY = scrollRemX = scrollRemY = 0;
  }

  void handleHall(const uint8_t *payload, size_t len) {
    if (len < 1) return;
    const bool closed = (payload[0] != kHallLidNormal);
    if (closed != hallClosed) {
      hallClosed = closed;
      if (hallClosed) releaseAll();
    }
  }

  void handleKeypad(const uint8_t *payload, size_t len) {
    if (hallClosed || len < 2) return;
    const auto &km = (modelId == 1) ? kKeymap2 : kKeymap1;
    const size_t count = len / 2;
    bool kbdDirty = false;
    for (size_t i = 0; i < count; ++i) {
      const uint16_t word = uint16_t(payload[2 * i]) | (uint16_t(payload[2 * i + 1]) << 8);
      const bool isPress = (word & 0x01u) != 0;
      const uint8_t col = uint8_t((word >> 1) & 0x1fu);
      const uint8_t row = uint8_t((word >> 6) & 0x07u);
      if (row >= 8 || col >= 24) continue;
      const uint16_t lk = km[row][col];
      if (!lk) continue;

      if (lk == kLinuxFn) {
        fnDown = isPress;
        continue;
      }
      if (lk == kLinuxTouchpadOn) {
        if (isPress) touchpadEnabled = true;
        continue;
      }
      if (lk == kLinuxTouchpadOff) {
        if (isPress) {
          touchpadEnabled = false;
          if (mouseButtons) emitMouse(0, 0, 0, 0, 0);
          physBtnDown = false;
          physBtnMask = 0;
          trackingMove = false;
          scrolling = false;
          tapCandidate = false;
        }
        continue;
      }
      if (lk == kLinuxHangeul) {
        if (isPress) sendKeyChordTap(0x01, 0x2c); // Control+Space input source switch
        continue;
      }
      if (lk == kLinuxDex) {
        if (isPress) sendKeyChordTap(0x08, 0x2c); // Command+Space Spotlight
        continue;
      }
      if (lk == kLinuxSip) {
        if (isPress) sendConsumerTap(0x0221); // AC Search
        continue;
      }

      // Fn + F5..F12 -> Consumer Brightness / Media / Volume
      if (isPress && fnDown) {
        const uint16_t cu = fnMediaUsage(lk);
        if (cu) {
          pressed[row][col] = true;
          consumerHeld[row][col] = cu;
          emitConsumer(cu);
          continue;
        }
      }
      if (!isPress && consumerHeld[row][col]) {
        const uint16_t releasedCu = consumerHeld[row][col];
        consumerHeld[row][col] = 0;
        pressed[row][col] = false;
        uint16_t nextCu = 0;
        for (uint8_t r = 0; r < 8 && !nextCu; ++r)
          for (uint8_t c = 0; c < 24 && !nextCu; ++c)
            if (consumerHeld[r][c]) nextCu = consumerHeld[r][c];
        if (lastConsumer == releasedCu || !nextCu) emitConsumer(nextCu);
        continue;
      }

      if (pressed[row][col] != isPress) {
        pressed[row][col] = isPress;
        kbdDirty = true;
      }
    }
    if (kbdDirty) emitKeyboard();
  }

  static int absInt(int v) { return v < 0 ? -v : v; }

  // Smooth integer pointer acceleration (no floating point, -mgeneral-regs-only safe)
  static int scaleDelta(int d, int &rem) {
    const int mag = absInt(d);
    int num = d * 6;
    if (mag >= 20) num = d * 11;
    else if (mag >= 10) num = d * 8;
    else if (mag <= 2) num = d * 4;
    rem += num;
    const int out = rem / 4;
    rem -= out * 4;
    return out;
  }

  static int scrollUnits(int &rem, int step) {
    int u = rem / step;
    if (u > 127) u = 127;
    if (u < -127) u = -127;
    rem -= u * step;
    return u;
  }

  void handleTouchpad(const uint8_t *p, size_t len, uint64_t nowMs) {
    if (hallClosed || !touchpadEnabled || len != 22) return;
    const uint16_t status = uint16_t(p[0]) | (uint16_t(p[1]) << 8);
    const uint8_t btnInfo = p[3];

    if (status & (kTpBitPalm | kTpBitPalmReject | kTpBitReject)) {
      tapCandidate = false;
      return;
    }

    int activeIdx[3] = {};
    int rawXs[3] = {}, rawYs[3] = {};
    int scrXs[3] = {}, scrYs[3] = {};
    unsigned activeCount = 0;
    if (status & kTpBitPtExist) {
      for (int i = 0; i < 3; ++i) {
        const size_t off = 4 + size_t(i) * 6;
        const uint16_t rx = uint16_t(p[off]) | (uint16_t(p[off + 1]) << 8);
        const uint16_t ry = uint16_t(p[off + 2]) | (uint16_t(p[off + 3]) << 8);
        const uint8_t sub = p[off + 5];
        if (!(sub & kTpSubExist)) continue;
        if (rx >= 8192 || ry >= 8192) continue;
        if (rx >= resX) resX = uint16_t(rx + 1);
        if (ry >= resY) resY = uint16_t(ry + 1);
        // Samsung gts8 invert=<0, 1, 1> (y_invert=1, xy_switch=1):
        //   screen X = (resY - 1) - rawY  (left -> right)
        //   screen Y = rawX               (top -> bottom)
        activeIdx[activeCount] = i;
        rawXs[activeCount] = int(rx);
        rawYs[activeCount] = int(ry);
        scrXs[activeCount] = int(resY > 0 ? resY - 1 : 0) - int(ry);
        scrYs[activeCount] = int(rx);
        ++activeCount;
      }
    }

    bool btnChanged = false;
    if (status & kTpBitIconEvent) {
      const bool down = (btnInfo & kTpIconBtnDown) != 0;
      if (down && !physBtnDown) {
        physBtnDown = true;
        tapCandidate = false;
        bool rightClick = (activeCount >= 2);
        if (!rightClick && activeCount == 1) {
          rightClick = (rawXs[0] >= int(resX) / 2) && (rawYs[0] >= (int(resY) * 3) / 4);
        }
        physBtnMask = rightClick ? 0x02 : 0x01;
        btnChanged = true;
      } else if (!down && physBtnDown) {
        physBtnDown = false;
        physBtnMask = 0;
        btnChanged = true;
      }
    }

    if (activeCount == 0) {
      trackingMove = false;
      moveFingerIdx = -1;
      scrolling = false;
      moveRemX = moveRemY = scrollRemX = scrollRemY = 0;
      if (btnChanged || mouseButtons != physBtnMask) emitMouse(physBtnMask, 0, 0, 0, 0);
      if (tapCandidate && !physBtnDown) {
        const uint64_t dur = nowMs >= tapStartMs ? (nowMs - tapStartMs) : 9999;
        if (dur <= 220 && tapMaxTravel <= 28 && (tapMaxFingers == 1 || tapMaxFingers == 2)) {
          const uint8_t b = (tapMaxFingers == 2) ? 0x02 : 0x01;
          emitMouse(b, 0, 0, 0, 0);
          if (sleepMs) sleepMs(cbCtx, 15);
          emitMouse(0, 0, 0, 0, 0);
        }
      }
      tapCandidate = false;
      tapMaxFingers = 0;
      tapMaxTravel = 0;
      return;
    }

    if (!physBtnDown) {
      if (!tapCandidate && !trackingMove && !scrolling) {
        tapCandidate = true;
        tapStartMs = nowMs;
        tapMaxFingers = uint8_t(activeCount);
        tapStartX = scrXs[0];
        tapStartY = scrYs[0];
        tapMaxTravel = 0;
      } else if (tapCandidate) {
        if (activeCount > tapMaxFingers) tapMaxFingers = uint8_t(activeCount);
        if (activeCount > 2) tapCandidate = false;
        const int dist = absInt(scrXs[0] - tapStartX) + absInt(scrYs[0] - tapStartY);
        if (dist > tapMaxTravel) tapMaxTravel = dist;
        if (tapMaxTravel > 28) tapCandidate = false;
      }
    }

    if (activeCount >= 2 && !physBtnDown) {
      const int cx = (scrXs[0] + scrXs[1]) / 2;
      const int cy = (scrYs[0] + scrYs[1]) / 2;
      trackingMove = false;
      moveFingerIdx = -1;
      moveRemX = moveRemY = 0;
      if (!scrolling) {
        scrolling = true;
        prevScrollX = cx;
        prevScrollY = cy;
        scrollRemX = scrollRemY = 0;
        if (btnChanged) emitMouse(physBtnMask, 0, 0, 0, 0);
        return;
      }
      const int dx = cx - prevScrollX;
      const int dy = cy - prevScrollY;
      prevScrollX = cx;
      prevScrollY = cy;
      scrollRemY -= dy;
      scrollRemX -= dx;
      const int step = (resY >= 1200) ? 40 : 24;
      const int wheel = scrollUnits(scrollRemY, step);
      const int pan = scrollUnits(scrollRemX, step);
      if (wheel || pan || btnChanged) emitMouse(physBtnMask, 0, 0, wheel, pan);
      return;
    }

    scrolling = false;
    scrollRemX = scrollRemY = 0;
    int slot = 0;
    if (trackingMove) {
      for (unsigned i = 0; i < activeCount; ++i) {
        if (activeIdx[i] == moveFingerIdx) { slot = int(i); break; }
      }
    }
    if (!trackingMove || activeIdx[slot] != moveFingerIdx) {
      trackingMove = true;
      moveFingerIdx = activeIdx[slot];
      prevMoveX = scrXs[slot];
      prevMoveY = scrYs[slot];
      moveRemX = moveRemY = 0;
      if (btnChanged) emitMouse(physBtnMask, 0, 0, 0, 0);
      return;
    }
    const int rawDx = scrXs[slot] - prevMoveX;
    const int rawDy = scrYs[slot] - prevMoveY;
    prevMoveX = scrXs[slot];
    prevMoveY = scrYs[slot];
    int outDx = 0, outDy = 0;
    if (!tapCandidate || absInt(rawDx) + absInt(rawDy) >= 3) {
      outDx = scaleDelta(rawDx, moveRemX);
      outDy = scaleDelta(rawDy, moveRemY);
    }
    if (outDx || outDy || btnChanged) emitMouse(physBtnMask, outDx, outDy, 0, 0);
  }
};

} // namespace gts8_pogo

#ifndef GTS8_POGO_HOST_TEST
extern "C" {
// Exported POGO telemetry for LegacyDisplayProbe27 periodic log:
//  [0] init status (1=ok, 0x80000000|err=fail)   [1] SE18 CBCR          [2] SE18 FW_REV        [3] DFS CLK_SEL level
//  [4] live flags (att|hs<<1|conn<<2|attn<<3|hall<<4|bb<<5|model<<8)    [5] handshake ok       [6] handshake fail
//  [7] I2C write errs     [8] I2C read errs      [9] last I2C err stat  [10] keypad pkts       [11] touchpad pkts
// [12] HID kbd reports   [13] HID mouse reports [14] HID driver/sink    [15] last CHECK_VERSION / err
volatile uint32_t gts8_pogo_stats[16];
}

namespace {

constexpr uint64_t kGcc = 0x00100000, kTlmm = 0x0f100000, kSe = 0x0088c000, kSmmu = 0x15000000;
constexpr uint64_t kSpmiCore = 0x0c400000, kSpmiObs = 0x0c440000, kRsc = 0x17a20000, kCmdDb = 0x80860000;
constexpr uint32_t kCmdDbSize = 0x20000;
constexpr unsigned kTcs = 2;
constexpr uint16_t kQupSid = 0x483; // qupv3_2_geni_se@8c0000 (shared with BT SE5)

// GCC Wrapper 2 SE3 (qupv3_se18_i2c, gcc-sm8450.c)
constexpr uint32_t kVote2 = 0x62010;
constexpr uint32_t kVoteCore = 1u << 0, kVoteSAhb = 1u << 1, kVoteMAhb = 1u << 2, kVoteCore2x = 1u << 3, kVoteS3 = 1u << 7;
constexpr uint32_t kCbcrS3 = 0x2e3a8, kRcgS3 = 0x2e3b0;

// TLMM pins (verified from stock SM-X700 dtbo.img[4] & vendor_boot.img)
constexpr unsigned kPinOvpPwr = 11, kPinOvpSig = 14;
constexpr unsigned kPinConn = 59, kPinSda = 68, kPinScl = 69, kPinVddo = 70, kPinAttn = 71, kPinNrst = 97, kPinSwclk = 99;

// GENI I2C registers (identical to Gts8Audio.cpp & Gts8TouchProbe.cpp)
constexpr uint32_t GENI_STATUS = 0x40, FW_REV = 0x68, M_CLK_CFG = 0x48, CLK_SEL = 0x7c, BYTE_GRAN = 0x254,
    DMA_MODE = 0x258, TX_PACK0 = 0x260, TX_PACK1 = 0x264, I2C_TX_LEN = 0x26c, I2C_RX_LEN = 0x270, SCL_CNT = 0x278,
    RX_PACK0 = 0x284, RX_PACK1 = 0x288, M_CMD0 = 0x600, M_CMD_CTRL = 0x604, M_IRQ_STATUS = 0x610, M_IRQ_EN = 0x614,
    M_IRQ_CLEAR = 0x618, S_IRQ_CLEAR = 0x648, SE_IRQ_EN = 0xe1c;
constexpr uint32_t DMA_TX_PTR_L = 0xc30, DMA_TX_PTR_H = 0xc34, DMA_TX_ATTR = 0xc38, DMA_TX_LEN = 0xc3c, DMA_TX_STAT = 0xc40,
    DMA_TX_CLR = 0xc44, DMA_TX_EN_SET = 0xc4c, DMA_TX_FSM_RST = 0xc58, DMA_RX_PTR_L = 0xd30, DMA_RX_PTR_H = 0xd34,
    DMA_RX_ATTR = 0xd38, DMA_RX_LEN = 0xd3c, DMA_RX_STAT = 0xd40, DMA_RX_CLR = 0xd44, DMA_RX_EN_SET = 0xd4c,
    DMA_RX_FSM_RST = 0xd58, DMA_GENERAL_CFG = 0xe30;

// M_IRQ error bits: timeout (23), overrun/illegal/cancel/abort (1,2,3,5), I2C NACK/BUS_PROTO/ARB_LOST (10,11,12).
constexpr uint32_t kErrBits = (1u << 23) | (1u << 1) | (1u << 2) | (1u << 3) | (1u << 5) | (1u << 10) | (1u << 11) | (1u << 12);

vm_offset_t gGcc, gSe, gPinConn, gPinSda, gPinScl, gPinVddo, gPinAttn, gPinNrst, gPinSwclk, gPinOvpPwr, gPinOvpSig;
uint8_t *gDmaVirt;
uint64_t gDmaPhys;
unsigned gClkLevel;
unsigned gDebug;
uint32_t gDfsCfg0, gRcgCfg;
bool gUseBitBang;

char gBootDiag[256];
char gRailDiag[256];
char gXrayDiag[256];
char gScanDiag[320];

void (*gKbdSinkFn)(void *, uint64_t, uint32_t);
void *gKbdSinkCtx;
void (*gMouseSinkFn)(void *, uint64_t, uint32_t);
void *gMouseSinkCtx;

inline uint32_t rd(vm_offset_t base, uint32_t off) { return *reinterpret_cast<volatile uint32_t *>(base + off); }
inline void wr(vm_offset_t base, uint32_t off, uint32_t value) {
  *reinterpret_cast<volatile uint32_t *>(base + off) = value;
  __asm__ volatile("dsb sy" ::: "memory");
}

inline bool pinRead(vm_offset_t pin) { return (rd(pin, 4) & 1u) != 0; }
inline void pinOut(vm_offset_t pin, bool high) { wr(pin, 4, high ? 2u : 0u); wr(pin, 0, 1u << 9); }

uint64_t nowMs() {
  uint64_t ns = 0;
  absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
  return ns / 1000000ull;
}

void cacheRange(void *p, size_t len, bool invalidate) {
  uint64_t ctr = 0;
  __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
  const size_t line = 4u << ((ctr >> 16) & 15u);
  for (uintptr_t a = reinterpret_cast<uintptr_t>(p) & ~(line - 1); a < reinterpret_cast<uintptr_t>(p) + len; a += line) {
    if (invalidate) __asm__ volatile("dc civac, %0" ::"r"(a) : "memory");
    else __asm__ volatile("dc cvac, %0" ::"r"(a) : "memory");
  }
  __asm__ volatile("dsb sy" ::: "memory");
}

uint32_t smmuRd(void *ctx, unsigned o) { return rd(reinterpret_cast<vm_offset_t>(ctx), o); }
void smmuWr(void *ctx, unsigned o, uint32_t v) { wr(reinterpret_cast<vm_offset_t>(ctx), o, v); }

// ---- Open-drain GPIO 68 (SDA) / GPIO 69 (SCL) bit-bang I2C (configurable speed, clock-stretching safe) ----
unsigned gBbHalfUs = 5; // 5 us -> ~60-80 kHz; 20 us -> ~20 kHz slow probe

inline void bbSdaHigh() { wr(gPinSda, 0, 3u); }                          // input + pull-up (external 1.8V pull-up pulls high)
inline void bbSdaLow()  { wr(gPinSda, 4, 0u); wr(gPinSda, 0, 1u << 9); } // output LOW
inline void bbSclHigh() {
  wr(gPinScl, 0, 3u);
  for (unsigned w = 0; w < 400 && !pinRead(gPinScl); ++w) IODelay(5); // honor STM32 I2C clock stretching up to 2 ms
}
inline void bbSclLow()  { wr(gPinScl, 4, 0u); wr(gPinScl, 0, 1u << 9); }
inline void bbMuxToQup() {
  wr(gPinSda, 0, (1u << 2) | 3u);
  wr(gPinScl, 0, (1u << 2) | 3u);
  IODelay(20);
}

void bbEnter(unsigned halfUs = 5) {
  gBbHalfUs = halfUs;
  bbSdaHigh();
  bbSclHigh();
  IODelay(20);
}

void bbStart() {
  const unsigned d = gBbHalfUs;
  bbSdaHigh(); bbSclHigh(); IODelay(d);
  bbSdaLow();  IODelay(d);
  bbSclLow();  IODelay(d);
}

void bbStop() {
  const unsigned d = gBbHalfUs;
  bbSdaLow();  IODelay(d);
  bbSclHigh(); IODelay(d);
  bbSdaHigh(); IODelay(d * 2);
}

bool bbWriteByte(uint8_t b) {
  const unsigned d = gBbHalfUs;
  const unsigned q = d > 2 ? d - 2 : 1;
  for (int i = 7; i >= 0; --i) {
    if (b & (1u << i)) bbSdaHigh(); else bbSdaLow();
    IODelay(q);
    bbSclHigh(); IODelay(d);
    bbSclLow();  IODelay(q);
  }
  bbSdaHigh(); IODelay(q);
  bbSclHigh(); IODelay(d);
  const bool ack = !pinRead(gPinSda);
  bbSclLow();  IODelay(q);
  return ack;
}

uint8_t bbReadByte(bool sendAck) {
  const unsigned d = gBbHalfUs;
  const unsigned q = d > 2 ? d - 2 : 1;
  uint8_t v = 0;
  bbSdaHigh();
  for (int i = 7; i >= 0; --i) {
    IODelay(q);
    bbSclHigh(); IODelay(d);
    if (pinRead(gPinSda)) v |= uint8_t(1u << i);
    bbSclLow();  IODelay(q);
  }
  if (sendAck) bbSdaLow(); else bbSdaHigh();
  IODelay(q);
  bbSclHigh(); IODelay(d);
  bbSclLow();  IODelay(q);
  bbSdaHigh();
  return v;
}

bool bbWriteMsg(uint8_t addr, const uint8_t *tx, unsigned len) {
  bbStart();
  if (!bbWriteByte(uint8_t((addr << 1) | 0u))) { bbStop(); return false; }
  for (unsigned i = 0; i < len; ++i) {
    if (!bbWriteByte(tx[i])) { bbStop(); return false; }
  }
  bbStop();
  return true;
}

bool bbReadMsg(uint8_t addr, uint8_t *rx, unsigned len) {
  bbStart();
  if (!bbWriteByte(uint8_t((addr << 1) | 1u))) { bbStop(); return false; }
  for (unsigned i = 0; i < len; ++i) {
    rx[i] = bbReadByte(i + 1 < len);
  }
  bbStop();
  return true;
}

// ---- Read-only STM32G070 ROM bootloader (0x51) inspection helpers (identical to stm32_dev_get_ic_ver) ----
bool bbSysWaitAck(uint8_t *respOut = nullptr) {
  uint8_t r = 0;
  for (unsigned tries = 0; tries < 5; ++tries) {
    if (bbReadMsg(0x51u, &r, 1)) {
      if (respOut) *respOut = r;
      if (r == 0x79u) return true;
      if (r == 0x1fu) return false; // NACK
    }
    IOSleep(2);
  }
  if (respOut) *respOut = r;
  return false;
}

bool bbSysGetInfo(uint8_t cmdByte, uint8_t *out, unsigned outLen) {
  const uint8_t cmd[2] = {cmdByte, uint8_t(~cmdByte)};
  if (!bbWriteMsg(0x51u, cmd, 2)) return false;
  if (!bbSysWaitAck()) return false;
  if (!bbReadMsg(0x51u, out, outLen)) return false;
  (void)bbSysWaitAck();
  return true;
}

bool bbSysReadMem(uint32_t addr, uint8_t *dst, uint8_t len) {
  if (!len || len > 32) return false;
  const uint8_t cmd[2] = {0x11u, 0xeeu};
  if (!bbWriteMsg(0x51u, cmd, 2)) return false;
  if (!bbSysWaitAck()) return false;
  const uint8_t a[5] = {
      uint8_t((addr >> 24) & 0xffu), uint8_t((addr >> 16) & 0xffu),
      uint8_t((addr >> 8) & 0xffu),  uint8_t(addr & 0xffu),
      uint8_t(((addr >> 24) ^ (addr >> 16) ^ (addr >> 8) ^ addr) & 0xffu),
  };
  if (!bbWriteMsg(0x51u, a, 5)) return false;
  if (!bbSysWaitAck()) return false;
  const uint8_t n[2] = {uint8_t(len - 1u), uint8_t(~uint8_t(len - 1u))};
  if (!bbWriteMsg(0x51u, n, 2)) return false;
  if (!bbSysWaitAck()) return false;
  return bbReadMsg(0x51u, dst, len);
}

// ---- PMIC SPMI observer & RPMh active vote ----
int spmiApidFull(vm_offset_t core, uint8_t sid, uint8_t periph) {
  const uint32_t want = (uint32_t(sid) << 8) | periph;
  for (uint32_t apid = 0; apid < 1024u; ++apid) {
    const uint32_t v = rd(core, 0x2000u + 4u * apid);
    if (v && (((v >> 8) & 0xfffu) == want)) return int(apid);
  }
  return -1;
}

int spmiReadUnlocked(vm_offset_t obs, int apid, uint8_t reg) {
  if (apid < 0 || 0x20u * unsigned(apid) >= 0x8000u) return -1;
  const vm_offset_t ch = obs + 0x20u * unsigned(apid);
  wr(ch, 0x00, (1u << 27) | (uint32_t(reg) << 4));
  uint32_t st = 0;
  for (unsigned i = 0; i < 1000; ++i) {
    st = rd(ch, 0x08);
    if (st & 1u) break;
    IODelay(1);
  }
  if (!(st & 1u) || (st & 0xeu)) return -1;
  return int(rd(ch, 0x18) & 0xffu);
}

struct PmicRailInfo {
  int apid;
  int type;
  int en;
  uint32_t mv;
};

PmicRailInfo readPmicLdo(vm_offset_t core, vm_offset_t obs, uint8_t sid, uint8_t periph) {
  PmicRailInfo info = {-1, -1, -1, 0};
  const int apid = spmiApidFull(core, sid, periph);
  info.apid = apid;
  if (apid < 0) return info;
  const Gts8SpmiGuard guard;
  info.type = spmiReadUnlocked(obs, apid, 0x04);
  info.en   = spmiReadUnlocked(obs, apid, 0x46);
  const int lsb = spmiReadUnlocked(obs, apid, 0x40);
  const int msb = spmiReadUnlocked(obs, apid, 0x41);
  if (lsb >= 0 && msb >= 0) info.mv = uint32_t(lsb & 0xff) | (uint32_t(msb & 0xff) << 8);
  return info;
}

int rpmhVoteRail(const char *rpmhName, uint32_t mv, uint32_t modeVal, uint32_t *addrOut) {
  if (addrOut) *addrOut = 0;
  uint8_t *db = static_cast<uint8_t *>(IOMallocData(kCmdDbSize));
  const vm_offset_t dbw = ml_io_map(kCmdDb, kCmdDbSize);
  const vm_offset_t rsc = ml_io_map(kRsc, 0x10000);
  int rc = -1;
  if (db && dbw && rsc) {
    for (uint32_t i = 0; i < kCmdDbSize; i += 4) {
      const uint32_t w = rd(dbw, i);
      memcpy(db + i, &w, 4);
    }
    QcomRpmhResource res = {};
    const int findRc = qcom_cmd_db_find(db, kCmdDbSize, rpmhName, &res);
    if (findRc != QcomRpmhOk) {
      rc = -2;
    } else {
      if (addrOut) *addrOut = res.address;
      const QcomRscLayout layout = qcom_rsc_layout(rd(rsc, 0));
      const uint32_t base = 0xd00u + layout.tcs_stride * kTcs;
      bool idle = false;
      for (unsigned w = 0; w < 200; ++w) {
        if (rd(rsc, base + layout.status) & 1u) { idle = true; break; }
        IOSleep(2);
      }
      if (!idle) {
        rc = -3;
      } else {
        const Gts8SpmiGuard guard;
        const uint32_t addrs[3] = {res.address + 8u, res.address, res.address + 4u};
        const uint32_t vals[3]  = {modeVal, mv, 1u}; // mode, mV, enable
        unsigned sentOk = 0;
        for (unsigned c = 0; c < 3; ++c) {
          QcomRpmhWrite writes[16];
          const unsigned n = qcom_rpmh_active_request(&layout, kTcs, &addrs[c], &vals[c], 1, writes, 16);
          for (unsigned i = 0; i < n; ++i) wr(rsc, 0xd00u + writes[i].offset, writes[i].value);
          bool done = false;
          for (unsigned ms = 0; ms < 25; ++ms) {
            IOSleep(1);
            if (rd(rsc, base + layout.status) & 1u) { done = true; break; }
          }
          const unsigned m = qcom_rpmh_finish(&layout, kTcs, writes, 16);
          for (unsigned i = 0; i < m; ++i) wr(rsc, 0xd00u + writes[i].offset, writes[i].value);
          if (done) ++sentOk;
        }
        rc = (sentOk == 3) ? 1 : -4;
      }
    }
  }
  if (db) IOFreeData(db, kCmdDbSize);
  return rc;
}

void voteStockBootRails() {
  // Unconditionally vote all stock SM-X700 DTBO[4] unclaimed fixed-voltage board rails (exact DTBO min==max voltages):
  //   fragment@48  -> pm8350c_l8  (ldoc8,  1800 mV, regulator-boot-on)
  //   fragment@160 -> pm8350c_l12 (ldoc12, 1800 mV, regulator-always-on)
  //   fragment@50  -> pm8350c_l11 (ldoc11, 3000 mV, qcom,init-voltage=3.0V)
  //   fragment@51  -> pm8350c_l13 (ldoc13, 1800 mV)
  //   fragment@45  -> pm8350c_l2  (ldoc2,  1800 mV)
  //   fragment@59  -> pm8450_l4   (ldoh4,  1800 mV)
  //   base.dts     -> pm8350c_bob (bobc1,  3296 mV, qcom,send-defaults, mode 2 = AUTO)
  const int r8   = rpmhVoteRail("ldoc8",  1800, 7u, nullptr);
  const int r12  = rpmhVoteRail("ldoc12", 1800, 7u, nullptr);
  const int r11  = rpmhVoteRail("ldoc11", 3000, 7u, nullptr);
  const int r13  = rpmhVoteRail("ldoc13", 1800, 7u, nullptr);
  const int r2   = rpmhVoteRail("ldoc2",  1800, 7u, nullptr);
  const int rh4  = rpmhVoteRail("ldoh4",  1800, 7u, nullptr);
  const int rbob = rpmhVoteRail("bobc1",  3296, 2u, nullptr);
  IOSleep(25);

  PmicRailInfo c8 = {-1,-1,-1,0}, c11 = {-1,-1,-1,0}, c12 = {-1,-1,-1,0}, c13 = {-1,-1,-1,0}, c1 = {-1,-1,-1,0};
  const vm_offset_t core = ml_io_map(kSpmiCore, 0x3000);
  const vm_offset_t obs  = ml_io_map(kSpmiObs, 0x8000);
  if (core && obs && rd(core, 0) >= 0x70000000u) {
    c1  = readPmicLdo(core, obs, 2, 0x40);
    c8  = readPmicLdo(core, obs, 2, 0x47);
    c11 = readPmicLdo(core, obs, 2, 0x4a);
    c12 = readPmicLdo(core, obs, 2, 0x4b);
    c13 = readPmicLdo(core, obs, 2, 0x4c);
  }
  snprintf(gRailDiag, sizeof(gRailDiag),
           "v(8/12/11/13/2/h4/bob)=%d/%d/%d/%d/%d/%d/%d c1=%d:%x:%x:%u c8=%d:%x:%x:%u c11=%d:%x:%x:%u c12=%d:%x:%x:%u c13=%d:%x:%x:%u",
           r8, r12, r11, r13, r2, rh4, rbob,
           c1.apid, c1.type & 0xff, c1.en & 0xff, c1.mv,
           c8.apid, c8.type & 0xff, c8.en & 0xff, c8.mv,
           c11.apid, c11.type & 0xff, c11.en & 0xff, c11.mv,
           c12.apid, c12.type & 0xff, c12.en & 0xff, c12.mv,
           c13.apid, c13.type & 0xff, c13.en & 0xff, c13.mv);
  IOLog("gts8-pogo: rails %s\n", gRailDiag);
}

void seGeniInit(bool fast400k = false) {
  if (rd(gSe, GENI_STATUS) & 1u) {
    wr(gSe, M_CMD_CTRL, 1u << 1);
    for (unsigned i = 0; i < 500 && !(rd(gSe, M_IRQ_STATUS) & (1u << 5)); ++i) IODelay(10);
  }
  wr(gSe, DMA_TX_FSM_RST, 1u);
  wr(gSe, DMA_RX_FSM_RST, 1u);
  IODelay(100);
  wr(gSe, 0xe18 /* SE_GSI_EVENT_EN */, 0);
  wr(gSe, M_IRQ_CLEAR, 0xffffffffu); wr(gSe, S_IRQ_CLEAR, 0xffffffffu);
  wr(gSe, DMA_TX_CLR, 0xffffffffu); wr(gSe, DMA_RX_CLR, 0xffffffffu);
  wr(gSe, 0x28 /* SE_GENI_CGC_CTRL */, rd(gSe, 0x28) | 0x7fu);
  wr(gSe, 0x24 /* GENI_OUTPUT_CTRL */, 0x7fu);
  wr(gSe, 0x20 /* GENI_FORCE_DEFAULT_REG */, 1u);
  wr(gSe, DMA_GENERAL_CFG, rd(gSe, DMA_GENERAL_CFG) | 0xfu);
  wr(gSe, SE_IRQ_EN, 0xfu);
  wr(gSe, M_IRQ_EN, (1u << 0) | (1u << 1) | (1u << 2) | (1u << 3) | (1u << 5) | (1u << 10) | (1u << 11) | (1u << 12));
  wr(gSe, TX_PACK0, 0x0007F8FEu); wr(gSe, TX_PACK1, 0x000FFEFEu);
  wr(gSe, RX_PACK0, 0x0007F8FEu); wr(gSe, RX_PACK1, 0x000FFEFEu); wr(gSe, BYTE_GRAN, 0);
  wr(gSe, DMA_MODE, 1u);
  wr(gSe, CLK_SEL, gClkLevel);
  if (fast400k) {
    wr(gSe, M_CLK_CFG, (2u << 4) | 1u);
    wr(gSe, SCL_CNT, (5u << 20) | (11u << 10) | 22u);
  } else {
    wr(gSe, M_CLK_CFG, (7u << 4) | 1u);
    wr(gSe, SCL_CNT, (10u << 20) | (12u << 10) | 26u);
  }
}

inline bool xferGood(uint32_t st) { return (st & 1u) && !(st & kErrBits); }

uint32_t waitXfer(uint32_t dmaStat, uint32_t dmaClr) {
  uint32_t m = 0, d = 0;
  for (unsigned i = 0; i < 20000; ++i) {
    m |= rd(gSe, M_IRQ_STATUS);
    if (dmaStat) d |= rd(gSe, dmaStat);
    const bool err = (m & kErrBits) != 0;
    if (err || ((m & 1u) && (!dmaStat || (d & 1u)))) break;
    if (i == 19999) m |= 1u << 23;
    IODelay(10);
  }
  wr(gSe, M_IRQ_CLEAR, 0xffffffffu);
  if (dmaClr) wr(gSe, dmaClr, 0xffffffffu);
  const bool bad = (m & kErrBits) || (d & (1u << 2));
  if (bad) {
    if (rd(gSe, GENI_STATUS) & 1u) {
      wr(gSe, M_CMD_CTRL, 1u << 1);
      for (unsigned i = 0; i < 200 && !(rd(gSe, M_IRQ_STATUS) & (1u << 5)); ++i) IODelay(10);
    }
    wr(gSe, DMA_TX_FSM_RST, 1u); wr(gSe, DMA_RX_FSM_RST, 1u); IODelay(100);
    wr(gSe, DMA_TX_CLR, 0xffffffffu); wr(gSe, DMA_RX_CLR, 0xffffffffu); wr(gSe, M_IRQ_CLEAR, 0xffffffffu);
  }
  return (m & 0x00ffffffu) | (d << 24);
}

bool i2cWriteAddrOnce(uint8_t addr, const uint8_t *tx, unsigned len, uint32_t *statusOut) {
  if (!len || len > 512) return false;
  memcpy(gDmaVirt, tx, len);
  cacheRange(gDmaVirt, len, false);
  wr(gSe, M_IRQ_CLEAR, 0xffffffffu); wr(gSe, DMA_TX_CLR, 0xffffffffu);
  wr(gSe, I2C_TX_LEN, len);
  wr(gSe, M_CMD0, (1u << 27) | (uint32_t(addr) << 9));
  wr(gSe, DMA_TX_EN_SET, 7u);
  wr(gSe, DMA_TX_PTR_L, uint32_t(gDmaPhys)); wr(gSe, DMA_TX_PTR_H, uint32_t(gDmaPhys >> 32));
  wr(gSe, DMA_TX_ATTR, 1u); wr(gSe, DMA_TX_LEN, len);
  const uint32_t st = waitXfer(DMA_TX_STAT, DMA_TX_CLR);
  if (statusOut) *statusOut = st;
  return xferGood(st);
}

bool i2cReadAddrOnce(uint8_t addr, uint8_t *rx, unsigned len, uint32_t *statusOut) {
  if (!len || len > 512) return false;
  uint8_t *buf = gDmaVirt + 2048;
  memset(buf, 0xee, len);
  cacheRange(buf, len, true);
  wr(gSe, M_IRQ_CLEAR, 0xffffffffu); wr(gSe, DMA_RX_CLR, 0xffffffffu);
  wr(gSe, I2C_RX_LEN, len);
  wr(gSe, M_CMD0, (2u << 27) | (uint32_t(addr) << 9));
  wr(gSe, DMA_RX_EN_SET, 7u);
  wr(gSe, DMA_RX_PTR_L, uint32_t(gDmaPhys + 2048)); wr(gSe, DMA_RX_PTR_H, uint32_t((gDmaPhys + 2048) >> 32));
  wr(gSe, DMA_RX_ATTR, 0); wr(gSe, DMA_RX_LEN, len);
  const uint32_t st = waitXfer(DMA_RX_STAT, DMA_RX_CLR);
  cacheRange(buf, len, true);
  memcpy(rx, buf, len);
  if (statusOut) *statusOut = st;
  return xferGood(st);
}

bool pogoI2cWrite(const uint8_t *tx, unsigned len, uint32_t *statusOut = nullptr) {
  uint32_t st = 0;
  for (unsigned attempt = 0; attempt < 3; ++attempt) {
    if (gUseBitBang) {
      if (bbWriteMsg(gts8_pogo::kI2cAddr, tx, len)) {
        if (statusOut) *statusOut = 1u;
        return true;
      }
      st = 0xbb000400u;
    } else if (i2cWriteAddrOnce(gts8_pogo::kI2cAddr, tx, len, &st)) {
      if (statusOut) *statusOut = st;
      return true;
    }
    if (attempt < 2) IOSleep(1);
  }
  if (statusOut) *statusOut = st;
  gts8_pogo_stats[7] = gts8_pogo_stats[7] + 1u;
  gts8_pogo_stats[9] = st;
  return false;
}

bool pogoI2cRead(uint8_t *rx, unsigned len, uint32_t *statusOut = nullptr) {
  uint32_t st = 0;
  for (unsigned attempt = 0; attempt < 3; ++attempt) {
    if (gUseBitBang) {
      if (bbReadMsg(gts8_pogo::kI2cAddr, rx, len)) {
        if (statusOut) *statusOut = 1u;
        return true;
      }
      st = 0xbb010400u;
    } else if (i2cReadAddrOnce(gts8_pogo::kI2cAddr, rx, len, &st)) {
      if (statusOut) *statusOut = st;
      return true;
    }
    if (attempt < 2) IOSleep(10);
  }
  if (statusOut) *statusOut = st;
  gts8_pogo_stats[8] = gts8_pogo_stats[8] + 1u;
  gts8_pogo_stats[9] = st;
  return false;
}

bool pogoHeaderWrite(uint8_t epId, uint16_t payloadLen) {
  const uint16_t total = uint16_t(payloadLen + 3);
  const uint8_t hdr[3] = {uint8_t(total & 0xffu), uint8_t(total >> 8), epId};
  return pogoI2cWrite(hdr, 3);
}

bool pogoRegWrite(uint8_t epId, uint8_t reg) {
  if (!pogoHeaderWrite(epId, 1)) return false;
  IODelay(300);
  return pogoI2cWrite(&reg, 1);
}

int pogoRegRead(uint8_t epId, uint8_t reg, uint8_t *out, uint16_t maxLen) {
  if (!pogoHeaderWrite(epId, 1)) return -1;
  IODelay(300);
  if (!pogoI2cWrite(&reg, 1)) return -2;
  IODelay(300);
  uint8_t hdr[3] = {};
  if (!pogoI2cRead(hdr, 3)) return -3;
  const uint16_t total = uint16_t(hdr[0]) | (uint16_t(hdr[1]) << 8);
  if (total < 4) return 0;
  const uint16_t plen = uint16_t(total - 3);
  if (plen > 255) return -4;
  uint8_t tmp[256] = {};
  IODelay(300);
  if (!pogoI2cRead(tmp, plen)) return -5;
  const uint16_t copy = plen < maxLen ? plen : maxLen;
  memcpy(out, tmp, copy);
  return int(copy);
}

static inline uint32_t le32(const uint8_t *b) {
  return uint32_t(b[0]) | (uint32_t(b[1]) << 8) | (uint32_t(b[2]) << 16) | (uint32_t(b[3]) << 24);
}

void runAndroidProbeXrayAndDualScan() {
  // Exact Android stm32_dev_probe() sequence (verified from stock SM-X700 stm32_pogo.ko):
  //   1) VDDO = 0 first; record GPIO59 (conn) while NRST=0 vs NRST=1.
  //   2) Enter 0x51 ROM sysboot -> test SE18 on 0x51 (se51) AND BB read-only GET_ID/GET_VER/OPT/VEC/ICV.
  //   3) stm32_sysboot_disconnect(): SWCLK=0, NRST=0 -> 3ms -> NRST=1 -> 150ms (still with VDDO=0!).
  //   4) stm32_keyboard_start(): rising edge VDDO 0 -> 1, watch ATTN for 300ms.
  //   5) Post-reset + post-rails + post-VDDO-edge SE18 scan + BB scan (fast + slow + multi-wake 0x2a retries).
  pinOut(gPinVddo, false);
  pinOut(gPinSwclk, false);
  pinOut(gPinNrst, false);
  IOSleep(10);
  const unsigned cRstV0 = pinRead(gPinConn) ? 1u : 0u;
  const unsigned aRstV0 = pinRead(gPinAttn) ? 1u : 0u;

  // Enter 0x51 sysboot (exact stm32_sysboot_connect timings: NRST=0, SWCLK=1 -> 3ms -> NRST=1 -> 55ms -> SWCLK=0)
  pinOut(gPinNrst, false);
  pinOut(gPinSwclk, true);
  IOSleep(4);
  pinOut(gPinNrst, true);
  IOSleep(55);
  pinOut(gPinSwclk, false);

  // [A] Test SE18 directly on 0x51 right now (proves whether SE18 hardware I2C itself works!)
  bbMuxToQup();
  seGeniInit(false);
  uint32_t stSe51 = 0;
  const uint8_t syncFF = 0xffu;
  const bool se51Ok = i2cWriteAddrOnce(0x51u, &syncFF, 1, &stSe51);

  // Re-enter 0x51 cleanly (just like stm32_sysboot_connect STEP3!) for BB read-only X-ray
  pinOut(gPinNrst, false);
  pinOut(gPinSwclk, true);
  IOSleep(4);
  pinOut(gPinNrst, true);
  IOSleep(55);
  pinOut(gPinSwclk, false);

  bbEnter(5);
  const bool bb51Sync = bbWriteMsg(0x51u, &syncFF, 1);
  // Second clean entry into 0x51 per fw.c STEP3 (after SYNC frame, reset again into sysboot I2C mode)
  pinOut(gPinNrst, false);
  pinOut(gPinSwclk, true);
  IOSleep(4);
  pinOut(gPinNrst, true);
  IOSleep(55);
  pinOut(gPinSwclk, false);

  uint8_t idBuf[3] = {}, verByte = 0, optBuf[4] = {}, vecBuf[8] = {}, icvBuf[4] = {};
  const bool okId  = bbSysGetInfo(0x02u, idBuf, 3);
  const bool okVer = bbSysGetInfo(0x01u, &verByte, 1);
  const bool okOpt = bbSysReadMem(0x1fff7800u, optBuf, 4);
  const bool okVec = bbSysReadMem(0x08000000u, vecBuf, 8);
  const bool okIcv = bbSysReadMem(0x08000200u, icvBuf, 4);
  const uint16_t pid = uint16_t(idBuf[1] << 8) | idBuf[2];

  // [B] Exact Android stm32_sysboot_disconnect() (with VDDO still 0)
  pinOut(gPinSwclk, false);
  IOSleep(2);
  pinOut(gPinNrst, false);
  IOSleep(3);
  pinOut(gPinNrst, true);
  IOSleep(160);
  const unsigned cAppV0 = pinRead(gPinConn) ? 1u : 0u;
  const unsigned aAppV0 = pinRead(gPinAttn) ? 1u : 0u;

  // [C] Exact Android stm32_keyboard_start(): VDDO rising edge 0 -> 1, watch ATTN for 300ms
  pinOut(gPinVddo, true);
  unsigned attnLowMs = 999;
  for (unsigned w = 0; w < 150; ++w) {
    if (!pinRead(gPinAttn)) { attnLowMs = w * 2u; break; }
    IOSleep(2);
  }
  const unsigned cAppV1 = pinRead(gPinConn) ? 1u : 0u;
  const unsigned aAppV1 = pinRead(gPinAttn) ? 1u : 0u;

  // Also check conn when NRST=0 with VDDO=1? Don't disturb APP right now; we already have cRstV0/cAppV0/cAppV1!
  snprintf(gXrayDiag, sizeof(gXrayDiag),
           "se51=%u(%08x) bb51=%u id=%u:%04x ver=%u:%02x opt=%u:%08x vec=%u:%08x/%08x icv=%u:%08x c(r0/a0/a1)=%u/%u/%u a(r0/a0/a1/lo)=%u/%u/%u/%u",
           se51Ok ? 1u : 0u, stSe51, bb51Sync ? 1u : 0u,
           okId ? 1u : 0u, pid, okVer ? 1u : 0u, verByte,
           okOpt ? 1u : 0u, le32(optBuf),
           okVec ? 1u : 0u, le32(vecBuf), le32(vecBuf + 4),
           okIcv ? 1u : 0u, le32(icvBuf),
           cRstV0, cAppV0, cAppV1, aRstV0, aAppV0, aAppV1, attnLowMs);
  IOLog("gts8-pogo: xray %s\n", gXrayDiag);

  // [D] POST-RESET + POST-RAILS + POST-VDDO-EDGE SE18 hardware scan (0x08..0x77 + multi-wake 0x2a)
  bbMuxToQup();
  seGeniInit(false);
  uint32_t st2aW = 0, st2aR = 0, st400 = 0;
  uint8_t dummy = 0;
  const uint8_t pollHdr[3] = {0x03, 0x00, 0x01};
  bool se2a = false;
  for (unsigned k = 0; k < 5 && !se2a; ++k) {
    if (i2cWriteAddrOnce(0x2a, pollHdr, 3, &st2aW)) { se2a = true; break; }
    IOSleep(3);
  }
  if (se2a) {
    uint8_t rx3[3] = {};
    IODelay(300);
    i2cReadAddrOnce(0x2a, rx3, 3, nullptr);
    snprintf(gScanDiag, sizeof(gScanDiag), "SE(1)=[2a] se2a=1 2aW=%08x rx=%02x%02x%02x -> SE18_OK!", st2aW, rx3[0], rx3[1], rx3[2]);
    IOLog("gts8-pogo: bus %s\n", gScanDiag);
    return;
  }
  i2cReadAddrOnce(0x2a, &dummy, 1, &st2aR);
  char seHits[48] = "none";
  unsigned sePos = 0, seCnt = 0;
  for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
    uint32_t st = 0;
    uint8_t b = 0;
    if (i2cReadAddrOnce(addr, &b, 1, &st)) {
      if (seCnt == 0) sePos = 0;
      if (sePos + 4 < sizeof(seHits)) sePos += unsigned(snprintf(seHits + sePos, sizeof(seHits) - sePos, "%s%02x", seCnt ? "," : "", addr));
      ++seCnt;
    }
  }
  seGeniInit(true);
  i2cWriteAddrOnce(0x2a, pollHdr, 3, &st400);
  seGeniInit(false);

  // [E] POST-RESET + POST-RAILS + POST-VDDO-EDGE open-drain GPIO 68/69 bit-bang scan (fast ~70kHz + slow ~20kHz + multi-wake 0x2a!)
  bbEnter(5);
  char bbHits[48] = "none";
  unsigned bbPos = 0, bbCnt = 0;
  bool bb2a = false;
  for (unsigned k = 0; k < 5 && !bb2a; ++k) {
    bbStart();
    const bool ackW = bbWriteByte(uint8_t((0x2au << 1) | 0u));
    bbStop();
    if (ackW) { bb2a = true; break; }
    IOSleep(3);
  }
  for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
    bbStart();
    const bool ack = bbWriteByte(uint8_t((addr << 1) | 0u));
    bbStop();
    if (ack) {
      if (addr == 0x2a) bb2a = true;
      if (bbCnt == 0) bbPos = 0;
      if (bbPos + 4 < sizeof(bbHits)) bbPos += unsigned(snprintf(bbHits + bbPos, sizeof(bbHits) - bbPos, "%s%02x", bbCnt ? "," : "", addr));
      ++bbCnt;
    }
  }
  // Also try slow 20kHz BB read & write on 0x2a in case clock-stretch/wake needs slow SCL
  bool bbSlow2a = false;
  if (!bb2a) {
    bbEnter(20);
    for (unsigned k = 0; k < 3 && !bbSlow2a; ++k) {
      bbStart();
      const bool aw = bbWriteByte(uint8_t((0x2au << 1) | 0u));
      bbStop();
      IODelay(200);
      bbStart();
      const bool ar = bbWriteByte(uint8_t((0x2au << 1) | 1u));
      bbStop();
      if (aw || ar) { bbSlow2a = true; bb2a = true; break; }
      IOSleep(5);
    }
    if (!bbSlow2a) bbEnter(5);
  }

  if (!se2a && bb2a) {
    gUseBitBang = true;
    snprintf(gScanDiag, sizeof(gScanDiag),
             "SE(%u)=[%s] BB(%u)=[%s] slow=%u 2aW=%08x -> AUTO_BITBANG!",
             seCnt, seHits, bbCnt, bbHits, bbSlow2a ? 1u : 0u, st2aW);
    IOLog("gts8-pogo: bus %s\n", gScanDiag);
    return;
  }

  bbMuxToQup();
  snprintf(gScanDiag, sizeof(gScanDiag),
           "SE(%u)=[%s] BB(%u)=[%s] se2a=%u bb2a=%u 2aW=%08x 2aR=%08x 400k=%08x out=%u/%u/%u",
           seCnt, seHits, bbCnt, bbHits, se2a ? 1u : 0u, bb2a ? 1u : 0u, st2aW, st2aR, st400,
           pinRead(gPinVddo) ? 1u : 0u, pinRead(gPinNrst) ? 1u : 0u, pinRead(gPinSwclk) ? 1u : 0u);
  IOLog("gts8-pogo: bus %s\n", gScanDiag);
}

void hidEmitCb(void *, const uint8_t *rep, size_t len) {
  if (!len || len > 9) return;
  const bool isMouse = (rep[0] == 3u);
  auto fn = __atomic_load_n(isMouse ? &gMouseSinkFn : &gKbdSinkFn, __ATOMIC_ACQUIRE);
  void *ctx = __atomic_load_n(isMouse ? &gMouseSinkCtx : &gKbdSinkCtx, __ATOMIC_ACQUIRE);
  if (!fn || !ctx) return;
  uint64_t lo = 0;
  for (size_t i = 0; i < 8 && i < len; ++i) lo |= uint64_t(rep[i]) << (8 * i);
  const uint32_t hiLen = (len >= 9 ? uint32_t(rep[8]) : 0u) | (uint32_t(len) << 8);
  fn(ctx, lo, hiLen);
}

void sleepMsCb(void *, uint32_t ms) { IOSleep(ms); }

gts8_pogo::PogoState gState;

void vddoCleanCycle() {
  pinOut(gPinSwclk, false);
  pinOut(gPinVddo, false);
  IOSleep(100);
  pinOut(gPinNrst, true);
  pinOut(gPinVddo, true);
  IOSleep(150);
}

void mcuResetPulse() {
  pinOut(gPinSwclk, false);
  pinOut(gPinVddo, true);
  pinOut(gPinNrst, false);
  IOSleep(5);
  pinOut(gPinNrst, true);
  IOSleep(100);
}

bool runHandshake(bool quiet = false) {
  uint8_t ver[4] = {};
  const int vrc = pogoRegRead(gts8_pogo::kEpMcu, gts8_pogo::kCmdCheckVersion, ver, 4);
  if (vrc < 4) {
    gts8_pogo_stats[6] = gts8_pogo_stats[6] + 1u;
    gts8_pogo_stats[15] = 0x80000000u | uint32_t(-vrc & 0xff);
    if (!quiet || gDebug) {
      IOLog("gts8-pogo: CHECK_VERSION failed (%d, fail #%u, last_i2c=%08x, bb=%u conn=%u attn=%u)\n",
            vrc, gts8_pogo_stats[6], gts8_pogo_stats[9], gUseBitBang ? 1u : 0u,
            pinRead(gPinConn) ? 1u : 0u, pinRead(gPinAttn) ? 1u : 0u);
    }
    return false;
  }
  const uint8_t hwRev = ver[0];
  const uint8_t modelRaw = ver[1];
  const uint8_t fwMin = ver[2];
  const uint8_t fwMaj = ver[3];
  gState.modelId = (modelRaw == 1 || modelRaw == 2) ? modelRaw : 0;
  gts8_pogo_stats[15] = uint32_t(hwRev) | (uint32_t(modelRaw) << 8) | (uint32_t(fwMin) << 16) | (uint32_t(fwMaj) << 24);

  uint8_t mode = 0;
  if (pogoRegRead(gts8_pogo::kEpMcu, gts8_pogo::kCmdGetMode, &mode, 1) == 1 && mode != gts8_pogo::kModeApp) {
    IOLog("gts8-pogo: MCU mode=%u (!= APP), sending CMD_ABORT (0x17) + CMD_GO (0x16)\n", mode);
    pogoRegWrite(gts8_pogo::kEpMcu, gts8_pogo::kCmdAbort);
    IOSleep(50);
    pogoRegWrite(gts8_pogo::kEpMcu, 0x16u);
    IOSleep(300);
    pogoRegRead(gts8_pogo::kEpMcu, gts8_pogo::kCmdGetMode, &mode, 1);
  }

  uint8_t crc[4] = {}, tcVer[6] = {}, tcCrc[2] = {}, tcRes[4] = {};
  uint32_t crc32 = 0;
  uint16_t tcMaj = 0, tcMin = 0, tcCrc16 = 0;
  if (mode != gts8_pogo::kModeException) {
    if (pogoRegRead(gts8_pogo::kEpMcu, gts8_pogo::kCmdCheckCrc, crc, 4) == 4)
      crc32 = uint32_t(crc[0]) | (uint32_t(crc[1]) << 8) | (uint32_t(crc[2]) << 16) | (uint32_t(crc[3]) << 24);
    if (pogoRegRead(gts8_pogo::kEpTouchpad, gts8_pogo::kCmdGetTcFwVersion, tcVer, 6) == 6) {
      tcMaj = uint16_t(tcVer[2]) | (uint16_t(tcVer[3]) << 8);
      tcMin = uint16_t(tcVer[4]) | (uint16_t(tcVer[5]) << 8);
      if (tcMaj != 0xffu || tcMin != 0u) {
        if (pogoRegRead(gts8_pogo::kEpTouchpad, gts8_pogo::kCmdGetTcFwCrc16, tcCrc, 2) == 2)
          tcCrc16 = uint16_t(tcCrc[0]) | (uint16_t(tcCrc[1]) << 8);
        if (pogoRegRead(gts8_pogo::kEpTouchpad, gts8_pogo::kCmdGetTcResolution, tcRes, 4) == 4) {
          const uint16_t ry = uint16_t(tcRes[0]) | (uint16_t(tcRes[1]) << 8);
          const uint16_t rx = uint16_t(tcRes[2]) | (uint16_t(tcRes[3]) << 8);
          if (rx >= 100 && rx < 8192 && ry >= 100 && ry < 8192) {
            gState.resX = rx;
            gState.resY = ry;
          }
        }
      }
    }
  }
  gts8_pogo_stats[5] = gts8_pogo_stats[5] + 1u;
  IOLog("gts8-pogo: ready (%s, %s): hw=%u model=%u fw=%u.%u mode=%u crc=%08x tc=%u.%u crc16=%04x res=%ux%u\n",
        gState.modelId == 1 ? "EF-DT630 Slim" : "EF-DT870 Keyboard+Touchpad",
        gUseBitBang ? "bitbang" : "SE18",
        hwRev, modelRaw, fwMaj, fwMin, mode, crc32, tcMaj, tcMin, tcCrc16, gState.resX, gState.resY);
  return true;
}

extern "C" void gts8_boost_activity(uint32_t hold_ms) __attribute__((weak_import));
int pollOneEvent(bool &handshaked) {
  const uint8_t pollHdr[3] = {0x03, 0x00, 0x01};
  uint32_t wst = 0, rst = 0;
  if (!pogoI2cWrite(pollHdr, 3, &wst)) {
    if (gDebug) IOLog("gts8-pogo: poll TX err %08x\n", wst);
    return -1;
  }
  IODelay(300);
  uint8_t hdr[3] = {};
  if (!pogoI2cRead(hdr, 3, &rst)) {
    if (gDebug) IOLog("gts8-pogo: poll RX hdr err %08x\n", rst);
    return -1;
  }
  const uint16_t total = uint16_t(hdr[0]) | (uint16_t(hdr[1]) << 8);
  const uint8_t epId = hdr[2];
  const int plen = (total >= 3) ? int(total - 3) : 0;

  if (plen <= 0 || plen > 100) {
    if (gDebug) IOLog("gts8-pogo: handshake trigger (total=%u ep=%02x)\n", total, epId);
    if (runHandshake()) {
      handshaked = true;
      return 1;
    }
    return -1;
  }

  uint8_t payload[104] = {};
  IODelay(300);
  if (!pogoI2cRead(payload, unsigned(plen), &rst)) {
    if (gDebug) IOLog("gts8-pogo: poll RX payload(%d) err %08x\n", plen, rst);
    return -1;
  }

  if (plen >= 3 && payload[0] == 0x03 && payload[1] == 0x00 && payload[2] == gts8_pogo::kEpAccessory) return 0;

  if (gDebug) {
    IOLog("gts8-pogo: evt ep=%u len=%d b=%02x %02x %02x %02x\n", epId, plen,
          payload[0], plen > 1 ? payload[1] : 0, plen > 2 ? payload[2] : 0, plen > 3 ? payload[3] : 0);
  }

  if (epId == gts8_pogo::kEpKeypad) {
    gts8_pogo_stats[10] = gts8_pogo_stats[10] + 1u;
    if (&gts8_boost_activity) gts8_boost_activity(350);
    gState.handleKeypad(payload, size_t(plen));
  } else if (epId == gts8_pogo::kEpTouchpad) {
    gts8_pogo_stats[11] = gts8_pogo_stats[11] + 1u;
    if (&gts8_boost_activity) gts8_boost_activity(350);
    gState.handleTouchpad(payload, size_t(plen), nowMs());
  } else if (epId == gts8_pogo::kEpHall) {
    const bool wasClosed = gState.hallClosed;
    gState.handleHall(payload, size_t(plen));
    if (wasClosed != gState.hallClosed)
      IOLog("gts8-pogo: hall cover %s (raw=%02x)\n", gState.hallClosed ? "CLOSED" : "OPEN", payload[0]);
  }
  return 1;
}

void updateLiveStats(bool attached, bool handshaked, bool conn) {
  const uint32_t attn = pinRead(gPinAttn) ? 1u : 0u;
  gts8_pogo_stats[4] = (attached ? 1u : 0u) | (handshaked ? 2u : 0u) | (conn ? 4u : 0u) |
                       (attn << 3) | (gState.hallClosed ? 16u : 0u) | (gUseBitBang ? 32u : 0u) |
                       (uint32_t(gState.modelId) << 8);
}

void pogoThread(void *, wait_result_t) {
  gState.emit = hidEmitCb;
  gState.sleepMs = sleepMsCb;
  gState.cbCtx = nullptr;

  // Let early USB boot complete TCS 2 vote, then unconditionally vote stock DTBO[4] ldoc8 (1.8V) & ldoc12 (1.8V).
  IOSleep(3000);
  voteStockBootRails();

  pinOut(gPinSwclk, false);
  pinOut(gPinNrst, true);
  pinOut(gPinVddo, true);
  IOSleep(150);

  bool attached = false;
  bool handshaked = false;
  bool scannedOnce = false;
  uint64_t detachStartMs = 0;
  uint64_t lastEventMs = 0;
  uint64_t lastHsRetryMs = 0;
  uint64_t lastSummaryMs = 0;
  unsigned i2cErrors = 0;
  unsigned hsRetries = 0;

  for (;;) {
    const bool conn = pinRead(gPinConn);
    updateLiveStats(attached, handshaked, conn);

    if (!attached) {
      if (!conn) {
        IOSleep(40);
        continue;
      }
      attached = true;
      handshaked = false;
      detachStartMs = 0;
      i2cErrors = 0;
      hsRetries = 0;
      gState.hallClosed = false;
      gState.touchpadEnabled = true;
      IOLog("gts8-pogo: keyboard attached (GPIO59=1, attn=%u), waiting for ATTN or handshake\n",
            pinRead(gPinAttn) ? 1u : 0u);
      lastEventMs = nowMs();
      lastHsRetryMs = lastEventMs;

      // Wait up to 600 ms for STM32 to pull ATTN LOW (tolerate transient snap-on contact bounce!)
      for (unsigned w = 0; w < 300; ++w) {
        if (!pinRead(gPinAttn)) {
          if (pollOneEvent(handshaked) > 0) lastEventMs = nowMs();
          if (handshaked) break;
        }
        IOSleep(2);
      }
      if (!handshaked) {
        handshaked = runHandshake(false);
        lastHsRetryMs = nowMs();
      }
      updateLiveStats(attached, handshaked, pinRead(gPinConn));
      continue;
    }

    if (!conn) {
      const uint64_t t = nowMs();
      if (!detachStartMs) {
        detachStartMs = t;
      } else if (t - detachStartMs >= 250) {
        IOLog("gts8-pogo: keyboard detached (GPIO59=0); keeping VDDO=1 for hotplug detect\n");
        gState.releaseAll();
        attached = false;
        handshaked = false;
        detachStartMs = 0;
        hsRetries = 0;
        scannedOnce = false;
        updateLiveStats(false, false, false);
        continue;
      }
      IOSleep(10);
      continue;
    } else if (detachStartMs) {
      detachStartMs = 0;
    }

    if (!handshaked) {
      // Guaranteed 1-time SE18 + GPIO bit-bang scan + sysboot 0x51 liveness check (never skipped by snap-on bounce!)
      if (!scannedOnce) {
        scannedOnce = true;
        runAndroidProbeXrayAndDualScan();
        if (runHandshake(false)) {
          handshaked = true;
          hsRetries = 0;
          lastEventMs = nowMs();
          continue;
        }
      }
      const uint64_t now = nowMs();
      if (!pinRead(gPinAttn)) {
        const int rc = pollOneEvent(handshaked);
        if (rc > 0) { lastEventMs = now; hsRetries = 0; }
      } else {
        const uint64_t interval = hsRetries < 3 ? 500ull : (hsRetries < 6 ? 2000ull : 5000ull);
        if (now - lastHsRetryMs >= interval) {
          lastHsRetryMs = now;
          const bool quiet = (hsRetries >= 3);
          if (runHandshake(quiet)) {
            handshaked = true;
            hsRetries = 0;
            lastEventMs = now;
          } else {
            ++hsRetries;
            if (hsRetries == 3) {
              if (!gUseBitBang) seGeniInit(false);
              vddoCleanCycle();
            } else if (hsRetries == 6) {
              if (!gUseBitBang) seGeniInit(false);
              mcuResetPulse();
            }
          }
        }
      }
      if (!handshaked && (!lastSummaryMs || now - lastSummaryMs >= 20000ull)) {
        lastSummaryMs = now;
        IOLog("gts8-pogo: diag1 [%s] | [%s]\n", gBootDiag, gRailDiag);
        IOLog("gts8-pogo: diag2 [%s] | [%s] | live conn=%u attn=%u ovp=%u/%u bb=%u fails=%u last=%08x\n",
              gXrayDiag[0] ? gXrayDiag : "no-xray", gScanDiag[0] ? gScanDiag : "no-scan",
              pinRead(gPinConn) ? 1u : 0u, pinRead(gPinAttn) ? 1u : 0u,
              gPinOvpPwr ? (pinRead(gPinOvpPwr) ? 1u : 0u) : 9u,
              gPinOvpSig ? (pinRead(gPinOvpSig) ? 1u : 0u) : 9u,
              gUseBitBang ? 1u : 0u, gts8_pogo_stats[6], gts8_pogo_stats[9]);
      }
      IOSleep(20);
      continue;
    }

    bool didWork = false;
    for (unsigned burst = 0; burst < 16 && !pinRead(gPinAttn) && pinRead(gPinConn); ++burst) {
      const int rc = pollOneEvent(handshaked);
      if (rc < 0) {
        if (++i2cErrors >= 5) {
          IOLog("gts8-pogo: %u consecutive I2C errors, reinitializing + pulsing NRST\n", i2cErrors);
          i2cErrors = 0;
          gState.releaseAll();
          if (!gUseBitBang) seGeniInit(false);
          mcuResetPulse();
          handshaked = false;
          hsRetries = 0;
          lastHsRetryMs = nowMs();
        }
        break;
      }
      i2cErrors = 0;
      didWork = true;
      lastEventMs = nowMs();
    }

    if (!didWork) {
      const uint64_t idleMs = nowMs() - lastEventMs;
      IOSleep(idleMs < 500ull ? 2u : 8u);
    }
  }
}

} // namespace

extern "C" void native_pogo_kbd_set_sink(void (*fn)(void *, uint64_t, uint32_t), void *ctx) {
  __atomic_store_n(&gKbdSinkCtx, ctx, __ATOMIC_RELEASE);
  __atomic_store_n(&gKbdSinkFn, fn, __ATOMIC_RELEASE);
  if (fn && ctx) gts8_pogo_stats[14] = gts8_pogo_stats[14] | 4u;
  else gts8_pogo_stats[14] = gts8_pogo_stats[14] & ~4u;
}

extern "C" void native_pogo_mouse_set_sink(void (*fn)(void *, uint64_t, uint32_t), void *ctx) {
  __atomic_store_n(&gMouseSinkCtx, ctx, __ATOMIC_RELEASE);
  __atomic_store_n(&gMouseSinkFn, fn, __ATOMIC_RELEASE);
  if (fn && ctx) gts8_pogo_stats[14] = gts8_pogo_stats[14] | 8u;
  else gts8_pogo_stats[14] = gts8_pogo_stats[14] & ~8u;
}

extern "C" bool gts8_pogo_start(void) {
  unsigned enabled = 1;
  PE_parse_boot_argn("gts8-pogo", &enabled, sizeof(enabled));
  if (!enabled) {
    IOLog("gts8-pogo: disabled (gts8-pogo=0)\n");
    return false;
  }
  PE_parse_boot_argn("gts8-pogo-debug", &gDebug, sizeof(gDebug));

  gGcc = ml_io_map(kGcc, 0x80000);
  gSe = ml_io_map(kSe, 0x4000);
  gPinConn   = ml_io_map(kTlmm + kPinConn   * 0x1000, 0x1000);
  gPinSda    = ml_io_map(kTlmm + kPinSda    * 0x1000, 0x1000);
  gPinScl    = ml_io_map(kTlmm + kPinScl    * 0x1000, 0x1000);
  gPinVddo   = ml_io_map(kTlmm + kPinVddo   * 0x1000, 0x1000);
  gPinAttn   = ml_io_map(kTlmm + kPinAttn   * 0x1000, 0x1000);
  gPinNrst   = ml_io_map(kTlmm + kPinNrst   * 0x1000, 0x1000);
  gPinSwclk  = ml_io_map(kTlmm + kPinSwclk  * 0x1000, 0x1000);
  gPinOvpPwr = ml_io_map(kTlmm + kPinOvpPwr * 0x1000, 0x1000);
  gPinOvpSig = ml_io_map(kTlmm + kPinOvpSig * 0x1000, 0x1000);
  if (!gGcc || !gSe || !gPinConn || !gPinSda || !gPinScl || !gPinVddo || !gPinAttn || !gPinNrst || !gPinSwclk) {
    IOLog("gts8-pogo: MMIO map failed\n");
    gts8_pogo_stats[0] = 0x80000001u;
    return false;
  }

  wr(gGcc, kVote2, rd(gGcc, kVote2) | kVoteCore | kVoteSAhb | kVoteMAhb | kVoteCore2x | kVoteS3);
  for (unsigned i = 0; i < 1000 && (rd(gGcc, kCbcrS3) & 0x80000000u); ++i) IODelay(1);
  const uint32_t cbS3 = rd(gGcc, kCbcrS3);
  const uint32_t fw = rd(gSe, FW_REV);
  gts8_pogo_stats[1] = cbS3;
  gts8_pogo_stats[2] = fw;
  if ((cbS3 & 0x80000000u) || ((fw >> 8) & 0xffu) != 3u) {
    IOLog("gts8-pogo: SE18 bus unusable (cbcr=%08x fw=%08x)\n", cbS3, fw);
    gts8_pogo_stats[0] = 0x80000002u;
    return false;
  }

  unsigned level = 0;
  const uint32_t dfsr = rd(gGcc, kRcgS3 + 0x14);
  gDfsCfg0 = rd(gGcc, kRcgS3 + 0x1c);
  gRcgCfg = rd(gGcc, kRcgS3 + 4);
  if (dfsr & 1u) {
    level = 8;
    for (unsigned i = 0; i < 8 && level == 8; ++i) {
      const uint32_t cfg = rd(gGcc, kRcgS3 + 0x1c + 4 * i);
      if (((cfg >> 8) & 7u) == 0 && (cfg & 31u) <= 1) level = i;
    }
    if (level == 8) {
      IOLog("gts8-pogo: no XO level in SE18 DFS table (dfsr=%08x)\n", dfsr);
      gts8_pogo_stats[0] = 0x80000003u;
      return false;
    }
  } else {
    wr(gGcc, kRcgS3 + 4, rd(gGcc, kRcgS3 + 4) & ~0x371fu);
    wr(gGcc, kRcgS3, rd(gGcc, kRcgS3) | 1u);
    for (unsigned i = 0; i < 100 && (rd(gGcc, kRcgS3) & 1u); ++i) IODelay(1);
    if (rd(gGcc, kRcgS3) & 1u) {
      wr(gGcc, kRcgS3, rd(gGcc, kRcgS3) | 2u | 1u);
      for (unsigned i = 0; i < 1000 && (rd(gGcc, kRcgS3) & 1u); ++i) IODelay(1);
      wr(gGcc, kRcgS3, rd(gGcc, kRcgS3) & ~2u);
    }
  }
  gClkLevel = level;
  gts8_pogo_stats[3] = level | ((dfsr & 1u) << 8);

  const uint32_t bConn = rd(gPinConn, 0), bConnIo = rd(gPinConn, 4);
  const uint32_t bAttn = rd(gPinAttn, 0), bAttnIo = rd(gPinAttn, 4);
  const uint32_t bVddo = rd(gPinVddo, 0), bVddoIo = rd(gPinVddo, 4);
  const uint32_t bNrst = rd(gPinNrst, 0), bNrstIo = rd(gPinNrst, 4);
  const uint32_t bSwc  = rd(gPinSwclk, 0), bSwcIo = rd(gPinSwclk, 4);
  wr(gPinSda, 0, 0);
  wr(gPinScl, 0, 0);
  IODelay(20);
  const unsigned rawSdaNoPull = pinRead(gPinSda) ? 1u : 0u;
  const unsigned rawSclNoPull = pinRead(gPinScl) ? 1u : 0u;

  snprintf(gBootDiag, sizeof(gBootDiag),
           "boot c=%x/%x a=%x/%x v=%x/%x n=%x/%x s=%x/%x np=%u/%u dfs=%x/%x",
           bConn, bConnIo, bAttn, bAttnIo, bVddo, bVddoIo, bNrst, bNrstIo, bSwc, bSwcIo,
           rawSdaNoPull, rawSclNoPull, gDfsCfg0, gRcgCfg);
  IOLog("gts8-pogo: %s\n", gBootDiag);

  wr(gPinSda, 0, (1u << 2) | 3u);
  wr(gPinScl, 0, (1u << 2) | 3u);
  wr(gPinAttn, 0, 0);
  wr(gPinConn, 0, 0);
  pinOut(gPinSwclk, false);
  pinOut(gPinVddo, true);
  pinOut(gPinNrst, true);
  IODelay(50);

  IOBufferMemoryDescriptor *mem = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
      kernel_task, IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPhysicallyContiguous), 4096, 0xfffffff000ULL);
  if (!mem || mem->prepare() != kIOReturnSuccess) {
    IOLog("gts8-pogo: DMA buffer alloc failed\n");
    gts8_pogo_stats[0] = 0x80000004u;
    return false;
  }
  gDmaVirt = static_cast<uint8_t *>(mem->getBytesNoCopy());
  gDmaPhys = mem->getPhysicalSegment(0, nullptr);

  const vm_offset_t smmu = ml_io_map(kSmmu, 0xd0000);
  if (!gDmaVirt || !gDmaPhys || !smmu) {
    IOLog("gts8-pogo: SMMU map failed\n");
    gts8_pogo_stats[0] = 0x80000005u;
    return false;
  }
  struct smmu_io io = {reinterpret_cast<void *>(smmu), smmuRd, smmuWr};
  struct smmu_plan plan = smmu_plan_bypass(&io, kQupSid, gDmaPhys, 4096);
  const char *smmuErr = smmu_configure_bypass(&io, &plan, kQupSid);
  if (smmuErr) {
    IOLog("gts8-pogo: SMMU bypass SID 0x%x failed: %s\n", kQupSid, smmuErr);
    gts8_pogo_stats[0] = 0x80000006u;
    return false;
  }

  seGeniInit(false);
  gts8_pogo_stats[0] = 1u;
  IOLog("gts8-pogo: SE18 I2C ready (cbcr=%08x fw=%08x dfs=%u lvl=%u smmu slot=%u bank=%u reuse=%d conn=%u attn=%u)\n",
        cbS3, fw, dfsr & 1u, gClkLevel, plan.slot, plan.bank, plan.reuse, pinRead(gPinConn) ? 1u : 0u, pinRead(gPinAttn) ? 1u : 0u);

  thread_t th = THREAD_NULL;
  if (kernel_thread_start(pogoThread, nullptr, &th) != KERN_SUCCESS) {
    IOLog("gts8-pogo: failed to start polling thread\n");
    gts8_pogo_stats[0] = 0x80000007u;
    return false;
  }
  thread_deallocate(th);
  return true;
}
#endif // GTS8_POGO_HOST_TEST
