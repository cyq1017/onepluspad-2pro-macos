// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for the choice of the on-screen keyboard and HID keyboard classification.
#include "../OskPolicy.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>

static void testDeviceClassification() {
    // Non-keyboard HID devices and boundary usages are ignored.
    assert(!erhai_osk_is_external_keyboard(false, 0x046d, 0xc52b, "USB", 1u, 2u, true));
    assert(!erhai_osk_is_external_keyboard(false, 0x05ac, 0x024f, "USB", 0u, 0u, true));
    assert(!erhai_osk_is_external_keyboard(false, 0x05ac, 0x024f, "USB", 0u, 6u, true));
    assert(!erhai_osk_is_external_keyboard(false, 0x05ac, 0x024f, "USB", 1u, 0u, true));
    assert(!erhai_osk_is_external_keyboard(false, 0x05ac, 0x024f, "USB", 1u, 7u, true));   // Keypad (not Keyboard)
    assert(!erhai_osk_is_external_keyboard(false, 0x05ac, 0x024f, "USB", 2u, 6u, true));   // Non-Generic-Desktop page
    assert(!erhai_osk_is_external_keyboard(false, 0x05ac, 0x024f, "USB", 6u, 1u, true));   // Swapped page/usage

    // The tablet's own HID services (cover, buttons, USB debug HID, touch screen, stylus) publish Built-In.
    assert(!erhai_osk_is_external_keyboard(true, 0x22d9, 0x3869, "Serial", 1u, 6u, true));
    assert(!erhai_osk_is_external_keyboard(true, 0x1af4, 0x5055, "USB", 1u, 6u, true));
    assert(!erhai_osk_is_external_keyboard(true, 0x1234, 0x5678, "SPI", 1u, 6u, true));
    // Built-In wins over transport and vendor.
    assert(!erhai_osk_is_external_keyboard(true, 0x05ac, 0x029c, "Bluetooth", 1u, 6u, true));
    // Software/virtual keyboards never suppress OSK.
    assert(!erhai_osk_is_external_keyboard(false, 0x05ac, 0x024f, "Virtual", 1u, 6u, true));

    // Non-keyboard PrimaryUsage values (e.g. BLE styluses, mice, pointers, gamepads,
    // consumer remotes, and digitizers) are rejected by the primary-usage gate.
    assert(!erhai_osk_is_external_keyboard(false, 0x22d9, 0x386a, "Bluetooth Low Energy", 1u, 2u, true));  // OnePlus Pencil Pro
    assert(!erhai_osk_is_external_keyboard(false, 0x046d, 0xb034, "Bluetooth Low Energy", 1u, 2u, true));  // BLE Mouse
    assert(!erhai_osk_is_external_keyboard(false, 0x046d, 0xb034, "Bluetooth Low Energy", 1u, 1u, true));  // Pointer
    assert(!erhai_osk_is_external_keyboard(false, 0x054c, 0x0ce6, "Bluetooth", 1u, 5u, true));             // Gamepad
    assert(!erhai_osk_is_external_keyboard(false, 0x0000, 0x0000, "Bluetooth Low Energy", 12u, 1u, true)); // Consumer Control
    assert(!erhai_osk_is_external_keyboard(false, 0x056a, 0x037a, "USB", 13u, 2u, true));                  // Digitizer / Pen

    // Real external USB and Bluetooth keyboards with primary usage (1, 6) count, whatever their vendor.
    assert(erhai_osk_is_external_keyboard(false, 0x05ac, 0x024f, "USB", 1u, 6u, true));
    assert(erhai_osk_is_external_keyboard(false, 0x3434, 0x0404, "Bluetooth Low Energy", 1u, 6u, true));   // BLE keyboard
    assert(erhai_osk_is_external_keyboard(false, 0x046d, 0xb35b, "BluetoothLowEnergy", 1u, 6u, true));
    assert(erhai_osk_is_external_keyboard(false, 0x1af4, 0x0001, "USB", 1u, 6u, true));
    assert(erhai_osk_is_external_keyboard(false, 0x05ac, 0x029c, "Bluetooth", 1u, 6u, true));
    // The cover, attached or over Bluetooth, is ErhaiKeyboard's to report.
    for (const char *transport : {"Serial", "Bluetooth", "Bluetooth Low Energy"})
        assert(!erhai_osk_is_external_keyboard(false, 0x22d9, 0x3869, transport, 1u, 6u, true));
    // The first OnePlus Pencil calls itself a keyboard.
    assert(!erhai_osk_is_external_keyboard(false, 0x330a, 0x0001, "Bluetooth Low Energy", 1u, 6u, false));
}

static void testLetters() {
    const auto types = [](std::initializer_list<uint8_t> d) { return erhai_osk_types_letters(d.begin(), d.size()); };
    // The first OnePlus Pencil: five slots for F21 alone (#669).
    assert(!types({0x05, 1, 0x09, 6, 0xa1, 1, 0x85, 2, 0x95, 5, 0x75, 8, 0x15, 0, 0x25, 0x70, 0x05, 7, 0x19, 0x70, 0x29, 0x70, 0x81, 0, 0xc0}));
    // The boot keyboard of HID 1.11, appendix E.6: modifiers, LEDs, then six slots for the keys 0 to 101.
    assert(types({0x05, 1, 0x09, 6, 0xa1, 1, 0x05, 7, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0, 0x25, 1, 0x75, 1, 0x95, 8, 0x81, 2,
                  0x95, 5, 0x05, 8, 0x19, 1, 0x29, 5, 0x91, 2, 0x95, 6, 0x75, 8, 0x25, 0x65, 0x05, 7, 0x19, 0, 0x29, 0x65, 0x81, 0, 0xc0}));
    assert(types({0x05, 7, 0x19, 4, 0x2a, 0xff, 0, 0x81, 2}));     // a bit for each key, two-byte maximum
    assert(types({0x05, 7, 0x09, 4, 0x81, 2}));
    assert(!types({0x05, 7, 0x19, 0, 0x29, 0x65, 0x91, 0}));       // an output is not a key
    assert(!types({0x05, 9, 0x19, 1, 0x29, 5, 0x81, 2}));          // mouse buttons 1 to 5
    assert(!types({0x05, 7, 0x09, 4, 0x81, 3, 0x09, 0x70, 0x81, 2})); // constant padding input is not a key
    assert(!types({0x05, 7, 0x09, 4, 0x81, 3, 0x81, 2}));           // constant input clears state before next data input
    assert(types({0x05, 1, 0x0b, 4, 0, 7, 0, 0x81, 2}));           // extended 32-bit usage overrides global page
    assert(types({0x05, 1, 0x1b, 4, 0, 7, 0, 0x2b, 11, 0, 7, 0, 0x81, 2})); // extended 32-bit usage range
    assert(!types({0x05, 7, 0xfe, 4, 0xf0, 0x09, 4, 0x81, 2}));     // HID long item payload is skipped
    assert(!types({0x07, 7, 0, 1, 0, 0x09, 4, 0x81, 2}));           // 4-byte usage page > 0xffff does not wrap
    assert(!types({0xfe, 4, 0xf0, 0}));                             // truncated long item
    assert(!types({0x05, 7, 0x19, 0, 0x2a, 0xff}));                // cut short
    assert(!types({}));
}

static void testRules() {
    // Every row of the rules, with each of the facts a row does not look at both ways.
    for (unsigned bits = 0; bits < 8; ++bits) {
        for (const auto touchKeyboard : {ERHAI_TOUCH_ABSENT, ERHAI_TOUCH_STARTING, ERHAI_TOUCH_THERE, ERHAI_TOUCH_FAILED}) {
            const bool switchControl = bits & 1, keyboard = bits & 2, loginOrLocked = bits & 4;
            ErhaiOskTarget want;
            if (switchControl) want = {ERHAI_OSK_LEAVE, ERHAI_OSK_LEAVE};
            else if (keyboard) want = {ERHAI_OSK_OFF, ERHAI_OSK_OFF};
            else if (loginOrLocked) want = {ERHAI_OSK_LEAVE, ERHAI_OSK_ON};
            else if (touchKeyboard == ERHAI_TOUCH_FAILED) want = {ERHAI_OSK_ON, ERHAI_OSK_ON};
            else want = {ERHAI_OSK_ON, ERHAI_OSK_OFF};
            const ErhaiOskTarget target = erhai_osk_target({switchControl, keyboard, loginOrLocked, touchKeyboard});
            assert(target.touch == want.touch && target.system == want.system);
        }
    }
}

// The daemon starts the touch keyboard once, and only where it is wanted: after a failure the system does.
static void testStart() {
    ErhaiTouchKeyboard touch = ERHAI_TOUCH_ABSENT;
    assert(!erhai_osk_starts_touch(&touch, false) && touch == ERHAI_TOUCH_ABSENT);
    assert(erhai_osk_starts_touch(&touch, true) && touch == ERHAI_TOUCH_STARTING);
    for (const auto state : {ERHAI_TOUCH_STARTING, ERHAI_TOUCH_THERE, ERHAI_TOUCH_FAILED}) {
        touch = state;
        assert(!erhai_osk_starts_touch(&touch, true) && touch == state);
    }
}

// The system's keyboard through SEQUENCE: what is wanted, whether the keyboard is on, whether it has to be switched.
struct Step {
    ErhaiOskState wanted;
    bool enabled, switches;
};

static void testSystemKeyboard() {
    const Step sequence[] = {
        {ERHAI_OSK_OFF, true, true},      // at startup with a keyboard attached, still on from the last session
        {ERHAI_OSK_OFF, true, false},     // the user opened it
        {ERHAI_OSK_OFF, false, false},    // and closed it
        {ERHAI_OSK_ON, false, true},      // the only way to type
        {ERHAI_OSK_ON, true, false},
        {ERHAI_OSK_ON, false, true},      // the user closed it: it comes back
        {ERHAI_OSK_OFF, true, true},      // the touch keyboard or a real one is there
        {ERHAI_OSK_LEAVE, false, false},  // Switch Control is on
        {ERHAI_OSK_LEAVE, true, false},
        {ERHAI_OSK_ON, false, true},
    };
    ErhaiOskState last = ERHAI_OSK_LEAVE;
    for (const Step &step : sequence) assert(erhai_osk_switches(&last, step.wanted, step.enabled) == step.switches);
}

int main() {
    testDeviceClassification();
    testLetters();
    testRules();
    testStart();
    testSystemKeyboard();
    std::puts("osk policy PASS");
    return 0;
}
