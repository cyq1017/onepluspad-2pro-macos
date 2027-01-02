// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../CoverScan.h"
#include <cassert>

int main() {
    // Attach -> known lookup -> detach within 31 s: stopScan fires and stale timer does not start a scan.
    {
        CoverScan s = {};
        CoverScanAction a = coverSetAttached(&s, true);
        assert(a.startLook && !a.stopScan);
        a = coverStartKnown(&s);
        assert(a.timerGeneration == 1 && !s.scanning);
        const uint64_t knownGen = a.timerGeneration;

        a = coverSetAttached(&s, false);
        assert(a.stopScan && !s.attached && !s.scanning);

        a = coverTimerFired(&s, knownGen);
        assert(!a.startScan && !a.stopScan);
    }

    // Attach -> scan -> detach: stops active scan immediately and ignores old scan timer.
    {
        CoverScan s = {};
        coverSetAttached(&s, true);
        CoverScanAction a = coverStartScan(&s);
        assert(a.startScan && s.scanning && a.timerGeneration == 1);
        const uint64_t scanGen = a.timerGeneration;

        a = coverSetAttached(&s, false);
        assert(a.stopScan && !s.scanning);

        a = coverTimerFired(&s, scanGen);
        assert(!a.startScan && !a.stopScan);
    }

    // Attach -> detach -> re-attach: stale generation ignored, new generation triggers scan.
    {
        CoverScan s = {};
        coverSetAttached(&s, true);
        const uint64_t oldGen = coverStartKnown(&s).timerGeneration;
        coverSetAttached(&s, false);
        assert(coverSetAttached(&s, true).startLook);
        const uint64_t newGen = coverStartKnown(&s).timerGeneration;
        assert(newGen != oldGen);

        CoverScanAction a = coverTimerFired(&s, oldGen);
        assert(!a.startScan && !a.stopScan);
        a = coverTimerFired(&s, newGen);
        assert(a.startScan && !a.stopScan);
    }

    // Bluetooth off clears scanning and invalidates pending timer; power-on while detached does nothing.
    {
        CoverScan s = {};
        coverSetAttached(&s, true);
        const uint64_t scanGen = coverStartScan(&s).timerGeneration;
        assert(s.scanning);

        CoverScanAction a = coverBluetoothChanged(&s, false);
        assert(!a.startLook && !s.scanning);
        a = coverTimerFired(&s, scanGen);
        assert(!a.startScan && !a.stopScan);

        a = coverBluetoothChanged(&s, true);
        assert(a.startLook);
        assert(!coverSetAttached(&s, false).startLook);
        a = coverBluetoothChanged(&s, true);
        assert(!a.startLook);
    }

    // Discovering a cover cancels pending timer and stops active scan.
    {
        CoverScan s = {};
        coverSetAttached(&s, true);
        const uint64_t scanGen = coverStartScan(&s).timerGeneration;
        CoverScanAction a = coverDidDiscover(&s);
        assert(a.stopScan && !s.scanning);
        a = coverTimerFired(&s, scanGen);
        assert(!a.startScan && !a.stopScan);
    }

    // Duplicate attach state is a no-op.
    {
        CoverScan s = {};
        assert(!coverSetAttached(&s, false).stopScan);
        assert(coverSetAttached(&s, true).startLook);
        assert(!coverSetAttached(&s, true).startLook);
    }

    return 0;
}
