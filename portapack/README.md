# PortaPack Drone Watch app

This is a **separate Mayhem external application** for a PortaPack H2/H2M. It
does not reuse the Qt desktop GUI and is not installed by copying it to the SD
card. It scans received signal strength over 2.4 GHz and 5.8 GHz in 5 MHz
steps. At the end of each scan, enter the physical compass heading and press
**MARK**. Repeating this while rotating a Yagi helps compare relative received
levels by heading.

It does not decode Remote ID, Wi-Fi, or BLE; does not determine a bearing
automatically; and reports raw relative RSSI rather than calibrated dBm. The
HackRF is a swept receiver, so each pass takes several seconds and can miss
short transmissions. RF activity is not proof of a drone.

## Integrating into a Mayhem source checkout

Copy `external/drone_watch/` into
`firmware/application/external/drone_watch/` in a Mayhem source tree. In
`firmware/application/external/external.cmake`:

1. Add `external/drone_watch/main.cpp` and
   `external/drone_watch/ui_drone_watch.cpp` to `EXTCPPSRC`.
2. Add `drone_watch` to `EXTAPPLIST`.

Build for the HackRF One target (used by PortaPack H2/H2M):

```sh
./mbt build --device hackrf-one
```

The Mayhem build tools may need network access to download the ARM toolchain.
Install/flash the resulting firmware only using Mayhem's current H2/H2M
instructions. This source has not yet been compiled with Mayhem's ARM toolchain
or tested on physical H2M hardware.
