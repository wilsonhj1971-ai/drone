# Drone Radar C++ Port

This branch ports the Windows drone early-warning Python app to C++20 and Qt 6.
The portable detection core is shared by the Windows and future Raspberry Pi builds.

The standalone PortaPack H2/H2M firmware app is maintained separately under
[`portapack/`](portapack/README.md); it is not part of the Qt desktop target.

## Included

- ASTM Remote ID message parsing
- Radiotap and 802.11 beacon vendor-IE parsing
- OpenWrt monitor-mode TCP stream receiver
- Qt 6 BLE advertisement discovery
- `hackrf_sweep` process integration
- Baseline and SNR RF band detection
- Qt desktop GUI with target list and RF activity radar
- Remote ID and RF status aggregation

## Build on Windows

Requirements:

- Windows 10/11
- MSVC or MinGW with C++20 support
- Qt 6 Widgets, Bluetooth, Network
- CMake 3.20+
- `hackrf_sweep.exe` on `PATH` for RF sweep detection

```powershell
cmake -S . -B build -G "Ninja" -DCMAKE_PREFIX_PATH=C:/Qt/6.x.x/msvc2022_64
cmake --build build --config Release
build/Release/DroneRadar.exe
```

For the OpenWrt stream, run the TCP capture bridge on the router so it sends
pcap records to the Windows laptop/tablet on port `9000`.

## Wi-Fi capture

Native Windows Wi-Fi monitor capture is not universal. Install Npcap or WinPcap
and configure the capture adapter separately; the Python script's `WIFI_IFACE`
setting has no direct Windows-neutral C++ equivalent. The portable 802.11
beacon parser is available in `RemoteId.cpp`, and the `ROUTER` stream uses the
same parser.

## Run tests

```sh
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

## Safety

This software reports radio activity and Remote ID data. RF activity does not
prove that a drone is present, and lack of activity does not prove the absence
of a drone. A one-antenna HackRF system does not provide reliable bearing or
distance.
