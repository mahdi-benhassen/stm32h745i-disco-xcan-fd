# stm32h745i-disco-xcan-fd

Dual-channel USB-to-CAN-FD adapter firmware for the **STM32H745I-DISCO** board, porting [moonglow/pcan_pro_x](https://github.com/moonglow/pcan_pro_x) (`PCAN_PRO_FD=1`, `INCLUDE_LIN_INTERFACE=1`) to STM32H745 dual-core (`CM7` + `CM4`) with hardware `FDCAN1`/`FDCAN2`.

## Hardware Mapping (STM32H745I-DISCO / MB1381)

| Subsystem | Assignment | Notes |
|---|---|---|
| **Power & Clock** | `PWR_DIRECT_SMPS_SUPPLY`, `VOS1`, `25 MHz` HSE | `CM7` = `400 MHz`, `HCLK/CM4/TIM2` = `200 MHz`, `PLL1Q` (`FDCAN`) = `80.0 MHz`, `PLL3Q` (`USB`) = `48.0 MHz` |
| **FDCAN1 (Channel 0)** | `PH13` (TX), `PH14` (RX) | Onboard 5 Mbps transceiver, 1280-word Message RAM offset `0` |
| **FDCAN2 (Channel 1)** | `PB13` (TX), `PB5` (RX) | Onboard 5 Mbps transceiver, 1280-word Message RAM offset `1280` |
| **USB OTG FS** | `CN13` (`PA11` DM, `PA12` DP) | Full-Speed `64 B` bulk composite descriptor, CherryUSB DWC2 with `OTG_FS_IRQHandler` |
| **Timestamp** | `TIM2` (32-bit, `PSC = 200 - 1`) | Free-running `1.0 µs` tick extended to 64-bit timestamps |
| **LEDs (Active-LOW)** | `LED1` (`PJ2`, Green) / `LED2` (`PI13`, Red) | `LED1` = device status, `LED2` = dual-channel CAN RX/TX activity |
| **Cortex-M4** | `CM4` idle loop (`__WFI()`) | Required for `DUAL_CORE_BOOT_SYNC_SEQUENCE` (HSEM wakeup) |

## CAN FD data phase

The 80 MHz controller presets are 0.5, 1, 2, 4, 5, 8 and 10 Mbit/s.
Initialization uses 2 Mbit/s. Unknown preset requests leave timing unchanged.
USB fast timing commands specify their own segments. CI checks both paths.

Check the [board revision](https://www.st.com/resource/en/schematic_pack/mb1381-h745xi-b01-schematic.pdf#page=8).
The [MCP2562FD](https://www.microchip.com/en-us/product/MCP2562FD) lists
8 Mbit/s maximum. Validate 8 Mbit/s on the bench. Testing 10 Mbit/s requires
a different physical setup rated for that speed.

For each supported test setup, use a terminated two-node bus at 500 kbit/s
nominal with BRS enabled. Exchange 64-byte frames in both directions, compare
sequence numbers and payloads, record error counters and measure the data bit
period with a scope. A successful software test alone cannot verify the bus.

## Building (CMake + Ninja + ARM GCC)

Configure and build both cores (`CM4` and `CM7`):

```bash
for core in CM4 CM7; do
  (cd "$core" && cmake --preset Release && cmake --build --preset Release --parallel)
done
```

Outputs (`.elf`, `.hex`, `.bin`, `.map`) are generated in `CM4/build/Release/` and `CM7/build/Release/`.

## Keil MDK (Arm Compiler 6)

Open `MDK-ARM/PCAN_STM32H745I.uvprojx` from a fresh checkout. Select
`PCAN_STM32H745I_CM4`, then **Rebuild all target files**. Repeat for
`PCAN_STM32H745I_CM7`. Both targets list the vendored CherryUSB group.
CM4 excludes it from the build. Only CM7 should compile `usbd_core.c`,
`usb_dc_dwc2.c` and `usb_glue_st.c`, once each. Keep the USB headers on CM7.

With ARM GCC on PATH, `python tests/check_mdk.py` checks the project structure
and compiles each target's C sources with its own defines and include paths.
Run the two MDK rebuilds to verify the assembler, scatter files and linker.

## Optional LVGL dashboard (experimental, CM7 CMake only)

The display is off by default. Standard firmware and Keil builds remain independent
of LVGL. To enable the read-only monitor, use a separate build directory with
ARM GCC 11 or newer, Ninja, CMake and an internet connection on first configure.

```bash
cmake -S CM7 -B CM7/build/LCD -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE="$PWD/gcc-arm-none-eabi.cmake" -DXCAN_DASHBOARD=ON
cmake --build CM7/build/LCD --parallel
```

Pair this CM7 image with the normal CM4 build. Pull request and manual
workflow runs package that pair separately in the `experimental-lcd` artifact. The screen shows the state of
both channels, nominal and FD data rates, estimated load, frame totals,
software errors and receive overflows. TX counts submissions to the controller.
Load is the protocol's estimate over a 250 ms interval. A failed display probe
leaves the transport running without the monitor.

The [Discovery port](https://github.com/lvgl/lv_port_stm32h745i_disco/tree/f2a7044165bed57ff262d84a0a2b9328dc69c75b)
supplies the ST display, I2C, touch identification and SDRAM drivers. This build
uses [LVGL 8.3.11](https://github.com/lvgl/lvgl/tree/v8.3.11). The CMake file
pins both archives by SHA-256. For offline builds set
`FETCHCONTENT_SOURCE_DIR_XCAN_BOARD` and `FETCHCONTENT_SOURCE_DIR_XCAN_LVGL`
to their extracted directories.

PLL3 runs at 480 MHz with Q / 10 for USB and R / 50 for the 9.6 MHz LCD clock.
PLL1Q remains at 80 MHz for CAN. The MPU maps 16 MiB of non-cacheable SDRAM.
The RGB565 framebuffer begins at 0xD0000000, a 12-line draw buffer at
0xD0080000 and a 48 KiB LVGL heap at 0xD0100000. There is no rendering in
interrupt handlers. The foreground services USB and CAN between display tiles.

Before enabling the feature in a release, compare the normal and LCD builds on
the same board. Verify USB reconnects, both channels under load, bus-off and
recovery, the full bitrate matrix below, frame loss and the 5 ms latency target.
Check that the LCD updates and the host counters agree during sustained traffic.

## Flashing (Dual-Core)

Both binaries **must** be programmed so `CM7` and `CM4` complete dual-core HSEM boot synchronization:

* **CM7 (`PCAN_STM32H745I_CM7.bin`):** Flash Bank 1 `0x08000000`
* **CM4 (`PCAN_STM32H745I_CM4.bin`):** Flash Bank 2 `0x08100000`

## USB Identity Configuration

This repository ships with open-source default USB identifiers (`VID 0x0483`, `PID 0x0011`, manufacturer `"XCAN"`, product `"XCAN-USB Pro FD"`) isolated in `CM7/App/pcan/pcan_usb_ids.h`. You can customize `PCAN_USB_VID`, `PCAN_USB_PID`, and the descriptor strings locally via `CM7/App/pcan/pcan_usb_ids.h` or CMake `-D` compiler definitions without editing driver sources.

## Checking the transport

CMake and the CM7 target in `MDK-ARM/PCAN_STM32H745I.uvprojx` use the same
vendored CherryUSB sources. See the [CI commands](.github/workflows/build-and-release.yml)
for the three GCC host tests. They exercise clock conversion, USB descriptor requests,
control transfers, command padding, split CAN FD records and transmit completion.
The tests use mocked peripherals. For a bench comparison with v1.0.0, keep the same
USB port, driver, bus, ECU and echo setting throughout.

1. Reconnect the board and check for two interfaces, 12 bulk endpoints with
   64-byte packets and no serial string index. The LIN interface is a placeholder.
2. Use two active nodes at the same nominal bitrate. Verify 250 kbit/s first
   with 11-bit and 29-bit frames in both directions. Check the bit period on
   the bus, then repeat across the 16 presets in `tests/test_timing.c`.
   At 800 kbit/s choose a host clock other than 30 MHz.
3. Record at least 100 matched 0x7E0 / 0x7E8 pairs. Compare host elapsed times
   and independent CAN timestamps separately. Report median, 95th percentile,
   maximum and frame loss. The 5 ms host target requires hardware measurements.
4. Repeat Classic CAN and CAN FD OpenBLT updates on both channels.

Each CAN IN transfer ends with a four-byte zero record. A single eight-byte
frame uses 40 bytes on USB. Only full-packet multiples need a terminating ZLP.
The command endpoint accepts collections of up to 512 bytes. After an end
marker, firmware ignores the rest of the packet and any full padding packets
up to that limit. A short packet can start the next collection even when the
host omitted a zero-length packet (ZLP).

### Checking both H745 channels in PCAN-View (#78)

1. Use two transceivers on the same correctly terminated test bus. Keep the
   same USB identifiers and driver as the baseline build. Open CH1 and CH2
   in normal (active) Classic CAN mode at 500 kbit/s.
2. Send standard ID `0x222`, DLC 8, data `11 22 00 00 00 00 00 88` every
   10 ms on CH2. Verify reception on CH1, then reverse direction. A host
   transmit count alone does not establish reception on the bus.
3. Reopen the channels in the opposite order and repeat. Check 250 kbit/s
   on both ends as a second point.
4. If a channel fails to start, capture USB OUT endpoint `0x01` from opening
   the first channel through the first send. In a CM7 debug build, inspect
   `pcan_device.can[i].invalid_timing` and `pcan_diagnostics[i]` (0 for CH1,
   1 for CH2). Record `start_failures`, `hal_error`, `cccr`, `nbtp`, `dbtp`,
   `last_error`, `data_last_error`, `tx_error_count`, `rx_error_count`,
   `pending` and `transmitted` before resetting the board. The last two
   values are FDCAN buffer bitmasks, not frame counts.

## Attribution

Based on the protocol and firmware architecture of [moonglow/pcan_pro_x](https://github.com/moonglow/pcan_pro_x), ported to STM32CubeH7 HAL `FDCAN` and [CherryUSB](Middlewares/Third_Party/CherryUSB/README.md) for STM32H745I-DISCO.
