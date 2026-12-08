# XCAN PRO / PRO FD / FD Firmware for STM32F407ZGT6

Port of [`moonglow/pcan_pro_x`](https://github.com/moonglow/pcan_pro_x) for an **STM32F407ZGT6** development board with an `8 MHz` HSE crystal, dual `CAN1`/`CAN2` transceivers (`TJA1050`), internal Full-Speed PHY on `USB_OTG_HS` (`PB14`/`PB15`), and three active-LOW status LEDs, complete with a ready-to-open **Keil MDK-ARM v5** project and **STM32CubeMX** `.ioc` hardware definition.

---

## Hardware Pinout (`STM32F407ZGT6_BOARD`)

| Function | Pin | Notes |
|---|---|---|
| **HSE Crystal** | `PH0` / `PH1` | **8 MHz** (`PLL M=8, N=192, P=2, Q=4` -> `SYSCLK = 96 MHz`, `USB = 48 MHz`, `APB1 = 24 MHz`) |
| **USB OTG_HS (Internal FS PHY)** | `PB14` (`DM`) / `PB15` (`DP`) | `DEVICE_HS`, Full-Speed `PCD_SPEED_FULL`, `AF12`, VBUS sensing disabled (keeps `PB13` free) |
| **CAN1 (`U9` TJA1050)** | `PA11` (`RX`) / `PA12` (`TX`) | `AF9_CAN1`, `PA11` pull-up enabled |
| **CAN2 (`U11` TJA1050)** | `PB12` (`RX`) / `PB13` (`TX`) | `AF9_CAN2`, `PB12` pull-up enabled. **Ensure `P15` header jumpers connect `CAN2_RX`/`CAN2_TX` to `PB12`/`PB13`** |
| **LED0 (Device / USB Status)** | `PE3` | **Active-LOW** (`VCC3.3` -> `510R` -> LED -> GPIO) |
| **LED1 (CAN1 TX/RX Activity)** | `PE4` | **Active-LOW** shared channel TX/RX indicator |
| **LED2 (CAN2 TX/RX Activity)** | `PG9` | **Active-LOW** shared channel TX/RX indicator |

> **USB & Clock Note:** `USB_OTG_HS` runs on its embedded Full-Speed PHY (`12 Mbps`) with 6 device endpoints so **PCAN-Pro FD** (`PCAN_PRO_FD`) and **PCAN-Pro** (`PCAN_PRO`) dual-channel enumeration work cleanly without external ULPI PHYs, while avoiding the `PA11`/`PA12` pin conflict with `CAN1`.

---

## Building in Keil MDK-ARM v5

1. Open [`MDK-ARM/pcan_pro_stm32f407.uvprojx`](MDK-ARM/pcan_pro_stm32f407.uvprojx) in Keil uVision 5 (Arm Compiler 6 + `STM32F4xx_DFP`).
2. Select one of the three build targets from the target dropdown:
   - **`PCAN_PRO_FD`** *(recommended)* — Dual CAN (`CAN1` + `CAN2`), Classic CAN over PEAK Pro FD USB protocol.
   - **`PCAN_PRO`** — Dual CAN (`CAN1` + `CAN2`), Classic CAN over PEAK Pro USB protocol.
   - **`PCAN_FD`** — Single CAN (`CAN1`), Classic CAN over PEAK FD USB protocol.
3. Build (`F7`) and flash via SWD (`PA13`/`PA14`).

> **STM32CubeMX `.ioc`:** [`pcan_pro_stm32f407.ioc`](pcan_pro_stm32f407.ioc) captures the exact STM32F407ZGTx pinout and `96 MHz` clock tree for reference/inspection in CubeMX. Do **not** regenerate code directly over `Src/`, because `pcan_pro_x` implements its custom PEAK USB vendor stack and clock configuration directly in `Src/`.

---

## Building with GNU Arm Embedded (`arm-none-eabi-gcc`)

```bash
make pro_fd   # PCAN-USB Pro FD firmware (dual CAN) -> build-pro_fd/
make pro      # PCAN-USB Pro firmware    (dual CAN) -> build-pro/
make fd       # PCAN-USB FD firmware     (CAN1 only) -> build-fd/
```

Defaults in `Makefile`: `TARGET_VARIANT=STM32F407ZGT6_BOARD`, `TARGET_CRYSTAL=8`, `TARGET_USB_ID=HS`, `LDSCRIPT=STM32F407ZGTx_FLASH.ld`.

---

## Upstream Attribution & Port Fixes

- Upstream firmware by [`moonglow/pcan_pro_x`](https://github.com/moonglow/pcan_pro_x).
- Added `STM32F407ZGT6_BOARD` variant mapping (`Src/pcanpro_variant.h`), GPIO Ports `E`/`G` clock enable (`Src/main.c`), shared single-LED TX/RX channel state handling (`Src/pcanpro_led.c`), `STM32F407ZGTx_FLASH.ld`, `MDK-ARM/pcan_pro_stm32f407.uvprojx`, and `pcan_pro_stm32f407.ioc`.
- Fixed two bugs in `Src/pcanpro_can.c`: unsigned 32-bit timer subtraction order (`ts_ms - err_last_check`) in the 250 ms ESR polling check, and lower-bound clamping (`sjw >= 1`, `tseg1 >= 1`, `tseg2 >= 1`) in `pcan_can_set_bitrate_ex()`.
