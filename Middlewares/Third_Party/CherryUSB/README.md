# CherryUSB device subset

Vendored from [CherryUSB](https://github.com/cherry-embedded/CherryUSB/tree/44dc3c00f6987ff7de566da8fc69ce55578ff17d) at commit `44dc3c00f6987ff7de566da8fc69ce55578ff17d`.
See LICENSE for the Apache 2.0 license. Includes the device core, common headers,
the Synopsys DWC2 device controller and STM32 glue. The H745 configuration and
board integration are in CM7/App/pcan. No host stack, RTOS, DMA or submodule is required.

Local change in usb_dc_dwc2.c: select a compact seven-endpoint layout when the controller reports less than 1024 FIFO words or the FS-only size restriction applies.
