/* Linker script to configure memory regions. */

SEARCH_DIR(.)
GROUP(-lgcc -lc -lnosys)

MEMORY
{
  FLASH (rx)     : ORIGIN = 0x26000, LENGTH = 0x6D000 - 0x26000

  /* SRAM required by S132 depend on
   * - Attribute Table Size
   * - Vendor UUID count
   * - Max ATT MTU
   * - Concurrent connection peripheral + central + secure links
   * - Event Len, HVN queue, Write CMD queue
   */ 
  /* KB Bridge: 1 peripheral link (ATT MTU 64, event length 6, 4 notifications queued) + 2 central
   * links (ATT MTU 67, event length 2). sd_ble_enable() asked for 0x20003890 with that (2026-11-26, the core's
   * debug level 1 prints it: FQBN=adafruit:nrf52:feather52832:debug=l1). Check it again after
   * changing the SoftDevice configuration in ble.cpp. */
  RAM (rwx) :  ORIGIN = 0x20003900, LENGTH = 0x20010000 - 0x20003900
}

SECTIONS
{
  . = ALIGN(4);
  .svc_data :
  {
    PROVIDE(__start_svc_data = .);
    KEEP(*(.svc_data))
    PROVIDE(__stop_svc_data = .);
  } > RAM
  
  .fs_data :
  {
    PROVIDE(__start_fs_data = .);
    KEEP(*(.fs_data))
    PROVIDE(__stop_fs_data = .);
  } > RAM
} INSERT AFTER .data;

INCLUDE "nrf52_common.ld"
