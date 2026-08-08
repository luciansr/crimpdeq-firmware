MEMORY
{
  /*
   * Preserve the XIAO's factory MBR/SoftDevice and UF2 bootloader:
   *   0x00000..0x26FFF  MBR + S140 supplied with the board
   *   0x27000..0xF2FFF  application
   *   0xF3000..0xF3FFF  Crimpdeq calibration page
   *   0xF4000..0xFFFFF  Adafruit/Seeed bootloader and settings
   */
  /*
   * The application stops one page short of 0xE9000, which is reserved for the
   * boot journal (see `usb_diag::journal`). That page is deliberately the last
   * one the factory bootloader exposes through CURRENT.UF2 on its mass-storage
   * volume, which is what makes the journal readable from the host without a
   * probe, without USB in the application, and without the application even
   * being able to run.
   */
  FLASH : ORIGIN = 0x00027000, LENGTH = 0x000C2000
  /*
   * Give S140 its maximum 64 KiB dynamic-RAM allowance. The configured
   * 185-byte ATT MTU and eight-entry HVN queue do not fit the 0x6000-byte
   * minimum used by Seeed's generic linker script: sd_ble_enable reports
   * NRF_ERROR_NO_MEM before the application can advertise. This conservative
   * boundary still leaves 192 KiB for the application; it can be tightened
   * later once USB/RTT logging exposes S140's exact requested address.
   */
  RAM   : ORIGIN = 0x20010000, LENGTH = 0x00030000
}

_stack_start = ORIGIN(RAM) + LENGTH(RAM);
