Written by the app's "Install over USB" together with the firmware file, at the same addresses the
Arduino IDE uses (ESP32 board package 3.3.12, Waveshare ESP32-S3 Zero, default partition scheme):
  0x0      bootloader.bin   (from CaseThrower.ino.bootloader.bin; DIO, 80 MHz, 4 MB)
  0x8000   partitions.bin   (from CaseThrower.ino.partitions.bin)
  0xe000   boot_app0.bin    (starts the firmware in app0)
  0x10000  the firmware     (CaseKicker-<version>.bin)
Settings (0x9000-0xdfff) are not written, so they are kept.
If the board package or partition scheme changes, replace these three files from a fresh build
(Sketch > Export Compiled Binary).
