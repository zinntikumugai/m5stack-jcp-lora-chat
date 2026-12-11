/* lora-phy / embedded-svc pull in defmt, whose `.defmt.end` marker
   section (2 bytes) is otherwise placed as an allocated orphan between
   .flash.appdesc and .flash.rodata. That splits the read-only data
   into two DROM image segments; the bootloader then maps only the
   last one ("Image contains multiple DROM segments"), the app
   descriptor reads garbage, and the 2026-12-11 LCD build hung at
   startup. Keep it as non-allocated metadata instead. */
SECTIONS
{
  .defmt.end 0 (INFO) : { KEEP(*(.defmt.end)) }
}
