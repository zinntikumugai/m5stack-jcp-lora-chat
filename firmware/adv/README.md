# firmware/adv - Cardputer ADV

ESP32-S3 + Cap LoRa-1262 (U214). Rust on esp-idf-svc, SX1262 via lora-phy.

Status: not started. First milestone (M1 in spec/SPEC.md) is a serial-only
firmware that receives JCP frames and logs them - no display, no keyboard,
no transmission. This directory becomes its own ESP-IDF workspace and is
excluded from the host workspace in the repository root.
