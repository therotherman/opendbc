# Pre-AP opendbc port onto 1.0 base 66b400280 — WIP, BLOCKED
Copied: car/tesla/preap/, safety/modes/tesla_preap.h, dbc/tesla_preap.dbc.
Done: teslaPreap @39 (after mg @38), SAFETY_TESLA_PREAP 39U, hooks registered.
Remaining (audit S0-2/S1): rx_all hook absent in 1.0 safety_hooks (GTW emulation
tesla_preap.h:675 needs 1.0 hook port + tests), get_car signature, Bus.ap_pt,
CarState custom fields ordinals, paramsd fields verification, 0x214/0x2B9 gating,
cancel echo, RX checksum, gear init, test_tesla_preap green. Do not pin in openpilot yet.
