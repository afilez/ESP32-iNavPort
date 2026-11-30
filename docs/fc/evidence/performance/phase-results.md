# Performance remediation — phase results ledger

Shared: FC_C6_GY87, 160 MHz, ESP-IDF 5.5.6, -O2. Measurements are CPU-based
after Phase 0 (the pre-Phase-0 77% is wall-clock, not comparable as CPU).

| Phase | App bin SHA-256 | Bin B | IRAM .text B | system CPU% | control CPU% | imu CPU/Blk% | note |
|---|---|---:|---:|---:|---:|---:|---|
| baseline (wall) | 3c185f41 | 689024 | 59932 | 77 (wall) | 16.3 (wall) | 27.6 wall | pre-Phase-0 |
| 0 | 90632ce2 | 689264 | 59932 | 67 | 16.5 | 18.4 / 8.8 | CPU/blocked split |
| 1 | a731a73f | 691600 | 105900 | 54 | 11.4 | 13.8 / 9.0 | IRAM hot chain + ATAN_Q30 DRAM |
| 2 | 0903546b | 692000 | 105900 | 47 | 9.6 | 12.6 / 9.2 | paramChangeCount caches; zero-lookup gate |
| 3 | 40ac90bd | 696688 | 105900 | 48 | 9.9 | 12.7 / 9.2 | remove __divdi3: NO GAIN (bit-loop helper slower) |
| 4 | 80f93e08 | 688672 | 105900 | 46 | 9.7 | 11.8 / 9.1 | 100Hz soft-float removed |
| 5 | 7aefe39b | 682624 | 104814 | 46 | 9.7 | 11.0 / 9.2 | 802.15.4 + Wi-Fi IRAM opts off; lwIP forced by esp_http_client |
| 6 | 7aefe39b | 682624 | 104814 | 46 | 9.7 | 11.0 / 9.2 | no code change: block = I2C bus time (9.75% calc); IBUS wait required; deferred |
| 7 | d3225bea | 684224 | 104814 | 46 | 9.7 | 11.5 / 9.1 | q30Normalize hoist, PWM scale, baro table, GPS sqrt; small |
| 8 | d3225bea | 684224 | 104814 | 46 | 9.7 | 11.5 / 9.1 | evaluation only: keep -O2/1000Hz; QIO/LTO/assertions deferred |
| 6b | 4b7dd212 | 684224 | 104814 | 46 | 9.7 | 11.6 / 9.1 | removed blocking IBUS TX-done wait + blocking echo read (dead on C6); active path already non-blocking |
| 6c | 04577614 | 684352 | 104814 | 42 | 10.5 | 11.4 / 9.2 | IBUS: request-driven telemetry refresh + block read; rx-ibus 10.8->5.8 |
| 6d | 3ec23cd7 | 683008 | 104814 | 36 | 9.3 | 10.6 / 9.2 | config refactor: params bind to typed fields; deleted per-tick sync/caches; battery 9.4->8.3 (rest is ADC) |
| 6e | 6dc501a9 | 683088 | 104814 | 30 | 9.3 | 10.4 / 9.3 | ADC: 1 conversion/tick + 20-deep raw ring + calibrate once; battery 8.1->1.4 |
| 6f | f12a76fc | 683232 | 104814 | 39 | 15.4 | 13.4 / 9.2 | looptime now sets the control task period: default 5000 us = 200 Hz; only the scheduler 1 kHz structural ceiling bounds it (500 Hz showed 1212 late ticks; that is the user's choice) |
