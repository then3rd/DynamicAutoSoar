# Hardware recommendations

| Item | Recommendation | Why / notes |
|---|---|---|
| Flight controller | **ARK FPV** (H743, IIM-42653 ±32 g, 36×36 mm, 7.5 g; ArduPilot hwdef `ARK_FPV`) | ±32 g IMU covers later high-speed phases. Fallback: Matek H743-WING/SLIM (ICM-42688 ±16 g, fine to ~12 g). Check the PWM output count (6–8 needed). |
| Other ±24–32 g IMUs ArduPilot supports | IIM-42653, ICM-45686, ICM-40609 (±32 g), BMI088 (±24 g) | ICM-42688 is ±16 g |
| Airspeed | MS4525DO-001PD (`ARSPD_TYPE 1`, ~106 m/s) or DLVR-L30D (`ARSPD_TYPE 11`, ~110 m/s) on an external pitot-static probe | Avoid DLVR-10in (~64 m/s) and SDP3x. Set `ARSPD_OPTIONS 0` (see `ds_common.parm`). |
| GPS | u-blox F9P RTK rover on DroneCAN plus an F9P base (survey-in), RTCM over telemetry | Height comes from GPS (`EK3_SRC1_POSZ 3`). Behaviour above 4 g is unproven: test in F0. Mount the antenna under a non-carbon section. |
| Telemetry | SiK / RFD900x | RTCM needs ~1–2 kB/s. The wind uplink is tiny. |
| RC | Separate link (ELRS etc.) with a mode switch, a 3-position main switch and a 2-position LAND switch | `RCx_OPTION 300`, `302` |
| Servos | Fast (≤0.1 s/60°), slop-free, HV metal-gear thin-wing digital servos, on a 2S LiFe pack with a high-current BEC | Slop and flutter at speed are the main structural risk |
| Airframe | Molded DS-rated glider or F3F racer with a ballast tube, 1.5–2 m span, Vc 14–17 m/s, (L/D)max 16–22 | Example (`dsoar-plan --vc 16 --ld 20 --nmax 12`): 10 m/s wind gives ~51 m/s and a 26 m radius. The site needs ~40–60 m of lee drop. |
| Ground wind sensor | Inexpensive RS485 Modbus ultrasonic plus a USB-RS485 dongle (`modbus` driver), ≥2 Hz | NMEA MWV units also work (`nmea_mwv`). DIY: ESP32 + cup/vane kit sending `{"spd":..,"dir":..}` over UDP (`udp_json`). Mast 2–3 m on the crest. |
| Ground computer | Laptop at the crest running mavlink-router or MAVProxy plus `dsoar-wx` | The bridge needs its own sysid (252) and sends no heartbeat |
