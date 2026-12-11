# What was actually run, and what was not

Honest list, so nothing here is taken on trust.

## Run and verified

1. **The firmware compiles for the ESP32.** Built with `arduino-cli 1.6.0`,
   `--fqbn esp32:esp32:esp32`, ESP32 Arduino core 4.0.0, libraries PubSubClient 2.8,
   OneWire 2.3.8, DallasTemperature 4.0.6, ESP32Servo 6.0.0.
   Result: "Sketch uses 1012231 bytes (77%) of program storage space".
2. **The project runs in Wokwi.** Project https://wokwi.com/projects/483127287009978369 was
   started in the simulator and the serial monitor showed the model check, WiFi connect,
   `MQTT connected` and continuous `DATA,...` lines.
3. **MQTT works end to end.** A separate client connected to `wss://broker.hivemq.com:8884/mqtt`,
   subscribed to `pvtwin/+/telemetry` and received live telemetry from the running simulation.
4. **The model matches pvlib.** `python3 pv_twin.py` prints, at 1000 W/m2 and 25 C:
   nominal Pmp 19.94 W (pvlib 19.94 W, difference 0.00 %), true panel 20.13 W (pvlib 20.13 W,
   0.00 %); current at Vmp identical to 4 decimals.
5. **The Python engine produces the report figures.** `make_demo_log.py` (2880 samples, one day)
   then `plot_measured_vs_expected.py sample_log.csv` produced the four figures in
   `02_Python_Twin/figures/`. Clean-period mean absolute deviation 2.29 %, p95 8.70 % (707 samples, includes the two
   deliberate load sweeps); restricted to 08:00-16:00, mean absolute deviation 0.79 %, p95 1.70 %
   (304 samples). Dust/shade periods mean 34.2 %, 528 samples over the 15 % limit.
6. **The report renders.** DOCX built with python-docx and converted to PDF with LibreOffice;
   Arabic shaping and right-to-left layout checked by rendering page 2 to an image.

## Not verified

- **Not tested on real hardware.** No INA219, BH1750 or panel was used. The INA219 wiring in the
  report is from the datasheet and is not bench-tested.
- **The dashboard** was opened in a browser after the build and captured for `docs/images/`
  (light theme, dark theme, I-V tab). Its MQTT client is embedded in the page and uses the same
  broker and WebSocket URL proven in step 3; it was not left running against a device for a long
  soak, so long-run behaviour of the page itself is untested.
- **Wokwi's Library Manager versions may drift.** The project pins no versions in `libraries.txt`;
  the versions above are what the local build used.
- **The daily counter** on the simulator is a 24-hour `millis()` timer, not a real date, because
  the simulation has no RTC.

## Correction log (11 Dec 2026)

- **Statistics corrected.** The earlier claim "clean-period mean deviation 0.37 %, p95 3.3 %" was
  not reproducible from `sample_log.csv`. The true figures, recomputed from the shipped log, are in
  section 5 above and in report section 7: 2.29 % mean absolute and 8.70 % p95 over all clean
  samples, 0.79 % / 1.70 % over the 08:00-16:00 window.
- **False-alarm fix in the detector.** The deviation is now only evaluated below 0.90 Voc at the
  present G and T and while the operating point is settled; outside that window `dev_pct` is 0 and
  `dev_valid` is 0. Before this, turning the LOAD knob alone pushed the deviation to 20-45 % and
  fired the soiling alarm on a clean panel. Verified on a host build of the same firmware logic
  (`pv_model.h` unchanged): clean panel, G=500, T=30, LOAD at 300/640/900/1023 -> deviation
  -2.13 %, +0.20 %, gated, gated, no alarm; dust 0.3 -> 27.4 %, dust 0.5 -> 44.9 %,
  shade -> 57.4 %, alarm fires in every case.
- **What-if added** (`whatif=` command, `pvtwin/<dev>/whatif` topic) and the telemetry now carries
  `dev_valid` and `thr`.
- **README corrected:** DS18B20 is on GPIO14, not GPIO4.
- **diagram.json synced** to the live project; the 180-degree sentence was removed from the report.
