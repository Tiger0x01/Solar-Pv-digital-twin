# Project 7 - Solar PV Panel Performance Digital Twin

Two ways to run it. Start with the online project, it is already built.

## 1. Open the project (fastest)

1. Open https://wokwi.com/projects/483127287009978369 (signed in as Mohamed Alnemr).
2. Press the green **play** button at the top of the diagram pane ("Start the simulation").
3. Wait for the serial monitor under the diagram to print `MQTT connected` and then `DATA,...` lines.
4. Drag the **LOAD** knob to move the operating point along the I-V curve.
5. Turn the **DUST** knob up to simulate soiling: measured power falls, `dev_pct` climbs past 15 %,
   the red LED and the buzzer come on, and an `ALARM,soiling_or_shading_detected` line appears.
6. Hold the **SHADE** button for a shading event. Press **SWEEP** to publish a full I-V curve.
7. Open `03_Dashboard/dashboard.html` in a browser on the same machine to watch the same numbers live.

The live readout in the simulator is the serial monitor and the MQTT dashboard. There is no LCD part in the diagram (a 16x2 LCD needs six GPIOs, which would force wires across the board); on the real build add an I2C OLED on GPIO21/22.

The **PV PANEL** knob at the top of the left column is a potentiometer standing in for the panel's output terminals, because Wokwi has no PV panel part. It gives the panel a visible place in the chain: its wiper feeds the sense point and the LOAD knob. The electrical behaviour itself still comes from the firmware model, so turning the PV PANEL knob does not change any reading: the firmware never reads its wiper (GPIO12), and the terminal voltage comes from the emulator and the LOAD knob. Say this plainly if it comes up in the viva.

## 2. Build it again from these files

1. Go to https://wokwi.com/projects/new/esp32
2. Paste `01_Wokwi_Project/sketch.ino`, `01_Wokwi_Project/pv_model.h` and `01_Wokwi_Project/diagram.json`
   into their tabs (create `pv_model.h` with the "+" next to the file tabs).
3. Open the **Library Manager** tab and add: `PubSubClient`, `OneWire`, `DallasTemperature`,
   `ESP32Servo`. This writes `libraries.txt` for you; the copy in this folder shows the result.
4. Press play.

## What is simulated and what is modelled - read this before the viva

Wokwi has no PV panel, no INA219 and no BH1750. The supported-parts list (docs.wokwi.com,
"Supported Hardware") has the DS18B20, the photoresistor module, potentiometers, the servo
and the buzzer, so those are real simulated parts. The panel and the current sensor are not there,
so:

- **Physical in the simulator**: irradiance (LDR module on GPIO32), panel back temperature (DS18B20 on
  GPIO14), the load knob and the dust knob (potentiometers), the two buttons, the servo, the
  LED and the buzzer.
- **Modelled in firmware**: the panel's electrical behaviour. A panel emulator inside the sketch
  solves the single-diode equation for the "true" panel at the measured irradiance and temperature and
  at the load resistance set by the LOAD knob, then adds INA219-like noise. Those are the numbers the
  twin "measures".
- **Why**: a real INA219 measures the panel the same way, so the measurement chain, the filtering,
  the model, the deviation logic and the MQTT payload are all identical to the real build; only the
  source of V and I differs. The emulator and the twin deliberately use different parameter sets
  (the twin only knows the nameplate), so the soiling detection is not circular.
- **On real hardware**: replace `emulateAndMeasure()` with an INA219 read (the wiring is in the report,
  SDA=21, SCL=22) and add a BH1750 next to the LDR. Nothing else in the sketch changes.

## Files
```
01_Wokwi_Project/   sketch.ino, pv_model.h, diagram.json, libraries.txt
02_Python_Twin/     pv_twin.py, make_demo_log.py, plot_measured_vs_expected.py, sample_log.csv, figures/
03_Dashboard/       dashboard.html
04_Report/          Arabic technical report (docx + pdf) and the figures used in it
05_Docs/            this file, MQTT_TOPICS.md, VERIFICATION.md
```
