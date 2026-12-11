# Solar PV Panel Performance Digital Twin

A single-diode model of a 20 W PV panel runs next to the panel's own measurements and predicts the power the panel should deliver at the voltage it is actually at. When the measured power stays more than 15 % below that prediction, the system reports soiling or shading.

Project 7, Faculty of Computers and Information, Mansoura University. The panel, sensors and ESP32 run in the Wokwi simulator; a Python copy of the same model is used for the model checks and the report figures.

## Demo

The live dashboard, light and dark theme. Both are the same run at 500 W/m², 30 °C, load near the maximum power point:

![Dashboard, light theme](docs/images/dashboard-light.png)

*Light theme. Measured 17.11 V, 0.522 A, 8.93 W; the twin expects 8.93 W at that voltage.*

![Dashboard, dark theme](docs/images/dashboard-dark.png)

*Dark theme, a few samples later: 17.12 V, 0.523 A, 8.95 W measured against 8.93 W expected, deviation +0.2 %.*

One simulated day from `02_Python_Twin/sample_log.csv`. Dust builds from 10:00 and is cleaned at 15:00, a short shading event sits at 12:10. The pink band is where the deviation is over 15 %:

![Measured vs modelled power over one simulated day](02_Python_Twin/figures/fig1_power_vs_time.png)

Measured power against the twin's prediction for the same sample. The dashed line is the 15 % alarm limit:

![Deviation scatter](02_Python_Twin/figures/fig2_measured_vs_expected.png)

The twin's I-V curves at three irradiance levels, 45 °C:

![I-V curves](02_Python_Twin/figures/fig3_iv_curves.png)

## How it works

The path a sample takes, with the topic names from `sketch.ino` on the edges:

```mermaid
flowchart TD
    subgraph SIM["Wokwi simulated parts"]
        S["LDR irradiance<br/>DS18B20 panel temp<br/>DUST knob"]
        LOAD["LOAD knob"]
    end
    subgraph FW["ESP32 firmware"]
        EMU["Panel emulator<br/>terminal V and I"]
        TW["Single-diode twin<br/>p_exp at the measured V"]
        GATE{"dev above threshold?"}
        AL["LED, buzzer,<br/>alarm state"]
    end
    S --> TW
    LOAD --> EMU
    EMU --> TW
    TW --> GATE
    GATE --> AL
    TW -- "pvtwin/pv-twin-01/<br/>telemetry" --> BRK[("broker.hivemq.com")]
    GATE -- "pvtwin/pv-twin-01/<br/>event" --> BRK
    BRK -- "telemetry, event,<br/>iv, whatif" --> DASH["Dashboard<br/>dashboard.html"]
    DASH -- "pvtwin/pv-twin-01/<br/>cmd" --> BRK
    BRK -- "sweep, threshold=,<br/>whatif=..." --> CMD["Command handler"]
    CMD -- "pvtwin/pv-twin-01/<br/>iv, whatif" --> BRK
```

The I-V curve on `pvtwin/<dev>/iv` is published either by the `sweep` command or by the SWEEP button, and the what-if answer only follows a `whatif=` command. The device also keeps a last will on `pvtwin/<dev>/status`, retained, so any MQTT client can tell a dead device from a quiet one.

### The panel model

`01_Wokwi_Project/pv_model.h` is a single-diode model with series and shunt resistance. It has no Arduino dependency, so the same header builds on a host:

```
I = IL - I0*(exp((V + I*Rs)/a) - 1) - (V + I*Rs)/Rsh,   a = n*Ns*k*T/q
IL = (G/Gref) * (Isc_ref + alpha_Isc*(Tc - 25))
I0 = I0_ref * (Tk/Tref)^3 * exp((q*Eg/(n*k))*(1/Tref - 1/Tk))
```

`I0_ref` is fixed by requiring the model to reproduce `Voc_ref` at 1000 W/m² and 25 °C, so the only inputs are the nameplate numbers. Current at a given voltage is found by bisection, the maximum power point by a dense sweep of the curve, and the operating point for a resistive load by bisecting `I(V) = V/R`. Nothing needs a Newton iteration, and nothing can fail to converge.

The panel is a 36-cell, 20 W module: `Isc_ref` 1.25 A, `Voc_ref` 21.60 V, `n` 1.30, `Rs` 0.35 Ω, `Rsh` 300 Ω.

### What is measured and what is modelled

Wokwi has no PV panel and no INA219. The sketch therefore contains a panel emulator (`emulateAndMeasure()`): it solves the same diode equation for a second, deliberately different parameter set (the "true" panel, `Isc_ref` 1.28 A, `Voc_ref` 21.75 V, `n` 1.35, `Rs` 0.45 Ω, `Rsh` 250 Ω) at the measured irradiance, the panel temperature and the load resistance set by the LOAD knob, then adds INA219-like noise (±0.4 % on voltage, ±0.5 % on current) and the same exponential filter a real build would use.

The twin that checks the measurement only knows the nameplate set. That separation is what keeps the test from being circular: the estimator does not have the parameters that generated the data. It is still the same model family on both sides, so agreement on the flat part of the curve is partly built in. On real hardware you replace `emulateAndMeasure()` with an INA219 read and the rest of the sketch stays as it is.

Physically simulated parts: the LDR module on GPIO32, the DS18B20 on GPIO14, the LOAD and DUST potentiometers, the two buttons, the servo, the LED and the buzzer. The PV PANEL potentiometer in the diagram is a placeholder that marks where the panel sits in the chain; the firmware does not read it, and the terminal voltage comes from the emulator and the LOAD knob.

### The deviation test

The twin predicts power at the measured terminal voltage, not at the maximum power point (`pvPowerAtV`), so the comparison does not move when the load moves along the curve:

```
dev = (p_exp_at_measured_V - p_measured) / p_exp_at_measured_V
```

The alarm latches when `dev` stays above the threshold for 3 consecutive samples and clears when it drops below 0.8 × threshold. The first 12 samples after boot are ignored so start-up transients cannot fire it. Default threshold 0.15, changeable at run time between 0.01 and 0.90.

The comparison is only meaningful on part of the I-V curve, so it is gated. `dev` is evaluated only when

- open-circuit voltage at the present G and T is above 1 V and the measured voltage is below 0.90 × Voc, and
- the operating point is settled: the filtered voltage moved less than 1 % of Voc since the previous sample.

Outside that window `dev_pct` is published as 0 with `dev_valid` 0, and the alarm state is held rather than cleared, so a real fault is not erased by turning a knob. The reason for the window is in the code: near Voc the curve is exponential, so 0.1 V of model error is a 20 to 30 % current error, and a clean panel with the load turned up would look soiled. Without the gate, sweeping the LOAD knob alone produced 20 to 45 % deviation and false alarms.

```mermaid
flowchart TD
    A["every 500 ms: read G, T, dust, shade"] --> B["emulator: V and I at the LOAD resistance"]
    B --> C{"Voc above 1 V and<br/>V below 0.90 Voc?"}
    C -- no --> Z["dev_pct = 0, dev_valid = 0<br/>alarm state held"]
    C -- yes --> D{"operating point settled?<br/>dV below 1 % of Voc"}
    D -- no --> Z
    D -- yes --> E["dev = (p_exp - p) / p_exp"]
    E --> F{"dev above threshold<br/>3 samples in a row?"}
    F -- yes --> G["fault = 1, event: fault"]
    F -- no --> H{"dev below 0.8 x threshold?"}
    H -- yes --> I["fault = 0<br/>event: cleared if it was set"]
    H -- no --> J["state unchanged"]
```

### What-if

`whatif=<G>,<T>,<dust>,<shade>` asks the twin what it would predict for hypothetical conditions, at the load resistance the panel is driving right now. It answers on `pvtwin/<dev>/whatif` with the clean-panel MPP and the power at the current load under the hypothetical dust and shade, and whether that would trip the alarm. No device state is touched: no counters, no filter state, no alarm.

### Telemetry loop

Every 500 ms the sketch reads irradiance, panel temperature, the dust knob and the shade button, filters them (exponential moving average: 0.25 new on V and I, 0.3 on G, 0.2 on T), runs the emulator, then the twin. Every 2 s it publishes one JSON sample. Daily energy is the integral of measured power; the performance ratio is measured energy divided by the energy a clean panel would have produced at its MPP over the same time. The tracker servo sweeps 90° ± 60° across the day when tracking is on and holds 90° when it is off.

## Components and wiring

Every part in `01_Wokwi_Project/diagram.json`, grouped by what it does here. The pin is the ESP32 pin the diagram wires it to, and `sketch.ino` uses the same number. Parts that exist only to make the simulation work are marked as such.

### Board

| Component | Wokwi type | Role in this circuit | Pins |
|---|---|---|---|
| ESP32 DevKit C V4 (`esp`) | `board-esp32-devkit-c-v4` | reads the sensors every 500 ms, runs the panel emulator, the diode model, the deviation test and the alarm, and publishes over WiFi and MQTT; 12-bit ADC | n/a |

### Sensing

| Component | Wokwi type | Role in this circuit | Pins | Real or simulated |
|---|---|---|---|---|
| LDR module (`ldr1`) | `wokwi-photoresistor-sensor` | irradiance; the sketch converts ADC counts to lux and lux to W/m² at 120 lux per W/m², capped at 1200 W/m² | AO → GPIO32, VCC → 3V3, GND | Simulated stand-in for the BH1750 in the report |
| DS18B20 (`temp1`) | `wokwi-ds18b20` | panel back temperature; the diagram starts it at 30 °C | DQ → GPIO14, VCC → 3V3, GND | Real part, same sensor goes on the panel back |
| 4.7 kΩ pull-up (`r_pullup`) | `wokwi-resistor` | OneWire pull-up, the DS18B20 does not work without it | 3V3 → GPIO14 | Real part |

### Panel and load

| Component | Wokwi type | Role in this circuit | Pins | Real or simulated |
|---|---|---|---|---|
| PV PANEL potentiometer (`pot_panel`) | `wokwi-potentiometer` (starts at 820) | marks where the panel sits in the chain; its wiper is wired to GPIO12 and to the LOAD potentiometer's supply node | SIG → GPIO12 | Simulation only. The firmware never reads GPIO12, so turning it changes nothing at run time; terminal voltage comes from the emulator and the LOAD knob |
| LOAD potentiometer (`pot_load`) | `wokwi-potentiometer` (starts at 640) | sets the load resistance the panel drives, 0.5–400 Ω on a log scale, which moves the operating point along the I-V curve | SIG → GPIO34, VCC → 3V3, GND | Simulation stand-in for the MOSFET electronic load |
| DUST potentiometer (`pot_dust`) | `wokwi-potentiometer` (starts at 0) | soiling 0–1; scales the light the panel sees by (1 − 0.85·dust) without changing what the LDR reads | SIG → GPIO35, VCC → 3V3, GND | Simulation only, since real soiling is physical |

### Control and indication

| Component | Wokwi type | Role in this circuit | Pins | Real or simulated |
|---|---|---|---|---|
| SHADE button (`btn_shade`, red) | `wokwi-pushbutton` | held down, 45 % of the light reaches the panel; a way to inject a shading event | GPIO25 → GND, `INPUT_PULLUP` | Simulation-only test input |
| SWEEP button (`btn_sweep`, green) | `wokwi-pushbutton` | publishes one I-V curve on `pvtwin/<dev>/iv` | GPIO26 → GND, `INPUT_PULLUP` | Would be a real button on a build |
| Alarm LED (`led1`, red) | `wokwi-led` | lit while the alarm is active | GPIO27 → anode | Real part |
| 220 Ω resistor (`r_led`) | `wokwi-resistor` | LED current limit | LED cathode → GND | Real part |
| Buzzer (`bz1`) | `wokwi-buzzer` | 2 kHz tone while the alarm is active | GPIO33, other leg → GND | Real part |
| Tracker servo (`servo1`) | `wokwi-servo` | single-axis tracker, 90° ± 60° across the day, held at 90° when tracking is off | PWM → GPIO13, V+ → 3V3, GND | Real part (SG90). On a real build give it its own 5 V supply and a common ground |

### Display

None. There is no display part in the diagram: the serial monitor and the MQTT dashboard are the readout. The report's upgrade path is an I2C OLED on GPIO21 and GPIO22.

### Labels

Twelve `wokwi-text` parts (ESP32, LDR, DS18B20, 4.7k, PV PANEL, LOAD, DUST, SHADE, SWEEP, ALARM, BUZZER, SERVO). They are canvas annotations, not components.

### Real-build parts that the simulator replaces

| Part | What it does | Why it is not in the diagram |
|---|---|---|
| PV panel, 20 W, 36 cells (Isc 1.25 A, Voc 21.6 V) | the thing being monitored | no Wokwi part; `emulateAndMeasure()` generates terminal voltage and current |
| INA219 | bus voltage to 26 V, current to 3.2 A, 0.1 Ω shunt, I2C on SDA GPIO21 / SCL GPIO22 | no Wokwi part; the emulator stands in and adds INA219-like noise (±0.4 % V, ±0.5 % I) |
| BH1750 | digital lux over I2C on GPIO21/22 | no Wokwi part; the LDR module stands in |
| MOSFET electronic load (e.g. IRFZ44N) | variable load that sweeps the operating point | replaced by the LOAD potentiometer |
| 0.1 Ω 1 % shunt | current sense for the INA219 | part of the INA219 chain, absent in the simulator |

To move to real hardware, replace `emulateAndMeasure()` with an INA219 read and add the BH1750; the rest of the sketch stays as it is. None of that wiring has been bench-tested.

## Running it

### Wokwi

The project is already built: <https://wokwi.com/projects/483127287009978369>

1. Press the green play button above the diagram.
2. Wait for `MQTT connected` in the serial monitor, then continuous `DATA,...` lines.
3. Drag the LOAD knob to move along the I-V curve.
4. Turn the DUST knob up: measured power falls, `dev_pct` climbs past 15 %, the LED and buzzer come on, and `ALARM,soiling_or_shading_detected` appears.
5. Hold SHADE for a shading event, press SWEEP for a full I-V curve.

To rebuild from this repository: open <https://wokwi.com/projects/new/esp32>, paste `sketch.ino` and `diagram.json`, create a new tab called `pv_model.h` and paste that file, then add `PubSubClient`, `OneWire`, `DallasTemperature` and `ESP32Servo` from the Library Manager. `01_Wokwi_Project/libraries.txt` lists the four libraries.

### Python twin

```
cd 02_Python_Twin
pip install -r requirements.txt
python3 pv_twin.py                       # model check, and a pvlib comparison if pvlib is installed
python3 make_demo_log.py > sample_log.csv   # one simulated day, 2880 rows
python3 plot_measured_vs_expected.py sample_log.csv   # writes figures/*.png
```

`pv_twin.py` has the same equations as `pv_model.h` and is used to cross-check them: `selftest()` prints Isc, Voc and Pmp for both parameter sets and, when pvlib is installed, the MPP from pvlib's Lambert-W solver for comparison. `plot_measured_vs_expected.py` also accepts a CSV of `DATA,...` lines from the serial monitor, so a real run can be plotted the same way.

### Dashboard

Open `03_Dashboard/dashboard.html` in a browser. It is one self-contained file: no build step, no CDN, and the MQTT client is embedded in the page, so the only thing it needs from the network is the WebSocket connection to the broker. It connects to `wss://broker.hivemq.com:8884/mqtt`, subscribes to `pvtwin/<dev>/telemetry`, `event`, `iv` and `whatif`, and publishes on `pvtwin/<dev>/cmd`. The device id is a variable at the top of the script (`pv-twin-01`).

What is on the page:

- a rail on the left that jumps to the overview, the power chart, the events and the commands;
- a Language switch (English / Arabic) that swaps every label, sets the page to right to left for Arabic, and keeps numbers in Latin digits;
- a Theme switch (Light / Dark);
- a short "how to use this" strip that can be dismissed;
- live readouts: voltage, current, measured power, expected power, deviation with its validity badge, the performance ratio ring, irradiance, panel temperature, dust, shade state, the twin's MPP and Vmp/Imp, load resistance, tracker angle, energy today and the sample count;
- a chart with two tabs, the last 120 samples of measured against expected, and the last I-V curve the device published;
- a recent events table fed from `pvtwin/<dev>/event`;
- commands: I-V sweep, reset energy, tracker on/off, a threshold slider from 5 % to 50 % that publishes `threshold=`, and the what-if panel, which publishes `whatif=` with the sliders' values and shows the answer from `pvtwin/<dev>/whatif`.

It does not pretend to have data it does not have. Before the first sample the hero says so and the chart shows a note; the I-V tab says there is no sweep yet; the command buttons stay disabled until the socket is connected; and a latched alarm stays visible until the device reports `cleared`, so a fault is not hidden by a fresh page load.

The I-V tab after a sweep command. The device publishes 64 points from 0 V to open circuit on `pvtwin/<dev>/iv`, computed from the panel emulator at the current irradiance, temperature, dust and shade:

![Dashboard, I-V tab after a sweep](docs/images/dashboard-iv.png)

*I-V tab after a sweep: the curve the device published.*

## MQTT reference

Public broker `broker.hivemq.com`, port 1883 from the ESP32, `wss://broker.hivemq.com:8884/mqtt` from the browser. Nothing is authenticated, so the device id is the only namespace. Change `DEVICE_ID` in `sketch.ino` if you see other devices on the same topics.

| Topic | Direction | Retained | Purpose |
|---|---|---|---|
| `pvtwin/<dev>/telemetry` | device → broker | no | one JSON sample every 2 s |
| `pvtwin/<dev>/iv` | device → broker | no | 64-point I-V curve, on command or on the SWEEP button |
| `pvtwin/<dev>/event` | device → broker | no | `fault` and `cleared` alarm events |
| `pvtwin/<dev>/status` | device → broker | yes | `{"state":"online"}`, plus the last will `{"state":"offline"}` |
| `pvtwin/<dev>/cmd` | dashboard → device | no | plain-text commands |
| `pvtwin/<dev>/whatif` | device → broker | no | answer to a `whatif=` command |

`<dev>` is `pv-twin-01` unless `DEVICE_ID` is changed.

Commands are plain text, matched by prefix, no JSON:

| Payload | Effect |
|---|---|
| `sweep` | publish one I-V curve on `pvtwin/<dev>/iv` |
| `reset_energy` | zero both energy counters and restart the daily timer |
| `tracker_on` | enable the servo's daily sweep |
| `tracker_off` | hold the servo at 90° |
| `threshold=0.20` | set the alarm threshold as a fraction; accepted between 0.01 and 0.90 |
| `whatif=800,45,0.40,0` | G [W/m²], T [°C], dust 0–1, shade 0 or 1; answer on `pvtwin/<dev>/whatif` |

Example with `mosquitto_pub`:

```
mosquitto_pub -h broker.hivemq.com -t pvtwin/pv-twin-01/cmd -m sweep
mosquitto_pub -h broker.hivemq.com -t pvtwin/pv-twin-01/cmd -m 'whatif=800,45,0.40,0'
```

Telemetry payload:

```json
{"device":"pv-twin-01","fw":"1.0.0","ms":10456,
 "v":17.14,"i":0.522,"p":8.95,
 "g":500,"t":30.0,
 "p_exp":8.92,"p_mpp":8.96,"vmp":16.76,"imp":0.535,
 "dev_pct":-0.2,"dev_valid":1,"thr":0.15,"pr":0.999,"e_wh":0.012,
 "fault":0,"shade":0,"dust":0.00,"load_r":16.0,"servo":90,"samples":21}
```

| Field | Meaning |
|---|---|
| `v`, `i`, `p` | measured terminal voltage [V], current [A], power [W] |
| `g`, `t` | irradiance [W/m²], panel back temperature [°C] |
| `p_exp` | twin prediction at the measured voltage [W] |
| `p_mpp`, `vmp`, `imp` | twin maximum power point for the same conditions |
| `dev_pct` | (p_exp − p) / p_exp, in percent |
| `dev_valid` | 1 inside the validity window, 0 outside |
| `thr` | current alarm threshold as a fraction |
| `pr` | performance ratio, measured energy / MPP-referenced ideal energy |
| `e_wh` | energy accumulated since the last daily reset [Wh] |
| `fault`, `shade`, `dust` | alarm state, shade button state, soiling knob 0–1 |
| `load_r`, `servo` | load resistance the panel drives [Ω], tracker angle [°] |
| `samples` | samples since boot |

Event payload: `{"event":"fault","dev_pct":34.2,"p_meas":5.71,"p_exp":8.68,"g":500,"t":30.1}`.

## Repository layout

```
.
├── 01_Wokwi_Project/
│   ├── sketch.ino              ESP32 firmware: sensors, emulator, twin, alarm, MQTT
│   ├── pv_model.h              single-diode model, no Arduino dependencies
│   ├── diagram.json            Wokwi parts and wiring
│   └── libraries.txt           the four Arduino libraries the sketch needs
├── 02_Python_Twin/
│   ├── pv_twin.py              same model in Python, with a pvlib cross-check
│   ├── make_demo_log.py        builds a simulated day of data
│   ├── plot_measured_vs_expected.py   log -> figures
│   ├── requirements.txt
│   ├── sample_log.csv          2880 rows, one simulated day (generated, not hardware)
│   └── figures/
│       ├── fig1_power_vs_time.png
│       ├── fig2_measured_vs_expected.png
│       ├── fig3_iv_curves.png
│       └── fig4_performance_ratio.png
├── 03_Dashboard/
│   └── dashboard.html          single-file live dashboard, no build step
├── 04_Report/
│   ├── Project7_Report_AR.pdf / .docx        Arabic technical report
│   ├── Project7_Explainer_AR.pdf / .docx     Arabic walk-through of the project
│   ├── build_report.py, build_explainer.py, build_blockdiagram.py
│   ├── report_content_1.py, report_content_2.py, explainer_content.py
│   └── figures/fig5_architecture.png / .svg
├── 05_Docs/
│   ├── MQTT_TOPICS.md          topics and payloads in full
│   ├── VERIFICATION.md         what was run, what was not
│   ├── FIX_EVIDENCE.txt        host-build evidence for the detector fix
│   └── README_START_HERE.md    simulator walk-through and what is simulated
├── docs/images/                screenshots used in this README
└── README.md
```

## Results

Model check at 1000 W/m² and 25 °C, printed once at boot by the firmware:

| Parameter set | Isc | Voc | Pmp | Vmp | Imp |
|---|---|---|---|---|---|
| twin (nameplate) | 1.249 A | 21.60 V | 19.94 W | 17.86 V | 1.116 A |
| panel emulator ("true") | 1.278 A | 21.75 V | 20.13 W | 17.83 V | 1.129 A |

`python3 pv_twin.py` reproduces both. With pvlib installed it also prints the MPP from pvlib's Lambert-W solver; the recorded difference is 0.00 % on Pmp and identical current at Vmp (`05_Docs/VERIFICATION.md`).

Live run in Wokwi, 500 W/m², 30 °C, load near the maximum power point (from the dashboard above):

| Quantity | Value |
|---|---|
| measured V, I, P | 17.11 V, 0.522 A, 8.93 W |
| twin at that voltage | 8.93 W |
| twin MPP | 8.96 W at 16.76 V, 0.535 A |
| deviation | −0.1 % to +0.2 % over the samples shown |
| performance ratio | 0.996 |
| alarm | clear, deviation valid |

Detector behaviour on a host build of the same `pv_model.h` and the same filter and gate logic (`05_Docs/FIX_EVIDENCE.txt`), at 500 W/m² and 30 °C, where Voc is 20.31 V:

| Case | Deviation | Alarm |
|---|---|---|
| clean panel, LOAD knob at 300 / 640 / 900 / 1023 | −2.13 %, +0.20 %, gated, gated | no |
| clean panel, whole knob range | max 2.27 % inside the validity window | no |
| dust 0.10 | +9.65 % | no |
| dust 0.30 | +27.42 % | yes |
| dust 0.50 | +44.86 % | yes |
| dust 0.70 | +61.82 % | yes |
| dust 0.90 | +78.23 % | yes |
| shade button held | +57.39 % | yes |

Before the validity gate existed, the same clean panel produced 20 to 45 % deviation and false alarms as the LOAD knob moved to the end of its range.

One simulated day, `02_Python_Twin/sample_log.csv`, 2880 samples at 30 s:

| Quantity | Value |
|---|---|
| clean samples (no dust, no shade) | 707 |
| mean absolute deviation, clean | 2.29 % |
| p95 absolute deviation, clean | 8.7 % |
| same, restricted to 08:00–16:00 | 0.79 % mean, 1.70 % p95, 304 samples |
| dust and shading periods | 34.2 % mean deviation, 656 samples, 528 above 15 % |
| performance ratio at the end of the day | 0.656 |

The clean figures include two deliberate load sweeps, which is where most of the tail comes from. The day's PR is low because the dust and shading events are counted in it; in the live run at steady conditions the ratio sits near 1.0.

## Limitations

- Nothing here has run on real hardware. No INA219, BH1750 or panel was used, and the real-build wiring in the report is from datasheets, not from a bench.
- In the simulator the panel's voltage and current are generated by the emulator inside the sketch. Only the sensors, knobs, buttons and servo are simulated parts. The measurement chain, filtering, model, alarm logic and MQTT payload are the same as a real build would use.
- The emulator and the twin share the same equations. They differ in parameters only, which stops the test from being circular but does not make it independent of the model form. Agreement on the flat part of the I-V curve is expected rather than earned.
- The deviation is only defined below 0.90 × Voc and while the operating point is settled. Near open circuit, and while the load is being moved, no deviation is reported and the alarm keeps its previous state.
- Uniform irradiance is assumed. There is no bypass-diode or partial-shading model, so a shaded string is treated as a whole panel at reduced light.
- The what-if endpoint answers with the twin's own parameters at the current load resistance. It is the model's view of a hypothetical condition, not a measurement and not a prediction for a different panel.
- The daily energy counter is a 24-hour `millis()` timer with no RTC. It restarts from zero on every reboot, and the counter is not persisted.
- The performance ratio is measured energy over MPP-referenced ideal energy for the same conditions. It is not an IEC 61724 PR.
- The MQTT broker is public, with no authentication and no TLS on the device side. Anyone can subscribe to the topics or publish commands to `pvtwin/pv-twin-01/cmd`. This is fine for a demo and not fine for anything else.
- The alarm threshold is a fixed 15 % of expected power. A real installation would tune it against sensor noise and the model's own accuracy at low irradiance.
- There is no display on the device. The serial monitor and the MQTT dashboard are the local readout; a 16x2 LCD would need six GPIOs, and an I2C OLED on GPIO21/22 is the intended upgrade.

## Author

Mohamed Elnemr<br>
Faculty of Computers and Information, Mansoura University

The technical report in `04_Report/` (`Project7_Report_AR.pdf`, written in Arabic) lists him as the author of the project. `05_Docs/VERIFICATION.md` records what was run and what was not.
