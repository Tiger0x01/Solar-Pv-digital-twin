# MQTT topics and payloads

Broker: `broker.hivemq.com` port `1883` (plain MQTT, used by the ESP32).
Dashboard (browser) uses the same broker over WebSocket: `wss://broker.hivemq.com:8884/mqtt`.
Nothing is authenticated on the public broker, so the device id is the only namespace. Change
`DEVICE_ID` in `sketch.ino` if you see other people's data on the same topics.

| Topic | Direction | Retained | Purpose |
|---|---|---|---|
| `pvtwin/<dev>/telemetry` | ESP32 -> broker | no | one JSON sample every 2 s |
| `pvtwin/<dev>/iv` | ESP32 -> broker | no | full I-V curve (64 points), sent on command or on the SWEEP button |
| `pvtwin/<dev>/event` | ESP32 -> broker | no | `fault` / `cleared` alarm event |
| `pvtwin/<dev>/status` | ESP32 -> broker | yes | `{"state":"online"}` and the MQTT last-will `{"state":"offline"}` |
| `pvtwin/<dev>/cmd` | dashboard -> ESP32 | no | commands, see below |
| `pvtwin/<dev>/whatif` | ESP32 -> broker | no | answer to a `whatif=` command (what-if simulation) |

`<dev>` is `pv-twin-01` unless you change `DEVICE_ID`.

## telemetry
```json
{"device":"pv-twin-01","fw":"1.0.0","ms":10456,
 "v":17.14,"i":0.522,"p":8.95,
 "g":500,"t":30.0,
 "p_exp":8.92,"p_mpp":8.96,"vmp":16.76,"imp":0.535,
 "dev_pct":-0.2,"pr":0.999,"e_wh":0.012,
 "fault":0,"shade":0,"dust":0.00,"load_r":16.0,"servo":90,"samples":21}
```
- `v`,`i`,`p` measured terminal voltage [V], current [A], power [W]
- `g` irradiance [W/m2], `t` panel back temperature [C]
- `p_exp` twin prediction at the measured voltage [W]; `p_mpp`,`vmp`,`imp` twin MPP
- `dev_pct` (p_exp - p) / p_exp in percent
- `pr` performance ratio = measured energy / MPP-referenced ideal energy
- `e_wh` energy accumulated today [Wh]
- `fault` 1 while the alarm is active, `shade` 1 while the shade button is held, `dust` soiling knob 0..1
- `load_r` load resistance the panel is driving [ohm], `servo` tracker angle [deg]

## iv
```json
{"g":500,"t":30.0,"n":64,"v":[0.00,...],"i":[0.642,...]}
```
`v` and `i` are arrays of 64 points from 0 V to Voc.

## event
```json
{"event":"fault","dev_pct":34.2,"p_meas":5.71,"p_exp":8.68,"g":500,"t":30.1}
```
`event` is `fault` when the deviation stays above the threshold for 3 samples, `cleared` when it drops back.

## cmd
Plain text payloads, no JSON:
`sweep`, `reset_energy`, `tracker_on`, `tracker_off`, `threshold=0.20`, `whatif=<G>,<T>,<dust>,<shade>`
Example: `mosquitto_pub -h broker.hivemq.com -t pvtwin/pv-twin-01/cmd -m sweep`

## whatif
What-if simulation. The device answers with the power the twin predicts for hypothetical
conditions, at the load resistance it is driving right now. No device state is touched.
```
cmd   -> pvtwin/pv-twin-01/cmd     whatif=800,45,0.40,0
whatif<- pvtwin/pv-twin-01/whatif  {"g":800,"t":45.0,"dust":0.40,"shade":0,"load_r":32.8,
                                    "p_clean_mpp":12.31,"p_if_dirty":6.94,"dev_pct":43.6,"would_alarm":1}
```
