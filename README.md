<p align="center">
  <img src="assets/banner.svg" alt="RTR 160 Ignition Driver: same spark at any battery voltage" width="100%">
</p>

<p align="center">
  <img alt="MATLAB" src="https://img.shields.io/badge/MATLAB-R2026b-orange?style=for-the-badge&logo=mathworks&logoColor=white">
  <img alt="Simulink" src="https://img.shields.io/badge/Simulink-Simscape-0076A8?style=for-the-badge">
  <img alt="Tests" src="https://img.shields.io/badge/tests-83%20of%2089%20pass-brightgreen?style=for-the-badge">
  <img alt="Requirements" src="https://img.shields.io/badge/requirements-18%20of%2020%20groups-14b8a6?style=for-the-badge">
  <img alt="Status" src="https://img.shields.io/badge/status-simulation%20only-f59e0b?style=for-the-badge">
  <img alt="Licence" src="https://img.shields.io/badge/licence-MIT-blue?style=for-the-badge">
</p>

<p align="center">
  <b>A current-controlled, engine-aware ignition driver for the TVS Apache RTR 160 4V,<br>modelled end-to-end in MATLAB and Simulink.</b><br>
  Built by Team <b>Winners</b> for <b>TVS RiDE 2026 · Round 3</b>
</p>

> [!WARNING]
> **Simulation only.** Nothing here has been tested on a bench or a vehicle. The controller is a simulation release (v2.4.0): not certified, not hardware-tested.

---

## ⚡ The idea

Most ignition systems charge the coil for a **fixed time**. So the coil current swings with battery voltage: a fixed 3.62 ms dwell gives about **6.2 A at 9 V** but about **11 A at 16 V**. The coil has to be oversized for the worst case, the extra current turns into heat, and the margin is thin when the battery sags at cranking.

This project **stops charging at a target current (6.2 A)** instead. Only the dwell changes with voltage (about 3.6 ms at 9 V, about 1.8 ms at 16 V), and spark energy stays near **38 mJ** from 9 to 16 V.

<p align="center">
  <img src="assets/coil_current.png" alt="Coil current at different battery voltages, controller vs fixed dwell, and peak current and spark energy vs battery voltage" width="90%">
</p>
<p align="center"><sub>Left: coil current at 3000 rpm (approximate RL model). Right: peak current and spark energy from tests 1–5.</sub></p>

## 🏁 Results at a glance

| 🎯 Metric | ✅ Result |
|---|---|
| ⚡ Peak coil current, 9–16 V | **6.2 A** (fixed dwell: 11 A at 16 V) |
| 🔋 Stored coil energy | **76.5 mJ** vs 242 mJ for a fixed-dwell coil (**68 % lower**) |
| ✨ Spark energy, full-system runs | **≥ 20.3 mJ** (spec 20 mJ) |
| 📐 Spark angle error | **0.77°** worst case (limit 4°); **0.18° rms** with learned dwell trim vs 0.54° for RL-formula dwell (9 V, 6000 rpm) |
| 🔌 Secondary voltage margin | **2.59×** the worst requirement (spec 1.2×) |
| 🔧 Plug wear | spec met up to a 1.20 mm gap (need 1.00 mm) |
| 🧪 Verification | **89 tests**: 83 pass, 4 info-only, 2 open |

---

## 🧩 System overview

<p align="center">
  <img src="assets/architecture.png" alt="Block diagram: inputs, ign_wrap, ign_ctrl layers L1 to L4, low-side switch, coil and spark gap" width="85%">
</p>

The repo has four parts:

| | Part | What it is |
|---|---|---|
| 🏍️ | **Engine model** | Crank-angle-resolved (0.5°) single-cylinder RTR 160 4V model in MATLAB. It produces the six engine maps and the cycle signals. |
| 🧠 | **Controller** | `ign_ctrl.m`, a firmware-style layered design with fault codes, learning and an ML sensor monitor. |
| 🔌 | **Simulink circuit** | Battery, saturating coil, low-side switch, spark gap and sensor layer, with the controller in the loop. |
| ✅ | **Verification** | 89 tests traced to 20 requirement groups. |

---

## 🏍️ Engine model

TVS Apache RTR 160 4V: 159.7 cc, 62 × 52.9 mm, CR 10:1, 4-valve SOHC, port injection. The model covers slider-crank, throttle and air box, valves, Wiebe burn, Woschni heat loss, knock, a 60-2 crank wheel and spark breakdown voltage.

It is **calibrated to only two published points** (14.73 Nm at 7500 rpm and 17.55 PS at 9250 rpm) and lands at **14.50 Nm (−1.6 %)** and **17.42 PS (−0.7 %)**.

<p align="center">
  <img src="assets/engine_full_load.png" alt="Full-load torque and power, BSFC, volumetric efficiency, combustion and p-V diagram" width="90%">
</p>
<p align="center"><sub>Full-load performance: peak torque 14.62 Nm at 6500 rpm, peak power 17.42 PS (12.8 kW) at 9250 rpm, best BSFC 267 g/kWh at 4500 rpm.</sub></p>

### 🗺️ Engine maps feed the controller

Six maps over speed 1000–10 500 rpm × MAP 20–100 kPa: torque, BSFC, spark advance (9–45°), required breakdown voltage (2.4–19.9 kV), volumetric efficiency and exhaust temperature (880–1195 K). The spark map is the reference for the controller's rpm × MAP table, the breakdown voltage sets the voltage margin test, and MAP against speed and throttle is the reference for the sensor-fault monitor.

<p align="center">
  <img src="assets/engine_maps_contours.png" alt="Contour maps of torque, BSFC, spark advance, breakdown voltage, volumetric efficiency and exhaust temperature versus rpm and MAP" width="90%">
</p>

<details>
<summary><b>🌡️ Cold start, warm-up and transient runs</b> (click to expand)</summary>
<br>

<p align="center">
  <img src="assets/engine_dynamic.png" alt="Cold start idle, cold enrichment, oil friction warm-up, throttle step lambda, torque and MAP" width="90%">
</p>
<p align="center">
  <img src="assets/engine_transient.png" alt="Throttle step speed with in-cycle ripple, 60-2 wheel rpm measurement, brake torque and breakdown voltage per cycle" width="90%">
</p>

</details>

---

## 🧠 Controller

`ign_ctrl.m` is written like production ASW code: no dynamic allocation per tick, all tunables in one calibration function, all state in persistents, and a fail-safe output of gate 0 (coil off). It runs as a **10 µs task**.

| Layer | Contents |
|---|---|
| 🛡️ **L4** Diagnostics and safety | Fault-code latch, misfire count, limp-home, cam and sync-loss checks, on-the-go ML MAP-sensor monitor |
| ⚙️ **L3** Engine management | 2-D spark map (rpm × MAP), voltage-demand current target, ECT/IAT/idle/cranking/tip-in trims, knock retard |
| 🔥 **L2** Ignition driver | Angle-domain dwell scheduling, dwell table with learned trim, charge state machine, rev limiter |
| 📡 **L1** Signal processing | 60-2 crank decoder (gap, glitch, missing tooth), 8-tooth speed estimate, cam phase, 10-bit ADC model |
| 🔩 **L0** Hardware abstraction | ADC model, plant values read from the Simulink circuit, test hooks |

**Interface:** 12 inputs, 1 output (the coil gate). Four are required (time, coil current, battery, rpm). Eight are optional sensors (MAP, crank, cam, knock, TPS, ECT, IAT, enable).

```mermaid
stateDiagram-v2
    [*] --> ARMED
    ARMED --> CHARGE: gate on
    CHARGE --> DONE: switch-off, spark delivered
    DONE --> ARMED: next cycle
    ARMED --> FAULT
    CHARGE --> FAULT
    DONE --> FAULT
    FAULT --> ARMED: under-voltage self-releases
```

<table>
<tr>
<td width="50%" valign="top">

### 🚨 Five fault codes
1. Under-voltage
2. Over-current
3. Dwell timeout
4. Model cut-off
5. Current sensor implausible

Sustained sync loss drops the controller to time-based scheduling and then limp-home.

</td>
<td width="50%" valign="top">

### 🎓 It learns while running
- **Dwell trim** per battery voltage
- **Knock retard map**
- **Healthy MAP reading** per speed and throttle bin, to flag offset, gain, noise or stuck faults. It can swap in a virtual MAP value and tells a MAP fault from a TPS fault.

</td>
</tr>
</table>

### 🎛️ Spark timing and voltage margin follow the engine map

<p align="center">
  <img src="assets/spark_and_margin.png" alt="Controller spark advance table against engine model, and breakdown voltage margin versus engine speed" width="90%">
</p>
<p align="center"><sub>The controller spark table tracks the engine model at full load. The lowest available secondary voltage (51.6 kV, test 17) is 2.59× the worst requirement.</sub></p>

---

## 🔌 Simulink circuit

<p align="center">
  <img src="assets/simulink_circuit.png" alt="Simulink model of the ignition circuit with sensor layer, coil, switch and controller" width="100%">
</p>

| Stage | Details |
|---|---|
| 🔋 **Supply** | Battery source with 0.02 Ω resistance |
| 🌀 **Primary** | Saturating transformer, 3.8 mH, 1:100, 7 A saturation, plus harness inductance |
| 🔀 **Switch** | Low-side, 0.01 Ω on-resistance, 0.01 Ω shunt for current sensing, 400 V clamp diode |
| ⚡ **Secondary** | 11 kΩ, 20 pF parasitic capacitance, spark gap as a variable resistor (1 GΩ open, 12 kΩ arc) |
| 🧠 **Control path** | Inputs → 10-signal Mux → 10 µs Unit Delay → Interpreted MATLAB Function (`ign_wrap` → `ign_ctrl`) → gate |
| 📟 **Sensor layer** | Built by `build_sensor_layer.m` from plain Simulink blocks: MAP, TPS, ECT, IAT, knock, with a healthy/faulty switch (see `sensor_blocks.csv`) |

> [!NOTE]
> The coil block must be set to `L = 3.8e-3`, `L_sat = 3.93e-4`, `magnetic_flux_sat = 2.66e-2`.

---

## ✅ Verification

**89 tests, 18 of 20 requirement groups pass.** Requirements are traced to ISO 6518-2 (ignition measurements), ISO 16750-2 and -4 (supply and temperature) and an ISO 26262-style safe-state concept. See [`verification/requirements_trace.csv`](verification/requirements_trace.csv) and [`verification/test_all_runs.csv`](verification/test_all_runs.csv).

<p align="center">
  <img src="assets/test_summary.png" alt="Bar chart of test results by group: circuit and coil, crank decoding, full system, unit and supply, sensor monitor and gaps" width="75%">
</p>

| Status | Item | Detail |
|---|---|---|
| 🟡 Open | **R-G01**, tests 84 and 87 | The ML MAP monitor raises false alarms on healthy runs (6 of 40 and 5 of 30). The bias or engine-map check flags up to about 9.5 kPa error against a 6 kPa band. The noise check never fired. |
| ⚪ Not covered | **R-X01** | EMC, ISO 7637 transients, reverse polarity and ripple. Needs hardware. |

---

## 🚀 Quick start

**Requirements:** MATLAB with Simulink and Simscape (the circuit uses Simscape blocks). Results were produced on **R2026b**; the engine script runs on R2016b or newer.

```matlab
% 1. Generate the engine maps and cycle signals
Engine_model                 % set the DO_* switches at the top to skip slow sections

% 2. Build the sensor layer (once, if it is not already in the model)
build_sensor_layer

% 3. Run the verification suite
run_all_tests                % all 89 tests
run_all_tests(72:89)         % selected tests
run_all_tests('qual')        % qualification run: phases P0-P6, FMEA coverage, release decision
```

<details>
<summary><b>Notes on running the tests</b></summary>
<br>

- Add the repo to the MATLAB path first: run `addpath(genpath(pwd))` from the repo root.
- Tests 64–67 need the engine's `pl_*` export, so run the engine model first.
- Tests 27–33, 51–71 and 72–89 do not need a Simulink run.
- Edit **section 1 (CONFIG)** of `run_all_tests.m` to match your model name and logged signal names (`Icoil`, `Vsec`, `Vsw`, `Rgap_cmd`).
- To feed the circuit cam and knock from the engine model, set `ign_engine_cam_knock = true` in the base workspace.
- Results are saved to `test_result_v8.csv` and `test_all_runs.csv`.

</details>

## 📁 Repository layout

```
rtr160-ignition-driver/
├── engine/          Engine_model.m
├── controller/      ign_ctrl.m, ign_wrap.m
├── simulink/        ign_circuit.slx, build_sensor_layer.m, sensor_blocks.csv
├── tests/           run_all_tests.m
├── verification/    requirements_trace.csv, test_all_runs.csv
├── results/         engine plots and CSVs
├── assets/          images used in this README
└── docs/            Round 3 deck and its images
```

## ⚠️ Known limitations

- Simulation only. No bench or vehicle test yet.
- The ML monitor false alarms listed above.
- Cam and knock are not modelled in the circuit, so tests 75–78 are controller-level.
- ECT and IAT trims are assumed, not calibrated. The available-voltage figure behind the voltage-demand current target (`cal.Vavail`) is also assumed.
- Engine valve timing, lifts, rod length, volumes and wall temperatures are assumptions, not measured values.

## 👥 Team

**Team Winners** · TVS RiDE 2026

| | |
|---|---|
| 👑 Aditya | Team leader |
| 🛠️ Pranav Ganesh A | Team member |
| 🛠️ Palak Kumawat | Team member |

## 📄 Licence

Released under the [MIT Licence](LICENSE).

*This is an independent student project. It is not affiliated with or endorsed by TVS Motor Company.*
