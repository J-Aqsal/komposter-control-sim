# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Commands

- Run: `python main.py [--config config.json] [--out output]` (needs numpy, matplotlib) — writes CSVs, PNGs, `metrics.csv`, `kesimpulan.txt` to `output/`.
- Test: `python -m pytest tests` (single: `python -m pytest tests/test_sim.py::test_pid_antiwindup`).

`AGENT.md` (Indonesian) holds the plant/controller/metric formulas. It still mentions a Neural Network controller; the owner dropped it, so don't implement it.

## What this builds

A simulator of the **main drum of a hot-rot composter** (Indonesian: komposter hotrot). Three measured variables, each driven by one actuator:

| Variable | Actuator | Error direction |
|----------|----------|-----------------|
| Temperature (°C) | Heater | direct `e = SP - PV` |
| O2 (%) | Blower | direct `e = SP - PV` |
| CO2 (%) | Exhaust fan | reverse `e = PV - SP` |

Per-step loop: `sensor -> controller -> actuator -> plant -> new state`. Actuator is ON when u > 0.5%. The CSV records `actuator_on` (0/1) and `actuator_value` (Qh / Fb / fan ratio).

## Requirements from the owner (these supersede AGENT.md where they differ)

- **Controllers to compare: PID (tuned by Ziegler–Nichols), PID (tuned by Tyreus–Luyben), and Fuzzy.** `AGENT.md` also mentions a Neural Network controller (`nn_model.py`), but the owner did not ask for it. Confirm before adding it.
- The owner left the **Fuzzy tuning method to Claude's judgment**. `AGENT.md` §1.3 gives the structure: Sugeno order-0, E {NB,NS,ZE,PS,PB} × dE {N,Z,P}, 15 rules, `u[k]=clip(u[k-1]+Δu·Δt,0,100)`. Document the chosen tuning approach.
- **All physical specs are dynamic, not hardcoded**: drum volume `V` and wall area `A`, compost mass `m` and `cp`, `U`, `Tamb`, `Qb`, heater `P_max`/`eff`, blower `Fb_max`, fan `Fe_max`, thresholds, O2/CO2 rates. Load them from `config.json`.
- **Setpoint and initial state are user-settable for each of the 3 variables.** AGENT.md defaults: Temp 55 °C (start 50), O2 21% (start 23), CO2 2% (start 8).
- Start with a plain/basic version first; polish later.

## Outputs

- Simulation results go to CSV under `output/`, one set per controller method.
- Charts are built from those CSVs and compare all three methods **in the same figure**. For example, one error plot per variable shows Fuzzy, PID-ZN and PID-TL lines together. Charts must be easy to read.
- Metrics per variable and method: response time (63.2% of step), rise time (10→90%), peak time, overshoot, settling time (±2% of SP), steady-state error (mean over the tail), IAE, ISE. Show them visibly on the charts.
- Produce a **conclusion** stating which controller is best for which variable (e.g. "for temperature, PID-ZN"). Derive it from the metrics, not hardcoded text.

## Architecture

- `config.json` — all physical specs, setpoints, initial values, per-variable `dt`/`duration`, relay settings.
- `plant.py` — `Plant(var, cfg)`: closed-form per-step update (AGENT.md 1.1); `step(u%)` returns `(actuator_on, actuator_value)`. `direction` gives the error sign. A setpoint is only reachable if it lies below the steady-state value at full actuator (for O2, `Cin - V*Ro2/Fb_max`), so the default O2 SP is 18 (not AGENT.md's 21) and start 12.
- `controllers.py` — `PID` (anti-windup, clip 0–100), `Fuzzy` (Sugeno order-0, E/dE normalised by step span and `Pu`; output scale `g` picked by IAE grid search in `main.tune_fuzzy`), `relay_autotune` (Åström–Hägglund → `Ku`,`Pu`), `tune_zn`/`tune_tl`.
- `main.py` — per variable: relay auto-tune → build 3 controllers → simulate → metrics (AGENT.md 1.5) → CSV + `{var}_response.png` (PV, error, metrics table) → rank-based conclusion.
