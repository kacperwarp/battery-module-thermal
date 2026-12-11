# battery-module-thermal

Electro-thermal simulation of a Li-ion battery module in C++: how the charging current splits
between the cells, how much heat each cell produces and how the module warms up. Interactive
window (raylib) and a command-line runner that writes PNG maps and CSV files.

![Interactive window: 3C charge, one weak cell](docs/figures/gui_demo.png)

## Model

Module **4S6P**: 24 cylindrical 21700 cells, 4 groups in series, 6 cells in parallel in each group.
Top view (2D), potting compound between the cells, cold plate underneath.

1. **Current (Kirchhoff).** Every group carries the same current; inside a group it splits like
   in a current divider, `I_k = I * (1/R_k) / sum(1/R_j)`.
2. **Heat.** Each cell produces Joule heat `I^2 R`, spread over its grid nodes.
3. **Conduction (finite volumes, 1 mm grid, ~16k nodes).** For every node
   `C dT/dt = sum G_ij (T_j - T_i) - G_cool (T - T_plate) + q`, with the conductance between
   a cell and the potting taken from the harmonic mean of their conductivities.
   In matrix form `C dT/dt = -(K + G_cool) T + q + ...`, where **K is sparse and symmetric**.
4. **Time stepping: backward (implicit) Euler**, stable for any step:
   `(C/dt + K + G_cool) T_new = C/dt T_old + q + G_cool T_plate`.
   The matrix depends only on `dt` and the cooling, so it is **factorized once (sparse Cholesky,
   Eigen `SimplicialLDLT`)** and every step is just a forward/back substitution. This is what makes
   the live window smooth; changing the cooling slider triggers a new factorization.
5. **Coupling.** Cell resistance falls with temperature (Arrhenius). A warmer cell in a parallel
   group takes more current and heats up even more (positive feedback). Currents are updated
   after every step; the steady state is found by fixed-point iteration.

Parameters are typical values for a 21700 cell (20 mΩ at 25 °C, 5 Ah, 70 g) and a thermally
conductive potting, collected in [`src/core/params.hpp`](src/core/params.hpp). **This is an
illustrative model, not a model of a specific product.** Not included (yet): voltage and state of
charge, busbar resistance, 3D effects, coolant flow.

## Results (15 min of constant-current charging, from 25 °C)

| Cooling h [W/m²K] | 1C | 2C | 3C | 4C |
|---|---|---|---|---|
| 200  | 27.9 °C / 0.4 | 35.2 °C / 1.5 | 44.6 °C / 3.0 | 54.6 °C / 4.8 |
| 500  | 26.8 °C / 0.2 | 31.4 °C / 0.9 | 37.7 °C / 1.8 | 44.7 °C / 2.9 |
| 1000 | 26.0 °C / 0.1 | 28.9 °C / 0.4 | 33.0 °C / 0.8 | 37.9 °C / 1.4 |

Values: hottest point / temperature spread between cells (max − min cell mean) in K.

- Heat grows roughly with the square of the current: 4C gives ~10× the heat of 1C, not 4×.
- With weaker cooling the spread between cells grows faster than the mean temperature: the outer
  cells are cooled better, the inner ones get hotter, their resistance drops and they take more
  current (at 4C and h = 200: 19.1–20.6 A per cell instead of 20 A).
- **Weak cell** (resistance +50%, below, cyan): it carries *less* current (10 A instead of 15 A at
  3C) and stays cooler, while its neighbours in the same parallel group take over its share and
  become the hottest cells in the module. Other groups are not affected.

![3C, weak cell in group 2](docs/figures/map_3C_weak_cell.png)

Grid check: at 3C/h=500 the hottest point is 37.71 °C on the 1 mm grid and 37.56 °C on the
0.5 mm grid (0.4% of the temperature rise).

## Tests (GoogleTest)

- current divider for two cells; equal cells share equally; group current is conserved
- Arrhenius resistance (reference value, falls with temperature)
- uniform heating has the analytic steady state `T = T_plate + q / G_cool`, whatever the materials
- one implicit step conserves energy exactly (stored = generated − cooled)
- identical cells give a mirror-symmetric temperature field
- a weak cell changes the currents only in its own group
- a long transient converges to the steady-state solution
- cell area error of the grid falls when the grid is refined
- the PNG writer produces a valid file

## Build and run

Requires CMake ≥ 3.20 and a C++17 compiler. Eigen, GoogleTest, raylib and raygui are downloaded by
CMake (FetchContent).

```bash
cmake -S . -B build
cmake --build build -j
ctest --test-dir build                      # unit tests
./build/bpack_gui                           # interactive window
./build/bpack_sim --c-rate 3 --minutes 15 --weak 2,3 --out results/run   # PNG + CSV
./build/bpack_sim --c-rate 3 --steady       # steady state
```

`bpack_sim` options: `--c-rate`, `--minutes`, `--h` (cooling, W/m²K), `--weak ROW,COL` (0-based,
repeatable), `--dt` (s), `--dx-mm` (grid), `--steady`, `--out DIR`.
Build without the window (e.g. on a server): `-DBPACK_BUILD_GUI=OFF`.

**Window**
- *Scenario*: charging current (0–6C), cooling of the cold plate (effective heat transfer
  coefficient h, from natural air to intensive liquid cooling), charge duration (the run pauses at
  the end, Play continues beyond it). *Set defaults* restores 2C, 500 W/m²K, 15 min and no weak cells.
  *Find max C-rate* searches (bisection over full runs) for the largest current that keeps the
  hottest spot below 45 °C for the whole charge, with the current cooling and weak cells.
- *Time*: play/pause, +1 min, skip to the end, speed ×1–×100. *History* works like a video
  player: drag the handle (or click/drag on the temperature chart) to look at any recorded moment
  (every 10 s) and play it back; *Live* returns to the newest state. If you change a setting while
  looking at the past, Play continues the simulation from that moment with the new settings
  ("what if I had reduced the current at minute 5?") and replaces the later history.
  *Steady state* shows where the module ends up after a very long charge, and updates live while
  you move the sliders.
- Click a cell (on the map or its bar) to make it weak (+50% resistance); hover for its
  temperature, current, resistance and heat. Labels on the map: temperature or current.
- *Save PNG + CSV* writes the map, cell table and history to `results/`.
- The window can be resized or made fullscreen; the layout scales to fit.
- Keys: Space play/pause, → +1 min, R reset, F fullscreen.

Performance (Apple M3, 1 mm grid, 15.8k nodes): 900 time steps (15 min) take ~0.7 s including the
factorization; on the 0.5 mm grid (63k nodes) ~3.5 s.

## Structure

```
src/core/   params, geometry, electric (Kirchhoff), thermal (sparse FV solver),
            simulation (coupling), output (PNG writer, CSV, colour map) - no graphics
app/gui/    interactive window (raylib + raygui)
app/cli/    command-line runner
tests/      GoogleTest
```
