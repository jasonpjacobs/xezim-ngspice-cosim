# Ngspice + Xezim Mixed-Signal Co-Simulation (PoC)

Lockstep mixed-signal co-simulation between **Ngspice** (`libngspice`) and **Xezim** (IEEE 1800 SystemVerilog via VPI), using SystemVerilog User-Defined Nettypes (`nettype`) and typed **couplers** instead of Verilog-AMS `connectrules`.

Each SPICE `.subckt` is instantiated inside a generated SystemVerilog wrapper module. Electrical interface parameters (`t_rise`, `t_fall`, `r_out`, `c_drv`, `vtt`, `r_tt`, `c_load`, `r_src`, `v_min`/`v_max`, thresholds) travel directly on the SV UDN wires, so the testbench can set or modify them at runtime.

Demo site: https://jasonpjacobs.github.io/xezim-ngspice-cosim/ ([`docs/index.html`](docs/index.html))

## Requirements

- **Ngspice** with shared library (`libngspice.dylib` / `libngspice.so`)
- **Xezim** (`xezim` on `PATH`, with `include/vpi_user.h`)
- **Python 3.12+** (stdlib only, no third-party packages)
- **C compiler** (`clang` or `gcc`)

## Quick Start

```bash
make          # builds vpi/ams_vpi.dylib (or .so on Linux)
make demo     # generates SV wrapper and runs the 3-bit IDAC co-sim
```

Open `docs/index.html` in a browser (or enable GitHub Pages on `/docs`) to view the block diagram, interactive waveforms, and source files.

## Couplers

Three domain-typed UDNs ([`sv/ams_pkg.sv`](sv/ams_pkg.sv)) and nine lowercase coupler primitives ([`sv/ams_couplers.sv`](sv/ams_couplers.sv)). Direction is relative to the SPICE DUV:

| Coupler | UDN | Direction | SPICE Element | Key Fields |
| :--- | :--- | :--- | :--- | :--- |
| `l2v_in` | `ams_v_net` | SV `logic` → SPICE `V` | Ramp `V` + `S` switch (`r_out`/`r_z`) + opt `c_drv` | `val`, `vdd`, `vss`, `v_x`, `t_rise`, `t_fall`, `r_out`, `r_z`, `c_drv` |
| `r2v_in` | `ams_v_net` | SV `real` → SPICE `V` | Slewed `V` + `r_out` + opt `c_drv` | `v`, `t_slew`, `r_out`, `c_drv` |
| `v2l_out` | `ams_v_net` | SPICE `V` → SV `logic` | Opt `c_load`, `r_tt`→`vtt`; `0.5*(VDD+VSS)` trigger | `val`, `v`, `hyst`, `c_load`, `r_tt`, `vtt` (`1'bx` on supply brownout) |
| `v2r_out` | `ams_v_net` | SPICE `V` → SV `real` | Opt `c_load`, `r_tt`→`vtt`; `v_tol` filter | `v`, `vtt`, `r_tt`, `c_load`, `v_tol` |
| `sup_in` | `ams_sup_net` | SV `real`/`logic` ↔ Rail | Ramp `V` + `r_src` (5 Ω) + `0 V` ammeter + opt `l_bond`/`c_decap` | `en`, `v_nom`, `v_pin`, `i_sup`, `r_src`, `v_min`, `v_max` |
| `l2i_in` | `ams_i_net` | SV `logic` → SPICE `I` | Ramp `I` + `r_out` + opt `c_drv` | `val`, `i_on`, `i_off`, `t_rise`, `t_fall`, `r_out`, `c_drv` |
| `r2i_in` | `ams_i_net` | SV `real` → SPICE `I` | Slewed `I` + `r_out` + opt `c_drv` | `i`, `t_slew`, `r_out`, `c_drv` |
| `i2r_out` | `ams_i_net` | SPICE `I` → SV `real` | `0 V` ammeter → `r_tt` → `vtt` + opt `c_load` | `i`, `vtt`, `r_tt`, `c_load`, `i_tol` |
| `i2l_out` | `ams_i_net` | SPICE `I` → SV `logic` | `0 V` ammeter → `r_tt` → `vtt`; Schmitt `i_ih`/`i_il` | `val`, `i`, `i_ih`, `i_il`, `vtt`, `r_tt` |

All drivers default `c_drv = 0`. Output couplers (`v2l_out`, `v2r_out`, `i2r_out`, `i2l_out`) and `sup_in` use `inout` UDN ports so the testbench drives load/termination/threshold config and reads back SPICE values on the same net.

## Repository Layout

- [`sv/ams_pkg.sv`](sv/ams_pkg.sv) — `ams_v_net`, `ams_sup_net`, `ams_i_net` UDNs, resolvers, and driver/config helpers
- [`sv/ams_couplers.sv`](sv/ams_couplers.sv) — 9 coupler primitives
- [`vpi/ams_vpi.c`](vpi/ams_vpi.c) — Xezim IEEE 1800 VPI bridge (auto-discovers couplers at startup, syncs over Unix socket)
- [`wrapgen.py`](wrapgen.py) — parses SPICE `.subckt` and emits the SV wrapper (with bus grouping)
- [`cosim.py`](cosim.py) — `libngspice` `ctypes` driver, SPICE deck elaborator, and 1 fs lockstep coordinator
- [`run_demo.py`](run_demo.py) — runs wrapper generation, co-sim, scoreboard check, and CSV export
- [`demo/idac_core.sp`](demo/idac_core.sp) — 3-bit current-steering IDAC + resistor divider + comparator + mirror
- [`demo/bin2therm.sv`](demo/bin2therm.sv) — 3-bit binary to 7-bit thermometer encoder RTL
- [`demo/idac_core_wrap.sv`](demo/idac_core_wrap.sv) — generated SV wrapper binding all 15 SPICE pins
- [`demo/tb_idac.sv`](demo/tb_idac.sv) — self-checking SV testbench (sweep, trim, gain scaling, brownout/recovery)
- [`docs/index.html`](docs/index.html) — static demo page with block diagram, interactive waveforms, and source tabs

## Synchronization Notes

- **Rollback safety:** `GetVSRCData` and `GetISRCData` evaluate stored ramp segments as a pure function of simulation time `t`, so Ngspice `redo_step` retries never corrupt digital-to-analog edges.
- **Accepted steps only:** Analog-to-digital crossings and real readbacks are committed to Xezim strictly from `SendData` (which Ngspice invokes only on accepted transient timesteps), with linear crossing-time interpolation to 1 fs.
- **Current limitation:** Passive element values (`r_out`, `c_drv`, `r_tt`, `c_load`, `r_src`, `l_bond`, `c_decap`) are read from the UDN at startup and baked into the SPICE deck; voltage, current, timing, and threshold fields are runtime-mutable.
