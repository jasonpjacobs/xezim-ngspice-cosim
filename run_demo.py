"""End-to-end 9-coupler IDAC showcase runner (Ngspice <-> Xezim)."""

from __future__ import annotations

import csv
import shutil
import sys
from pathlib import Path

POC_DIR = Path(__file__).resolve().parent
if str(POC_DIR) not in sys.path:
  sys.path.insert(0, str(POC_DIR))

from cosim import run_cosim
from wrapgen import PortBinding, generate_sv_wrapper, parse_spice_subckt


def export_csv(path: Path, times: list[float], waves: dict[str, list[float]]) -> None:
  keys = sorted(waves.keys())
  with path.open("w", newline="", encoding="utf-8") as fh:
    writer = csv.writer(fh)
    writer.writerow(["time_s", *keys])
    for idx, t in enumerate(times):
      writer.writerow([f"{t:.12g}", *(f"{waves[k][idx]:.12g}" for k in keys)])


def main() -> None:
  spice_file = POC_DIR / "demo" / "idac_core.sp"
  rtl_file = POC_DIR / "demo" / "bin2therm.sv"
  tb_file = POC_DIR / "demo" / "tb_idac.sv"
  gen_wrap_file = POC_DIR / "demo" / "idac_core_wrap.sv"
  csv_file = POC_DIR / "demo" / "idac_waves.csv"

  # 1. Generate the SV wrapper with 7-bit bus grouping & all 9 coupler flavors.
  subckt = parse_spice_subckt(spice_file, "idac_core")
  sv_wrapper = generate_sv_wrapper(
    subckt,
    bindings={
      "vdd": PortBinding("sup_in"),
      "ibias": PortBinding("r2i_in"),
      "vref": PortBinding("r2v_in"),
      "itrim": PortBinding("l2i_in"),
      "therm": PortBinding("l2v_in", width=7),
      "iout": PortBinding("i2r_out"),
      "vout": PortBinding("v2r_out"),
      "gt_mid": PortBinding("v2l_out", vdd_node="vdd", vss_node="0"),
      "imon": PortBinding("i2l_out"),
    },
    wrapper_name="idac_core_wrap",
  )
  gen_wrap_file.write_text(sv_wrapper, encoding="utf-8")
  print(f"Generated SV wrapper: {gen_wrap_file}\n")
  print(sv_wrapper)

  # 2. Run lockstep mixed-signal co-simulation (VPI auto-discovers all 15 coupler instances).
  xezim_bin = shutil.which("xezim") or "/Users/jasonjacobs/work/tools/xezim/bin/xezim"
  result = run_cosim(
    spice_subckt_file=spice_file,
    sv_files=[rtl_file, gen_wrap_file, tb_file],
    top_module="tb_idac",
    t_stop=70e-9,
    t_step=100e-12,
    max_step=100e-12,
    xezim_bin=xezim_bin,
  )

  flavors_seen = sorted({c.flavor for c in result.couplers})
  print(f"Auto-discovered {len(result.couplers)} coupler instances covering {len(flavors_seen)} flavors: {', '.join(flavors_seen)}")

  print("\n--- Xezim SV Testbench Output ---")
  print(result.xezim_stdout.strip())

  export_csv(csv_file, result.analog_times, result.analog_waves)
  print(f"\nExported {len(result.analog_times)} SPICE points to {csv_file}")

  if "ALL 9 COUPLER CHECKS PASSED (0 errors)!" not in result.xezim_stdout:
    raise SystemExit("IDAC scoreboard did not pass!")


if __name__ == "__main__":
  main()
