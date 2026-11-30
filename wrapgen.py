"""SPICE-to-SystemVerilog AMS wrapper generator using typed UDN couplers.

Parses a SPICE `.subckt` definition and generates a SystemVerilog wrapper module
with domain-typed UDN ports (`ams_v_net`, `ams_sup_net`, `ams_i_net`), optional
bus grouping (`therm_0..therm_6` -> `input ams_v_net therm [7]`), and lowercase
coupler instances (`l2v_in`, `r2v_in`, `v2l_out`, `v2r_out`, `sup_in`, `l2i_in`,
`r2i_in`, `i2l_out`, `i2r_out`).
"""

from __future__ import annotations

import argparse
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

# Maps coupler flavor -> (SV port direction, SV UDN nettype)
# Output couplers & sup_in are `inout` so TB can drive load/termination/threshold
# config directly on the UDN wire and read SPICE sense values back on the same wire.
COUPLER_PORT_TYPES: dict[str, tuple[str, str]] = {
  "l2v_in":  ("input ", "ams_v_net"),
  "r2v_in":  ("input ", "ams_v_net"),
  "v2l_out": ("inout ", "ams_v_net"),
  "v2r_out": ("inout ", "ams_v_net"),
  "sup_in":  ("inout ", "ams_sup_net"),
  "l2i_in":  ("input ", "ams_i_net"),
  "r2i_in":  ("input ", "ams_i_net"),
  "i2l_out": ("inout ", "ams_i_net"),
  "i2r_out": ("inout ", "ams_i_net"),
}


@dataclass(frozen=True)
class SubcktSpec:
  name: str
  ports: tuple[str, ...]
  source_path: Path


@dataclass(frozen=True)
class PortBinding:
  """Specifies the coupler flavor, optional bus width, and parameters for a port."""

  coupler: str
  vdd_node: str | None = None
  vss_node: str = "0"
  width: int = 1
  params: dict[str, Any] = field(default_factory=dict)


def parse_spice_subckt(
  spice_path: Path,
  subckt_name: str | None = None,
) -> SubcktSpec:
  """Extracts `.subckt <name> <port1> <port2> ...` from a SPICE netlist."""

  raw_lines = spice_path.read_text(encoding="utf-8").splitlines()
  merged: list[str] = []
  for line in raw_lines:
    stripped = line.strip()
    if not stripped or stripped.startswith("*"):
      continue
    if stripped.startswith("+") and merged:
      merged[-1] = f"{merged[-1]} {stripped[1:].strip()}"
    else:
      merged.append(stripped)

  for line in merged:
    if not line.lower().startswith(".subckt"):
      continue
    tokens = line.split()
    if len(tokens) < 2:
      continue
    name = tokens[1]
    if subckt_name is not None and name.lower() != subckt_name.lower():
      continue
    ports: list[str] = []
    for tok in tokens[2:]:
      if tok.lower().startswith("params:") or "=" in tok:
        break
      ports.append(tok)
    return SubcktSpec(name=name, ports=tuple(ports), source_path=spice_path)

  target = subckt_name or "<any>"
  raise ValueError(f"No .subckt {target!r} found in {spice_path}")


def _sanitize_ident(name: str) -> str:
  cleaned = re.sub(r"[^A-Za-z0-9_]", "_", name)
  if cleaned and cleaned[0].isdigit():
    cleaned = f"n_{cleaned}"
  return cleaned


def _format_sv_param(value: Any) -> str:
  if isinstance(value, str):
    return f'"{value}"'
  if isinstance(value, float):
    return f"{value:.12g}"
  return str(value)


def generate_sv_wrapper(
  subckt: SubcktSpec,
  bindings: dict[str, PortBinding | str],
  *,
  wrapper_name: str | None = None,
  default_vdd: str = "vdd",
  default_vss: str = "0",
  node_prefix: str = "",
) -> str:
  """Generates a SystemVerilog wrapper module with typed AMS couplers & bus expansion."""

  mod_name = wrapper_name or f"{_sanitize_ident(subckt.name)}_wrap"
  port_decls: list[str] = []
  coupler_insts: list[str] = []

  # Build lookup for multi-bit bus bindings (e.g. "therm" with width=7 matches therm_0..therm_6).
  bus_member_map: dict[str, tuple[str, int, PortBinding]] = {}
  emitted_buses: set[str] = set()
  for bname, raw in bindings.items():
    if isinstance(raw, PortBinding) and raw.width > 1:
      for bit in range(raw.width):
        bus_member_map[f"{bname}_{bit}".lower()] = (bname, bit, raw)

  def _make_inst(flavor: str, inst_name: str, spice_node: str, sv_expr: str, bind: PortBinding) -> str:
    param_items: list[str] = [
      f'.SPICE_NODE("{spice_node}")',
      f'.SPICE_VSS("{bind.vss_node or default_vss}")',
    ]
    if flavor == "v2l_out":
      param_items.append(f'.SPICE_VDD("{bind.vdd_node or default_vdd}")')
    for k, v in bind.params.items():
      param_items.append(f".{k}({_format_sv_param(v)})")
    return f"  {flavor} #({', '.join(param_items)}) {inst_name} (.pin({sv_expr}));"

  for port in subckt.ports:
    lower_port = port.lower()
    spice_node = f"{node_prefix}{port}"

    if lower_port in bus_member_map:
      bus_name, bit_idx, binding = bus_member_map[lower_port]
      flavor = binding.coupler.lower()
      if flavor not in COUPLER_PORT_TYPES:
        raise ValueError(f"Unknown coupler flavor {flavor!r} for bus {bus_name!r}")
      sv_dir, nettype = COUPLER_PORT_TYPES[flavor]
      sv_bus = _sanitize_ident(bus_name)
      if bus_name not in emitted_buses:
        emitted_buses.add(bus_name)
        port_decls.append(f"  {sv_dir} {nettype} {sv_bus} [{binding.width}]")
      coupler_insts.append(
        _make_inst(flavor, f"u_{sv_bus}_{bit_idx}", spice_node, f"{sv_bus}[{bit_idx}]", binding),
      )
      continue

    sv_port = _sanitize_ident(port)
    raw_bind = bindings.get(port, bindings.get(lower_port))
    if raw_bind is None:
      raise ValueError(f"No coupler binding specified for SPICE port {port!r}")

    binding = PortBinding(coupler=raw_bind) if isinstance(raw_bind, str) else raw_bind
    flavor = binding.coupler.lower()
    if flavor not in COUPLER_PORT_TYPES:
      raise ValueError(f"Unknown coupler flavor {flavor!r} for port {port!r}")

    sv_dir, nettype = COUPLER_PORT_TYPES[flavor]
    port_decls.append(f"  {sv_dir} {nettype} {sv_port}")
    coupler_insts.append(_make_inst(flavor, f"u_{sv_port}", spice_node, sv_port, binding))

  lines = [
    f"// Auto-generated AMS wrapper for SPICE .subckt {subckt.name}",
    f"// Source: {subckt.source_path.name}",
    "",
    "import ams_pkg::*;",
    "",
    f"module {mod_name} (",
    ",\n".join(port_decls),
    ");",
    f'  // Bound SPICE subcircuit: "{subckt.name}"',
    *coupler_insts,
    "endmodule",
    "",
  ]
  return "\n".join(lines)


def main() -> None:
  parser = argparse.ArgumentParser(description="Generate a SystemVerilog AMS wrapper from a SPICE .subckt.")
  parser.add_argument("spice_file", type=Path, help="Path to SPICE file containing .subckt")
  parser.add_argument("--subckt", default=None, help="Target .subckt name (defaults to first)")
  parser.add_argument("--wrapper", default=None, help="Generated SV module name")
  parser.add_argument(
    "--port",
    action="append",
    default=[],
    help="Port coupler binding as name=flavor or name[W]=flavor (e.g. therm[7]=l2v_in)",
  )
  parser.add_argument("--vdd", default="vdd", help="Default SPICE VDD node for v2l_out")
  parser.add_argument("--vss", default="0", help="Default SPICE VSS node")
  parser.add_argument("-o", "--output", type=Path, required=True, help="Output .sv file path")
  args = parser.parse_args()

  bindings: dict[str, PortBinding | str] = {}
  for item in args.port:
    if "=" not in item:
      raise SystemExit(f"Invalid --port spec (expected name=flavor): {item!r}")
    name, flavor = item.split("=", 1)
    name = name.strip()
    flavor = flavor.strip()
    m = re.match(r"^([A-Za-z0-9_]+)\[(\d+)\]$", name)
    if m:
      bindings[m.group(1)] = PortBinding(coupler=flavor, width=int(m.group(2)))
    else:
      bindings[name] = flavor

  spec = parse_spice_subckt(args.spice_file, args.subckt)
  sv_text = generate_sv_wrapper(
    spec,
    bindings,
    wrapper_name=args.wrapper,
    default_vdd=args.vdd,
    default_vss=args.vss,
  )
  args.output.parent.mkdir(parents=True, exist_ok=True)
  args.output.write_text(sv_text, encoding="utf-8")


if __name__ == "__main__":
  main()
