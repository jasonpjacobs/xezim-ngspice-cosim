"""Standalone Ngspice <-> Xezim mixed-signal co-simulation coordinator.

Auto-discovers lowercase AMS couplers (`l2v_in`, `r2v_in`, `v2l_out`, `v2r_out`,
`sup_in`, `l2i_in`, `r2i_in`, `i2l_out`, `i2r_out`) from Xezim via VPI at t=1 fs,
auto-elaborates the SPICE deck from the SV UDN values, and runs lockstep
transient co-simulation via `libngspice`.
"""

from __future__ import annotations

import ctypes
import os
import shutil
import socket
import subprocess
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from wrapgen import SubcktSpec, parse_spice_subckt

TICK_SECONDS = 1e-15
ROOT_DIR = Path(__file__).resolve().parent
SV_DIR = ROOT_DIR / "sv"
DEFAULT_VPI_LIB = (
  ROOT_DIR / "vpi" / "ams_vpi.dylib"
  if (ROOT_DIR / "vpi" / "ams_vpi.dylib").exists()
  else ROOT_DIR / "vpi" / "ams_vpi.so"
)
DEFAULT_LIBNGSPICE_PATHS = (
  "/opt/homebrew/lib/libngspice.dylib",
  "/usr/local/lib/libngspice.dylib",
  "libngspice.so",
  "libngspice.dylib",
)


@dataclass
class CouplerInfo:
  id: int
  flavor: str
  full_path: str
  spice_node: str
  spice_vss: str
  spice_vdd: str
  fields: dict[str, Any]


@dataclass
class CosimResult:
  analog_times: list[float]
  analog_waves: dict[str, list[float]]
  couplers: list[CouplerInfo]
  events: dict[str, list[tuple[int, Any]]]
  spice_netlist: str
  spice_logs: str
  xezim_stdout: str
  xezim_stderr: str


def _fmt(value: float) -> str:
  return f"{value:.12g}"


# ---------------------------------------------------------------------------
# Rampable scalar channel (rollback-safe for both VSRC and ISRC)
# ---------------------------------------------------------------------------

@dataclass
class _RampSeg:
  t_start: float
  v_start: float
  v_target: float
  t_ramp: float
  en_start: float = 1.0
  en_target: float = 1.0


class _SourceRamp:
  """Pure-in-time ramp evaluator (automatically safe across Ngspice redo_step)."""

  def __init__(self, v_init: float, en_init: float = 1.0) -> None:
    self.segments: list[_RampSeg] = [_RampSeg(0.0, v_init, v_init, 0.0, en_init, en_init)]

  def eval_pair(self, t: float) -> tuple[float, float]:
    seg = self.segments[0]
    for cand in reversed(self.segments):
      if t >= cand.t_start:
        seg = cand
        break
    if seg.t_ramp <= 0.0 or t >= seg.t_start + seg.t_ramp:
      return seg.v_target, seg.en_target
    if t <= seg.t_start:
      return seg.v_start, seg.en_start
    alpha = (t - seg.t_start) / seg.t_ramp
    return (
      seg.v_start + alpha * (seg.v_target - seg.v_start),
      seg.en_start + alpha * (seg.en_target - seg.en_start),
    )

  def eval_val(self, t: float) -> float:
    return self.eval_pair(t)[0]

  def eval_en(self, t: float) -> float:
    return self.eval_pair(t)[1]

  def push(self, t_sec: float, v_target: float, t_ramp: float, en_target: float = 1.0) -> float:
    v_now, en_now = self.eval_pair(t_sec)
    ramp = max(t_ramp, 0.0)
    self.segments.append(_RampSeg(t_sec, v_now, v_target, ramp, en_now, en_target))
    return t_sec + ramp


# ---------------------------------------------------------------------------
# Runtime coupler state machines
# ---------------------------------------------------------------------------

class _RuntimeCoupler:
  def __init__(self, info: CouplerInfo) -> None:
    self.info = info
    self.f = info.fields
    self.events: list[tuple[int, Any]] = []
    self.ramp: _SourceRamp | None = None
    self.vtt_ramp: _SourceRamp | None = None

    # Output detector state
    self.initialized = False
    self.last_t = 0.0
    self.last_v = 0.0
    self.last_i = 0.0
    self.last_sent_v: float | None = None
    self.last_sent_i: float | None = None
    self.state = "X"

    fl = info.flavor
    if fl == "l2v_in":
      v0, en0 = self._l2v_target(self.f["val"], self.f["v_x"])
      self.ramp = _SourceRamp(v0, en0)
      self.events.append((0, self.f["val"]))
    elif fl == "r2v_in":
      self.ramp = _SourceRamp(self.f["v"])
      self.events.append((0, self.f["v"]))
    elif fl == "sup_in":
      v0 = self.f["v_nom"] if self.f["en"] == "1" else 0.0
      self.ramp = _SourceRamp(v0)
      self.events.append((0, v0))
    elif fl == "r2i_in":
      self.ramp = _SourceRamp(self.f["i"])
      self.events.append((0, self.f["i"]))
    elif fl == "l2i_in":
      i0 = self.f["i_on"] if self.f["val"] == "1" else self.f["i_off"]
      self.ramp = _SourceRamp(i0)
      self.events.append((0, self.f["val"]))
    elif fl in ("v2l_out", "v2r_out", "i2r_out", "i2l_out"):
      self.vtt_ramp = _SourceRamp(self.f["vtt"])

  def _l2v_target(self, logic: str, v_hold: float) -> tuple[float, float]:
    if logic == "1":
      return self.f["vdd"], 1.0
    if logic == "0":
      return self.f["vss"], 1.0
    if logic == "Z":
      return v_hold, 0.0
    return self.f["v_x"], 1.0

  def on_sv_event(self, t_fs: int, field_name: str, value: Any) -> float | None:
    """Applies a live UDN update from SV; returns ramp end time (s) if a SPICE source ramps."""

    t_sec = t_fs * TICK_SECONDS
    self.f[field_name] = value
    fl = self.info.flavor

    if fl == "l2v_in" and self.ramp is not None:
      if field_name in ("val", "vdd", "vss", "v_x"):
        logic = self.f["val"]
        v_now = self.ramp.eval_val(t_sec)
        v_tgt, en_tgt = self._l2v_target(logic, v_now)
        if logic == "1":
          tr = self.f["t_rise"]
        elif logic == "0":
          tr = self.f["t_fall"]
        else:
          tr = min(self.f["t_rise"], self.f["t_fall"])
        if field_name == "val":
          self.events.append((t_fs, logic))
        return self.ramp.push(t_sec, v_tgt, tr, en_tgt)

    elif fl == "r2v_in" and self.ramp is not None and field_name == "v":
      self.events.append((t_fs, value))
      return self.ramp.push(t_sec, value, self.f["t_slew"])

    elif fl == "sup_in" and self.ramp is not None and field_name in ("en", "v_nom"):
      v_tgt = self.f["v_nom"] if self.f["en"] == "1" else 0.0
      self.events.append((t_fs, v_tgt))
      return self.ramp.push(t_sec, v_tgt, self.f["t_ramp"])

    elif fl == "r2i_in" and self.ramp is not None and field_name == "i":
      self.events.append((t_fs, value))
      return self.ramp.push(t_sec, value, self.f["t_slew"])

    elif fl == "l2i_in" and self.ramp is not None and field_name in ("val", "i_on", "i_off"):
      logic = self.f["val"]
      i_tgt = self.f["i_on"] if logic == "1" else self.f["i_off"]
      tr = self.f["t_rise"] if logic == "1" else self.f["t_fall"]
      if field_name == "val":
        self.events.append((t_fs, logic))
      return self.ramp.push(t_sec, i_tgt, tr)

    elif field_name == "vtt" and self.vtt_ramp is not None:
      return self.vtt_ramp.push(t_sec, value, 10e-12)

    return None

  def sample_v2l(
    self,
    t_now: float,
    v_sig: float,
    v_vdd: float,
    v_vss: float,
    v_min: float | None,
    v_max: float | None,
  ) -> list[tuple[int, str, Any]]:
    """Evaluates v2l_out against live 0.5*(VDD+VSS) and supply brownout limits."""

    t_fs = round(t_now / TICK_SECONDS)
    v_sup = v_vdd - v_vss
    supply_bad = (v_min is not None and v_sup < v_min) or (v_max is not None and v_sup > v_max)
    v_mid = 0.5 * (v_vdd + v_vss)
    half_hyst = 0.5 * max(self.f.get("hyst", 0.0), 0.0)
    v_ih = v_mid + half_hyst
    v_il = v_mid - half_hyst

    updates: list[tuple[int, str, Any]] = []
    if not self.initialized:
      self.initialized = True
      self.last_t = t_now
      self.last_v = v_sig
      if supply_bad:
        self.state = "X"
      elif v_sig >= v_ih:
        self.state = "1"
      elif v_sig <= v_il:
        self.state = "0"
      else:
        self.state = "X"
      self.events.append((t_fs, self.state))
      updates.append((t_fs, "L", self.state))
      updates.append((t_fs, "R:v", v_sig))
      return updates

    if supply_bad:
      if self.state != "X":
        self.state = "X"
        self.events.append((t_fs, "X"))
        updates.append((t_fs, "L", "X"))
        updates.append((t_fs, "R:v", v_sig))
    elif t_now > self.last_t:
      if self.state != "1" and v_sig >= v_ih:
        dv = v_sig - self.last_v
        frac = max(0.0, min(1.0, (v_ih - self.last_v) / dv)) if dv != 0.0 else 1.0
        t_cross = round((self.last_t + frac * (t_now - self.last_t)) / TICK_SECONDS)
        self.state = "1"
        self.events.append((t_cross, "1"))
        updates.append((t_cross, "L", "1"))
        updates.append((t_cross, "R:v", v_ih))
      elif self.state != "0" and v_sig <= v_il:
        dv = v_sig - self.last_v
        frac = max(0.0, min(1.0, (v_il - self.last_v) / dv)) if dv != 0.0 else 1.0
        t_cross = round((self.last_t + frac * (t_now - self.last_t)) / TICK_SECONDS)
        self.state = "0"
        self.events.append((t_cross, "0"))
        updates.append((t_cross, "L", "0"))
        updates.append((t_cross, "R:v", v_il))

    self.last_t = t_now
    self.last_v = v_sig
    return updates

  def sample_v2r(self, t_now: float, v_sig: float) -> list[tuple[int, str, Any]]:
    t_fs = round(t_now / TICK_SECONDS)
    v_tol = max(self.f.get("v_tol", 1e-3), 0.0)
    if self.last_sent_v is None or abs(v_sig - self.last_sent_v) >= v_tol:
      self.last_sent_v = v_sig
      self.events.append((t_fs, v_sig))
      return [(t_fs, "R:v", v_sig)]
    return []

  def sample_sup(self, t_now: float, v_pin: float, i_sup: float) -> list[tuple[int, str, Any]]:
    t_fs = round(t_now / TICK_SECONDS)
    i_tol = max(self.f.get("i_tol", 1e-6), 0.0)
    updates: list[tuple[int, str, Any]] = []
    if self.last_sent_i is None or abs(i_sup - self.last_sent_i) >= i_tol:
      self.last_sent_i = i_sup
      updates.append((t_fs, "R:i_sup", i_sup))
    if self.last_sent_v is None or abs(v_pin - self.last_sent_v) >= 1e-3:
      self.last_sent_v = v_pin
      updates.append((t_fs, "R:v_pin", v_pin))
    return updates

  def sample_i2r(self, t_now: float, i_val: float) -> list[tuple[int, str, Any]]:
    t_fs = round(t_now / TICK_SECONDS)
    i_tol = max(self.f.get("i_tol", 1e-6), 0.0)
    if self.last_sent_i is None or abs(i_val - self.last_sent_i) >= i_tol:
      self.last_sent_i = i_val
      self.events.append((t_fs, i_val))
      return [(t_fs, "R:i", i_val)]
    return []

  def sample_i2l(self, t_now: float, i_val: float) -> list[tuple[int, str, Any]]:
    t_fs = round(t_now / TICK_SECONDS)
    i_ih, i_il = self.f["i_ih"], self.f["i_il"]
    if not self.initialized:
      self.initialized = True
      self.last_t = t_now
      self.last_i = i_val
      self.state = "1" if i_val >= i_ih else ("0" if i_val <= i_il else "X")
      self.events.append((t_fs, self.state))
      return [(t_fs, "L", self.state), (t_fs, "R:i", i_val)]

    updates: list[tuple[int, str, Any]] = []
    if t_now > self.last_t:
      if self.state != "1" and i_val >= i_ih:
        self.state = "1"
        self.events.append((t_fs, "1"))
        updates = [(t_fs, "L", "1"), (t_fs, "R:i", i_val)]
      elif self.state != "0" and i_val <= i_il:
        self.state = "0"
        self.events.append((t_fs, "0"))
        updates = [(t_fs, "L", "0"), (t_fs, "R:i", i_val)]
    self.last_t = t_now
    self.last_i = i_val
    return updates


# ---------------------------------------------------------------------------
# SPICE Deck Elaboration from VPI-Discovered Couplers
# ---------------------------------------------------------------------------

def elaborate_spice_deck(
  spice_subckt_file: Path,
  subckt: SubcktSpec,
  couplers: list[_RuntimeCoupler],
  *,
  extra_spice_lines: list[str] | None = None,
) -> tuple[
  list[str],
  dict[str, tuple[_RuntimeCoupler, str]],
  dict[str, _RuntimeCoupler],
  dict[int, str],
]:
  """Generates the SPICE deck and returns (lines, vsrc_map, isrc_map, sense_vec_map)."""

  lines: list[str] = [
    f"AMS Coupler Co-Simulation ({subckt.name})",
    "* --- Auto-elaborated SPICE deck from SV UDN couplers ---",
    ".subckt ams_sw_cell drv_in en_in out vss params: r_out=100 r_z=1e9",
    "S_drv drv_in out en_in vss ams_sw_model",
    ".model ams_sw_model sw(vt=0.5 vh=0.1 ron={r_out} roff={r_z})",
    ".ends ams_sw_cell",
    "",
  ]

  for raw in spice_subckt_file.read_text(encoding="utf-8").splitlines():
    if raw.strip().lower() == ".end":
      continue
    lines.append(raw)

  lines.append("")
  lines.append(f"X_duv {' '.join(subckt.ports)} {subckt.name}")
  if extra_spice_lines:
    lines.extend(extra_spice_lines)

  lines.append("")
  lines.append("* --- Auto-discovered couplers ---")

  vsrc_map: dict[str, tuple[_RuntimeCoupler, str]] = {}
  isrc_map: dict[str, _RuntimeCoupler] = {}
  sense_vec_map: dict[int, str] = {}

  for rc in couplers:
    info = rc.info
    f = rc.f
    fl = info.flavor
    tag = f"{info.id}_{info.spice_node.lower()}"
    node = info.spice_node
    vss = info.spice_vss

    if fl == "l2v_in":
      v_drv = f"v_ams_drv_{tag}"
      v_en = f"v_ams_en_{tag}"
      drv_n = f"__ams_drv_{tag}"
      en_n = f"__ams_en_{tag}"
      r_out = f["r_out"] if f["r_out"] > 0.0 else 100.0
      r_z = f["r_z"] if f["r_z"] > 0.0 else 1e9
      lines.append(f"{v_drv} {drv_n} {vss} dc 0 external")
      lines.append(f"{v_en} {en_n} {vss} dc 0 external")
      lines.append(
        f"X_ams_l2v_{tag} {drv_n} {en_n} {node} {vss} ams_sw_cell "
        f"r_out={_fmt(r_out)} r_z={_fmt(r_z)}",
      )
      if f["c_drv"] > 0.0:
        lines.append(f"C_ams_drv_{tag} {node} {vss} {_fmt(f['c_drv'])}")
      vsrc_map[v_drv] = (rc, "drv")
      vsrc_map[v_en] = (rc, "en")

    elif fl == "r2v_in":
      v_drv = f"v_ams_drv_{tag}"
      drv_n = f"__ams_drv_{tag}"
      r_out = f["r_out"] if f["r_out"] > 0.0 else 50.0
      lines.append(f"{v_drv} {drv_n} {vss} dc 0 external")
      lines.append(f"R_ams_r2v_{tag} {drv_n} {node} {_fmt(r_out)}")
      if f["c_drv"] > 0.0:
        lines.append(f"C_ams_drv_{tag} {node} {vss} {_fmt(f['c_drv'])}")
      vsrc_map[v_drv] = (rc, "drv")

    elif fl == "sup_in":
      v_sup = f"v_ams_sup_{tag}"
      v_sense = f"v_ams_sense_{tag}"
      src_n = f"__ams_sup_src_{tag}"
      r_n = f"__ams_sup_r_{tag}"
      r_src = f["r_src"] if f["r_src"] > 0.0 else 5.0
      lines.append(f"{v_sup} {src_n} {vss} dc 0 external")
      lines.append(f"R_ams_sup_{tag} {src_n} {r_n} {_fmt(r_src)}")
      if f["l_bond"] > 0.0:
        l_n = f"__ams_sup_l_{tag}"
        lines.append(f"L_ams_sup_{tag} {r_n} {l_n} {_fmt(f['l_bond'])}")
        lines.append(f"{v_sense} {l_n} {node} dc 0")
      else:
        lines.append(f"{v_sense} {r_n} {node} dc 0")
      if f["c_decap"] > 0.0:
        lines.append(f"C_ams_decap_{tag} {node} {vss} {_fmt(f['c_decap'])}")
      vsrc_map[v_sup] = (rc, "drv")
      sense_vec_map[info.id] = f"{v_sense}#branch"

    elif fl in ("v2l_out", "v2r_out"):
      if f["c_load"] > 0.0:
        lines.append(f"C_ams_ld_{tag} {node} {vss} {_fmt(f['c_load'])}")
      if f["r_tt"] > 0.0:
        v_vtt = f"v_ams_vtt_{tag}"
        vtt_n = f"__ams_vtt_{tag}"
        lines.append(f"{v_vtt} {vtt_n} {vss} dc 0 external")
        lines.append(f"R_ams_tt_{tag} {node} {vtt_n} {_fmt(f['r_tt'])}")
        vsrc_map[v_vtt] = (rc, "vtt")

    elif fl in ("r2i_in", "l2i_in"):
      i_drv = f"i_ams_drv_{tag}"
      # SPICE current source flows from + to -, so (vss -> node) injects +i into node.
      lines.append(f"{i_drv} {vss} {node} dc 0 external")
      if f["r_out"] > 0.0:
        lines.append(f"R_ams_iout_{tag} {node} {vss} {_fmt(f['r_out'])}")
      if f["c_drv"] > 0.0:
        lines.append(f"C_ams_drv_{tag} {node} {vss} {_fmt(f['c_drv'])}")
      isrc_map[i_drv] = rc

    elif fl in ("i2r_out", "i2l_out"):
      v_sense = f"v_ams_sense_{tag}"
      v_vtt = f"v_ams_vtt_{tag}"
      mid_n = f"__ams_imid_{tag}"
      vtt_n = f"__ams_vtt_{tag}"
      lines.append(f"{v_sense} {node} {mid_n} dc 0")
      lines.append(f"{v_vtt} {vtt_n} {vss} dc 0 external")
      r_tt = f["r_tt"] if f["r_tt"] > 0.0 else 1e-3
      lines.append(f"R_ams_itt_{tag} {mid_n} {vtt_n} {_fmt(r_tt)}")
      if f["c_load"] > 0.0:
        lines.append(f"C_ams_ld_{tag} {node} {vss} {_fmt(f['c_load'])}")
      vsrc_map[v_vtt] = (rc, "vtt")
      sense_vec_map[info.id] = f"{v_sense}#branch"

  lines.append(".end")
  return lines, vsrc_map, isrc_map, sense_vec_map


# ---------------------------------------------------------------------------
# Xezim VPI Session
# ---------------------------------------------------------------------------

class _XezimSession:
  def __init__(
    self,
    sv_files: list[Path],
    top_module: str,
    *,
    max_time_ns: int,
    xezim_bin: str | None = None,
    vpi_lib: Path = DEFAULT_VPI_LIB,
  ) -> None:
    resolved_xezim = xezim_bin or shutil.which("xezim")
    if not resolved_xezim:
      raise RuntimeError("xezim binary not found on PATH")
    if not vpi_lib.exists():
      raise RuntimeError(f"AMS VPI bridge not found at {vpi_lib}")

    self._tmpdir = tempfile.TemporaryDirectory(prefix="ams_poc_")
    self._sock_path = Path(self._tmpdir.name) / "ams.sock"
    self._server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    self._server.bind(str(self._sock_path))
    self._server.listen(1)
    self._server.settimeout(15.0)

    env = os.environ.copy()
    env["AMS_COSIM_SOCK"] = str(self._sock_path)

    all_sv = [SV_DIR / "ams_pkg.sv", SV_DIR / "ams_couplers.sv", *sv_files]
    cmd = [
      resolved_xezim,
      "--vpi-lib",
      str(vpi_lib),
      "-override_timescale",
      "1fs/1fs",
      "--max-time",
      f"{max_time_ns}ns",
      "-s",
      top_module,
      *[str(p) for p in all_sv],
    ]
    self._proc = subprocess.Popen(
      cmd,
      env=env,
      stdout=subprocess.PIPE,
      stderr=subprocess.PIPE,
      text=True,
    )

    try:
      self._conn, _ = self._server.accept()
      self._conn.settimeout(15.0)
      self._rx = self._conn.makefile("r", encoding="utf-8")
      self._tx = self._conn.makefile("w", encoding="utf-8")
    except Exception:
      self.close()
      raise

    self.t_now_fs = 1
    self.couplers = self._read_topology()

  def _read_topology(self) -> list[CouplerInfo]:
    header = self._rx.readline().strip()
    if not header.startswith("TOPOLOGY "):
      raise RuntimeError(f"Expected TOPOLOGY from VPI bridge, got {header!r}")
    count = int(header.split()[1])
    result: list[CouplerInfo] = []
    for _ in range(count):
      parts = self._rx.readline().strip().split()
      fields: dict[str, Any] = {}
      for tok in parts[7:]:
        k, v = tok.split("=", 1)
        fields[k] = v if k in ("val", "en") else float(v)
      result.append(
        CouplerInfo(
          id=int(parts[1]),
          flavor=parts[2],
          full_path=parts[3],
          spice_node=parts[4],
          spice_vss=parts[5],
          spice_vdd=parts[6],
          fields=fields,
        ),
      )
    return result

  def _read_paused(self) -> tuple[int, list[tuple[int, str, Any]]]:
    line = self._rx.readline().strip()
    if not line.startswith("PAUSED "):
      raise RuntimeError(f"Expected PAUSED from Xezim VPI, got {line!r}")
    _, t_str, count_str = line.split()
    t_fs = int(t_str)
    count = int(count_str)
    events: list[tuple[int, str, Any]] = []
    for _ in range(count):
      parts = self._rx.readline().strip().split()
      kind = parts[0]
      cid = int(parts[1])
      field_name = parts[2]
      val: Any = parts[3] if kind == "L" else float(parts[3])
      events.append((cid, field_name, val))
    self.t_now_fs = t_fs
    return t_fs, events

  def put_and_settle(
    self,
    updates: list[tuple[int, str, Any]],
  ) -> tuple[int, list[tuple[int, str, Any]]]:
    self._tx.write(f"PUT {len(updates)}\n")
    for cid, tag, val in updates:
      if tag == "L":
        self._tx.write(f"L {cid} {val}\n")
      elif tag.startswith("R:"):
        field_name = tag[2:]
        self._tx.write(f"R {cid} {field_name} {val:.12g}\n")
    self._tx.flush()
    return self._read_paused()

  def step_to(self, t_target_fs: int) -> tuple[int, list[tuple[int, str, Any]]]:
    self._tx.write(f"STEP {t_target_fs}\n")
    self._tx.flush()
    return self._read_paused()

  def finish(self) -> tuple[str, str]:
    try:
      self._tx.write("FINISH\n")
      self._tx.flush()
    except OSError:
      pass
    stdout, stderr = self._proc.communicate(timeout=10.0)
    self.close()
    return stdout, stderr

  def close(self) -> None:
    for attr in ("_tx", "_rx", "_conn", "_server"):
      obj = getattr(self, attr, None)
      if obj is not None:
        try:
          obj.close()
        except OSError:
          pass
        setattr(self, attr, None)
    if getattr(self, "_proc", None) is not None and self._proc.poll() is None:
      self._proc.terminate()
      try:
        self._proc.wait(timeout=3.0)
      except subprocess.TimeoutExpired:
        self._proc.kill()
    if getattr(self, "_tmpdir", None) is not None:
      self._tmpdir.cleanup()
      self._tmpdir = None


# ---------------------------------------------------------------------------
# libngspice bindings & lockstep runner
# ---------------------------------------------------------------------------

class _VecValues(ctypes.Structure):
  _fields_ = [
    ("name", ctypes.c_char_p),
    ("creal", ctypes.c_double),
    ("cimag", ctypes.c_double),
    ("is_scale", ctypes.c_bool),
    ("is_complex", ctypes.c_bool),
  ]


class _VecValuesAll(ctypes.Structure):
  _fields_ = [
    ("veccount", ctypes.c_int),
    ("vecindex", ctypes.c_int),
    ("vecsa", ctypes.POINTER(ctypes.POINTER(_VecValues))),
  ]


_SEND_CHAR_CB = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_char_p, ctypes.c_int, ctypes.c_void_p)
_SEND_STAT_CB = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_char_p, ctypes.c_int, ctypes.c_void_p)
_CTRL_EXIT_CB = ctypes.CFUNCTYPE(
  ctypes.c_int, ctypes.c_int, ctypes.c_bool, ctypes.c_bool, ctypes.c_int, ctypes.c_void_p,
)
_SEND_DATA_CB = ctypes.CFUNCTYPE(
  ctypes.c_int, ctypes.POINTER(_VecValuesAll), ctypes.c_int, ctypes.c_int, ctypes.c_void_p,
)
_SEND_INIT_CB = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p)
_BG_RUN_CB = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_bool, ctypes.c_int, ctypes.c_void_p)
_GET_VSRC_CB = ctypes.CFUNCTYPE(
  ctypes.c_int, ctypes.POINTER(ctypes.c_double), ctypes.c_double, ctypes.c_char_p,
  ctypes.c_int, ctypes.c_void_p,
)
_GET_ISRC_CB = ctypes.CFUNCTYPE(
  ctypes.c_int, ctypes.POINTER(ctypes.c_double), ctypes.c_double, ctypes.c_char_p,
  ctypes.c_int, ctypes.c_void_p,
)
_GET_SYNC_CB = ctypes.CFUNCTYPE(
  ctypes.c_int, ctypes.c_double, ctypes.POINTER(ctypes.c_double), ctypes.c_double,
  ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_void_p,
)


def _load_libngspice(lib_path: str | None = None) -> ctypes.CDLL:
  candidates = [lib_path] if lib_path else list(DEFAULT_LIBNGSPICE_PATHS)
  last_err: Exception | None = None
  for candidate in candidates:
    if not candidate:
      continue
    try:
      lib = ctypes.CDLL(candidate)
      lib.ngSpice_Init.argtypes = [
        _SEND_CHAR_CB, _SEND_STAT_CB, _CTRL_EXIT_CB,
        _SEND_DATA_CB, _SEND_INIT_CB, _BG_RUN_CB, ctypes.c_void_p,
      ]
      lib.ngSpice_Init.restype = ctypes.c_int
      lib.ngSpice_Init_Sync.argtypes = [
        _GET_VSRC_CB, _GET_ISRC_CB, _GET_SYNC_CB,
        ctypes.POINTER(ctypes.c_int), ctypes.c_void_p,
      ]
      lib.ngSpice_Init_Sync.restype = ctypes.c_int
      lib.ngSpice_Circ.argtypes = [ctypes.POINTER(ctypes.c_char_p)]
      lib.ngSpice_Circ.restype = ctypes.c_int
      lib.ngSpice_Command.argtypes = [ctypes.c_char_p]
      lib.ngSpice_Command.restype = ctypes.c_int
      lib.ngSpice_SetBkpt.argtypes = [ctypes.c_double]
      lib.ngSpice_SetBkpt.restype = ctypes.c_bool
      return lib
    except OSError as exc:
      last_err = exc
  raise RuntimeError(f"Could not load libngspice: {last_err}")


def run_cosim(
  *,
  spice_subckt_file: Path,
  sv_files: list[Path],
  top_module: str,
  t_stop: float,
  t_step: float,
  max_step: float | None = None,
  subckt_name: str | None = None,
  probe_nodes: list[str] | None = None,
  extra_spice_lines: list[str] | None = None,
  xezim_bin: str | None = None,
  libngspice_path: str | None = None,
  vpi_lib: Path = DEFAULT_VPI_LIB,
) -> CosimResult:
  """Runs lockstep mixed-signal simulation using typed SV UDN couplers."""

  subckt = parse_spice_subckt(spice_subckt_file, subckt_name)
  lib = _load_libngspice(libngspice_path)

  xezim = _XezimSession(
    sv_files=sv_files,
    top_module=top_module,
    max_time_ns=max(1, int(t_stop * 1e9) + 10),
    xezim_bin=xezim_bin,
    vpi_lib=vpi_lib,
  )

  runtime_couplers = [_RuntimeCoupler(info) for info in xezim.couplers]
  sup_by_node: dict[str, _RuntimeCoupler] = {
    rc.info.spice_node.lower(): rc
    for rc in runtime_couplers
    if rc.info.flavor == "sup_in"
  }

  spice_lines, vsrc_map, isrc_map, sense_vec_map = elaborate_spice_deck(
    spice_subckt_file=spice_subckt_file,
    subckt=subckt,
    couplers=runtime_couplers,
    extra_spice_lines=extra_spice_lines,
  )

  # Collect all SPICE vectors we need to observe in SendData.
  wanted_probes = {
    name.lower()
    for name in (probe_nodes or [c.spice_node for c in xezim.couplers])
  }
  needed_vecs = set(wanted_probes)
  for rc in runtime_couplers:
    needed_vecs.add(rc.info.spice_node.lower())
    if rc.info.spice_vdd not in ("-", "0"):
      needed_vecs.add(rc.info.spice_vdd.lower())
    if rc.info.spice_vss != "0":
      needed_vecs.add(rc.info.spice_vss.lower())
  for branch_vec in sense_vec_map.values():
    needed_vecs.add(branch_vec)
    wanted_probes.add(branch_vec)

  analog_times: list[float] = []
  analog_waves: dict[str, list[float]] = {name: [] for name in sorted(wanted_probes)}
  spice_logs: list[str] = []

  resolved_max_step = max_step if max_step is not None else t_step
  ramp_end_sec = 0.0
  ramp_clamp_step = max(min(resolved_max_step / 4.0, 50e-12), 1e-13)

  def _apply_sv_events(t_fs: int, events: list[tuple[int, str, Any]]) -> None:
    nonlocal ramp_end_sec
    for cid, field_name, val in events:
      end_sec = runtime_couplers[cid].on_sv_event(t_fs, field_name, val)
      if end_sec is not None:
        ramp_end_sec = max(ramp_end_sec, end_sec)
        if t_fs > 0:
          lib.ngSpice_SetBkpt(t_fs * TICK_SECONDS)
          if end_sec > t_fs * TICK_SECONDS:
            lib.ngSpice_SetBkpt(end_sec)

  def _advance_xezim_to(t_target_fs: int) -> None:
    while xezim.t_now_fs < t_target_fs:
      t_paused, events = xezim.step_to(t_target_fs)
      if events:
        _apply_sv_events(t_paused, events)
      if t_paused >= t_target_fs:
        break

  def _on_send_char(msg: bytes, _ident: int, _ud: ctypes.c_void_p) -> int:
    if msg:
      spice_logs.append(msg.decode("utf-8", errors="replace"))
    return 0

  def _on_noop(*_args: Any) -> int:
    return 0

  def _on_get_vsrc(
    out_val: Any,
    t_actual: float,
    src_name: bytes,
    _ident: int,
    _ud: ctypes.c_void_p,
  ) -> int:
    key = src_name.decode("utf-8", errors="replace").lower()
    entry = vsrc_map.get(key)
    if entry is None:
      out_val[0] = 0.0
    else:
      rc, role = entry
      if role == "drv" and rc.ramp is not None:
        out_val[0] = rc.ramp.eval_val(t_actual)
      elif role == "en" and rc.ramp is not None:
        out_val[0] = rc.ramp.eval_en(t_actual)
      elif role == "vtt" and rc.vtt_ramp is not None:
        out_val[0] = rc.vtt_ramp.eval_val(t_actual)
      else:
        out_val[0] = 0.0
    return 0

  def _on_get_isrc(
    out_val: Any,
    t_actual: float,
    src_name: bytes,
    _ident: int,
    _ud: ctypes.c_void_p,
  ) -> int:
    key = src_name.decode("utf-8", errors="replace").lower()
    rc = isrc_map.get(key)
    out_val[0] = rc.ramp.eval_val(t_actual) if (rc is not None and rc.ramp is not None) else 0.0
    return 0

  first_send = True

  def _on_send_data(
    vec_all_ptr: Any,
    _count: int,
    _ident: int,
    _ud: ctypes.c_void_p,
  ) -> int:
    nonlocal first_send
    vec_all = vec_all_ptr.contents
    t_now: float | None = None
    sample_map: dict[str, float] = {}

    for i in range(vec_all.veccount):
      v = vec_all.vecsa[i].contents
      name = v.name.decode("utf-8", errors="replace").lower()
      if v.is_scale or name == "time":
        t_now = v.creal
      elif name in needed_vecs:
        sample_map[name] = v.creal

    if t_now is None:
      return 0

    analog_times.append(t_now)
    for name, series in analog_waves.items():
      series.append(sample_map.get(name, 0.0))

    # Collect timed updates across all output/sense couplers.
    pending_puts: list[tuple[int, int, str, Any]] = []  # (t_fs, cid, tag, val)
    for rc in runtime_couplers:
      fl = rc.info.flavor
      cid = rc.info.id
      node_v = sample_map.get(rc.info.spice_node.lower(), 0.0)

      if fl == "v2l_out":
        vdd_key = rc.info.spice_vdd.lower()
        vss_key = rc.info.spice_vss.lower()
        v_vdd = sample_map.get(vdd_key, 1.2) if vdd_key not in ("-", "0") else 1.2
        v_vss = sample_map.get(vss_key, 0.0) if vss_key != "0" else 0.0
        sup_rc = sup_by_node.get(vdd_key)
        v_min = sup_rc.f["v_min"] if sup_rc is not None else None
        v_max = sup_rc.f["v_max"] if sup_rc is not None else None
        for t_evt, tag, val in rc.sample_v2l(t_now, node_v, v_vdd, v_vss, v_min, v_max):
          pending_puts.append((t_evt, cid, tag, val))

      elif fl == "v2r_out":
        for t_evt, tag, val in rc.sample_v2r(t_now, node_v):
          pending_puts.append((t_evt, cid, tag, val))

      elif fl == "sup_in":
        i_sup = sample_map.get(sense_vec_map[cid], 0.0)
        for t_evt, tag, val in rc.sample_sup(t_now, node_v, i_sup):
          pending_puts.append((t_evt, cid, tag, val))

      elif fl == "i2r_out":
        i_val = sample_map.get(sense_vec_map[cid], 0.0)
        for t_evt, tag, val in rc.sample_i2r(t_now, i_val):
          pending_puts.append((t_evt, cid, tag, val))

      elif fl == "i2l_out":
        i_val = sample_map.get(sense_vec_map[cid], 0.0)
        for t_evt, tag, val in rc.sample_i2l(t_now, i_val):
          pending_puts.append((t_evt, cid, tag, val))

    t_now_fs = round(t_now / TICK_SECONDS)
    if first_send:
      first_send = False
      init_batch = [(cid, tag, val) for _, cid, tag, val in pending_puts]
      t_paused, events = xezim.put_and_settle(init_batch)
      if events:
        _apply_sv_events(t_paused, events)
      return 0

    if pending_puts:
      pending_puts.sort(key=lambda item: item[0])
      idx = 0
      while idx < len(pending_puts):
        t_evt_fs = pending_puts[idx][0]
        batch: list[tuple[int, str, Any]] = []
        while idx < len(pending_puts) and pending_puts[idx][0] == t_evt_fs:
          _, cid, tag, val = pending_puts[idx]
          batch.append((cid, tag, val))
          idx += 1
        _advance_xezim_to(max(t_evt_fs, xezim.t_now_fs))
        t_paused, events = xezim.put_and_settle(batch)
        if events:
          _apply_sv_events(t_paused, events)

    _advance_xezim_to(t_now_fs)
    return 0

  def _on_get_sync(
    ckt_time: float,
    delta_ptr: Any,
    _old_delta: float,
    _redo_step: int,
    _ident: int,
    _loc: int,
    _ud: ctypes.c_void_p,
  ) -> int:
    if ckt_time < ramp_end_sec and delta_ptr[0] > ramp_clamp_step:
      delta_ptr[0] = ramp_clamp_step
    return 0

  cb_send_char = _SEND_CHAR_CB(_on_send_char)
  cb_send_stat = _SEND_STAT_CB(_on_noop)
  cb_ctrl_exit = _CTRL_EXIT_CB(_on_noop)
  cb_send_data = _SEND_DATA_CB(_on_send_data)
  cb_send_init = _SEND_INIT_CB(_on_noop)
  cb_bg_run = _BG_RUN_CB(_on_noop)
  cb_get_vsrc = _GET_VSRC_CB(_on_get_vsrc)
  cb_get_isrc = _GET_ISRC_CB(_on_get_isrc)
  cb_get_sync = _GET_SYNC_CB(_on_get_sync)
  ident = ctypes.c_int(0)

  try:
    lib.ngSpice_Init(
      cb_send_char, cb_send_stat, cb_ctrl_exit,
      cb_send_data, cb_send_init, cb_bg_run, None,
    )
    lib.ngSpice_Init_Sync(cb_get_vsrc, cb_get_isrc, cb_get_sync, ctypes.byref(ident), None)
    lib.ngSpice_Command(b"destroy all")

    circ_bytes = [line.encode("utf-8") for line in spice_lines]
    circ_arr = (ctypes.c_char_p * (len(circ_bytes) + 1))(*circ_bytes, None)
    rc = lib.ngSpice_Circ(circ_arr)
    if rc != 0:
      raise RuntimeError("ngSpice_Circ failed:\n" + "".join(spice_logs))

    tran_cmd = f"tran {_fmt(t_step)} {_fmt(t_stop)} 0 {_fmt(resolved_max_step)}"
    rc = lib.ngSpice_Command(tran_cmd.encode("utf-8"))
    if rc != 0:
      raise RuntimeError(f"ngspice {tran_cmd!r} failed:\n" + "".join(spice_logs))
  finally:
    xezim_stdout, xezim_stderr = xezim.finish()

  return CosimResult(
    analog_times=analog_times,
    analog_waves=analog_waves,
    couplers=xezim.couplers,
    events={rc.info.spice_node: rc.events for rc in runtime_couplers},
    spice_netlist="\n".join(spice_lines),
    spice_logs="".join(spice_logs),
    xezim_stdout=xezim_stdout,
    xezim_stderr=xezim_stderr,
  )
