// ams_pkg.sv — Typed SystemVerilog UDN (nettype) definitions for AMS couplers.
//
// Three domain-typed UDNs:
//   - ams_v_net   : Voltage signals  (l2v_in, r2v_in, v2l_out, v2r_out)
//   - ams_sup_net : Supply rails     (sup_in, with live i_sup & v_pin readback)
//   - ams_i_net   : Current signals  (l2i_in, r2i_in, i2l_out, i2r_out)
//
// Convention for bidirectional command/sense merge on output & supply UDNs:
//   Coupler sense drivers set `r_out = -1.0` (or `r_src = -1.0` for supply)
//   as a sentinel so the resolution function merges SPICE readback fields
//   (`val`, `v`, `i`, `v_pin`, `i_sup`) with TB-driven config fields (`vtt`,
//   `r_tt`, `c_load`, `v_tol`, `hyst`, `i_ih`, `i_il`, `i_tol`, etc.) on the
//   exact same UDN wire.

package ams_pkg;

  // -------------------------------------------------------------------------
  // 1. Voltage UDN (ams_v_net)
  // -------------------------------------------------------------------------
  typedef struct {
    logic val;      // 4-state digital value ('0', '1', 'x', 'z')
    real  v;        // voltage (V): stimulus on r2v_in, live readback on v2r_out/v2l_out
    real  vdd;      // logic-1 rail (V) for l2v_in
    real  vss;      // logic-0 rail (V) for l2v_in
    real  v_x;      // voltage driven on 'x' (V)
    real  t_rise;   // rise time (s) for l2v_in / r2v_in slew
    real  t_fall;   // fall time (s) for l2v_in
    real  r_out;    // driver active output resistance (Ohm); < 0 = sense-only sentinel
    real  r_z;      // driver high-Z resistance (Ohm)
    real  c_drv;    // driver output capacitance (F), default 0
    real  vtt;      // output termination voltage (V) for v2r_out / v2l_out
    real  r_tt;     // output termination resistance (Ohm; <= 0 = open)
    real  c_load;   // output load capacitance (F)
    real  v_tol;    // delta-V event filter (V) for v2r_out
    real  hyst;     // hysteresis window (V) around 0.5*(VDD+VSS) for v2l_out
  } ams_v_t;

  function automatic ams_v_t ams_v_default();
    ams_v_t w;
    w.val    = 1'bz;
    w.v      = 0.0;
    w.vdd    = 1.2;
    w.vss    = 0.0;
    w.v_x    = 0.6;
    w.t_rise = 50e-12;
    w.t_fall = 50e-12;
    w.r_out  = 100.0;
    w.r_z    = 1e9;
    w.c_drv  = 0.0;
    w.vtt    = 0.6;
    w.r_tt   = 0.0;
    w.c_load = 0.0;
    w.v_tol  = 1e-3;
    w.hyst   = 0.0;
    return w;
  endfunction

  function automatic ams_v_t l2v_drv(
    input logic val,
    input real  vdd    = 1.2,
    input real  vss    = 0.0,
    input real  v_x    = 0.6,
    input real  t_rise = 50e-12,
    input real  t_fall = 50e-12,
    input real  r_out  = 100.0,
    input real  r_z    = 1e9,
    input real  c_drv  = 0.0
  );
    ams_v_t w;
    w        = ams_v_default();
    w.val    = val;
    w.vdd    = vdd;
    w.vss    = vss;
    w.v_x    = v_x;
    w.t_rise = t_rise;
    w.t_fall = t_fall;
    w.r_out  = r_out;
    w.r_z    = r_z;
    w.c_drv  = c_drv;
    w.v      = (val === 1'b1) ? vdd : ((val === 1'b0) ? vss : v_x);
    return w;
  endfunction

  function automatic ams_v_t r2v_drv(
    input real v,
    input real t_slew = 10e-12,
    input real r_out  = 50.0,
    input real c_drv  = 0.0
  );
    ams_v_t w;
    w        = ams_v_default();
    w.val    = 1'b1;
    w.v      = v;
    w.t_rise = t_slew;
    w.t_fall = t_slew;
    w.r_out  = r_out;
    w.c_drv  = c_drv;
    return w;
  endfunction

  // TB-side load/termination configuration driver for v2r_out
  function automatic ams_v_t v2r_cfg(
    input real vtt    = 0.6,
    input real r_tt   = 0.0,
    input real c_load = 0.0,
    input real v_tol  = 1e-3
  );
    ams_v_t w;
    w        = ams_v_default();
    w.val    = 1'bz;
    w.r_out  = 0.0; // config-only driver (non-negative)
    w.vtt    = vtt;
    w.r_tt   = r_tt;
    w.c_load = c_load;
    w.v_tol  = v_tol;
    return w;
  endfunction

  // TB-side load/hysteresis configuration driver for v2l_out
  function automatic ams_v_t v2l_cfg(
    input real hyst   = 0.0,
    input real vtt    = 0.6,
    input real r_tt   = 0.0,
    input real c_load = 0.0
  );
    ams_v_t w;
    w        = ams_v_default();
    w.val    = 1'bz;
    w.r_out  = 0.0;
    w.hyst   = hyst;
    w.vtt    = vtt;
    w.r_tt   = r_tt;
    w.c_load = c_load;
    return w;
  endfunction

  function automatic ams_v_t resolve_ams_v(input ams_v_t drivers[]);
    ams_v_t res;
    int  active;
    int  has_sense;
    real sense_v;
    logic sense_val;
    real g_sum, vg_sum, r_eff, v_drv;

    res       = ams_v_default();
    active    = 0;
    has_sense = 0;
    sense_v   = 0.0;
    sense_val = 1'bx;
    g_sum     = 0.0;
    vg_sum    = 0.0;

    for (int i = 0; i < drivers.size(); i++) begin
      if (drivers[i].r_out < 0.0) begin
        // Coupler sense-only back-annotation driver
        has_sense = 1;
        sense_v   = drivers[i].v;
        sense_val = drivers[i].val;
      end else begin
        // TB / DUV command or config driver
        if (active == 0) begin
          res = drivers[i];
        end
        if (drivers[i].val !== 1'bz) begin
          active = active + 1;
          r_eff  = (drivers[i].r_out > 0.0) ? drivers[i].r_out : 100.0;
          v_drv  = drivers[i].v;
          g_sum  = g_sum + (1.0 / r_eff);
          vg_sum = vg_sum + (v_drv / r_eff);
          if (active == 1) res = drivers[i];
        end
      end
    end

    if (active > 1) begin
      res.val   = 1'bx;
      res.v     = vg_sum / g_sum;
      res.v_x   = res.v;
      res.r_out = 1.0 / g_sum;
    end
    if (has_sense && active == 0) begin
      res.val = sense_val;
      res.v   = sense_v;
    end
    return res;
  endfunction

  nettype ams_v_t ams_v_net with resolve_ams_v;

  // -------------------------------------------------------------------------
  // 2. Supply UDN (ams_sup_net)
  // -------------------------------------------------------------------------
  typedef struct {
    logic en;       // supply enable ('1' = v_nom, '0' = 0 V)
    real  v_nom;    // commanded nominal supply voltage (V)
    real  v_pin;    // live voltage at SPICE DUV pin (post-IR drop)
    real  i_sup;    // live current delivered into SPICE DUV (A)
    real  t_ramp;   // supply ramp time (s)
    real  r_src;    // supply source resistance (Ohm), default 5.0; < 0 = sense sentinel
    real  l_bond;   // series bondwire inductance (H), default 0
    real  c_decap;  // decoupling capacitance at DUV pin (F), default 0
    real  v_min;    // minimum valid supply voltage (V); below -> v2l_out = 'x
    real  v_max;    // maximum valid supply voltage (V); above -> v2l_out = 'x
    real  i_tol;    // delta-I event filter (A) for i_sup readback
  } ams_sup_t;

  function automatic ams_sup_t ams_sup_default();
    ams_sup_t s;
    s.en      = 1'b1;
    s.v_nom   = 1.2;
    s.v_pin   = 0.0;
    s.i_sup   = 0.0;
    s.t_ramp  = 1e-9;
    s.r_src   = 5.0;
    s.l_bond  = 0.0;
    s.c_decap = 0.0;
    s.v_min   = 0.9;
    s.v_max   = 1.5;
    s.i_tol   = 1e-6;
    return s;
  endfunction

  function automatic ams_sup_t sup_drv(
    input real  v_nom   = 1.2,
    input logic en      = 1'b1,
    input real  t_ramp  = 1e-9,
    input real  r_src   = 5.0,
    input real  l_bond  = 0.0,
    input real  c_decap = 0.0,
    input real  v_min   = 0.9,
    input real  v_max   = 1.5,
    input real  i_tol   = 1e-6
  );
    ams_sup_t s;
    s         = ams_sup_default();
    s.en      = en;
    s.v_nom   = v_nom;
    s.t_ramp  = t_ramp;
    s.r_src   = r_src;
    s.l_bond  = l_bond;
    s.c_decap = c_decap;
    s.v_min   = v_min;
    s.v_max   = v_max;
    s.i_tol   = i_tol;
    return s;
  endfunction

  function automatic ams_sup_t resolve_ams_sup(input ams_sup_t drivers[]);
    ams_sup_t res;
    res = ams_sup_default();
    for (int i = 0; i < drivers.size(); i++) begin
      if (i == 0) res = drivers[i];
      if (drivers[i].r_src < 0.0) begin
        res.v_pin = drivers[i].v_pin;
        res.i_sup = drivers[i].i_sup;
      end else begin
        res.en      = drivers[i].en;
        res.v_nom   = drivers[i].v_nom;
        res.t_ramp  = drivers[i].t_ramp;
        res.r_src   = drivers[i].r_src;
        res.l_bond  = drivers[i].l_bond;
        res.c_decap = drivers[i].c_decap;
        res.v_min   = drivers[i].v_min;
        res.v_max   = drivers[i].v_max;
        res.i_tol   = drivers[i].i_tol;
      end
    end
    return res;
  endfunction

  nettype ams_sup_t ams_sup_net with resolve_ams_sup;

  // -------------------------------------------------------------------------
  // 3. Current UDN (ams_i_net)
  // -------------------------------------------------------------------------
  typedef struct {
    logic val;      // 4-state digital value (for l2i_in / i2l_out)
    real  i;        // current (A): stimulus on r2i_in, live readback on i2r_out/i2l_out
    real  i_on;     // current when val == 1 (A) for l2i_in
    real  i_off;    // current when val == 0 (A) for l2i_in
    real  t_rise;   // current rise time (s)
    real  t_fall;   // current fall time (s)
    real  r_out;    // Norton parallel output resistance (Ohm); < 0 = sense sentinel
    real  c_drv;    // driver output capacitance (F), default 0
    real  vtt;      // compliance / termination voltage (V) for i2r_out / i2l_out
    real  r_tt;     // optional shunt resistance (Ohm; <= 0 = ideal ammeter to vtt)
    real  c_load;   // output load capacitance (F)
    real  i_ih;     // high current threshold (A) for i2l_out
    real  i_il;     // low current threshold (A) for i2l_out
    real  i_tol;    // delta-I event filter (A) for i2r_out
  } ams_i_t;

  function automatic ams_i_t ams_i_default();
    ams_i_t w;
    w.val    = 1'bz;
    w.i      = 0.0;
    w.i_on   = 100e-6;
    w.i_off  = 0.0;
    w.t_rise = 50e-12;
    w.t_fall = 50e-12;
    w.r_out  = 1e6;
    w.c_drv  = 0.0;
    w.vtt    = 0.6;
    w.r_tt   = 0.0;
    w.c_load = 0.0;
    w.i_ih   = 50e-6;
    w.i_il   = 10e-6;
    w.i_tol  = 1e-6;
    return w;
  endfunction

  function automatic ams_i_t r2i_drv(
    input real i,
    input real t_slew = 50e-12,
    input real r_out  = 1e6,
    input real c_drv  = 0.0
  );
    ams_i_t w;
    w        = ams_i_default();
    w.val    = 1'b1;
    w.i      = i;
    w.t_rise = t_slew;
    w.t_fall = t_slew;
    w.r_out  = r_out;
    w.c_drv  = c_drv;
    return w;
  endfunction

  function automatic ams_i_t l2i_drv(
    input logic val,
    input real  i_on   = 100e-6,
    input real  i_off  = 0.0,
    input real  t_rise = 50e-12,
    input real  t_fall = 50e-12,
    input real  r_out  = 1e6,
    input real  c_drv  = 0.0
  );
    ams_i_t w;
    w        = ams_i_default();
    w.val    = val;
    w.i_on   = i_on;
    w.i_off  = i_off;
    w.i      = (val === 1'b1) ? i_on : i_off;
    w.t_rise = t_rise;
    w.t_fall = t_fall;
    w.r_out  = r_out;
    w.c_drv  = c_drv;
    return w;
  endfunction

  // TB-side compliance/load configuration driver for i2r_out
  function automatic ams_i_t i2r_cfg(
    input real vtt    = 0.6,
    input real r_tt   = 0.0,
    input real c_load = 0.0,
    input real i_tol  = 1e-6
  );
    ams_i_t w;
    w        = ams_i_default();
    w.val    = 1'bz;
    w.r_out  = 0.0;
    w.vtt    = vtt;
    w.r_tt   = r_tt;
    w.c_load = c_load;
    w.i_tol  = i_tol;
    return w;
  endfunction

  // TB-side compliance/threshold configuration driver for i2l_out
  function automatic ams_i_t i2l_cfg(
    input real i_ih   = 50e-6,
    input real i_il   = 10e-6,
    input real vtt    = 0.6,
    input real r_tt   = 0.0,
    input real c_load = 0.0
  );
    ams_i_t w;
    w        = ams_i_default();
    w.val    = 1'bz;
    w.r_out  = 0.0;
    w.i_ih   = i_ih;
    w.i_il   = i_il;
    w.vtt    = vtt;
    w.r_tt   = r_tt;
    w.c_load = c_load;
    return w;
  endfunction

  function automatic ams_i_t resolve_ams_i(input ams_i_t drivers[]);
    ams_i_t res;
    int   active;
    int   has_sense;
    real  i_sum;
    real  sense_i;
    logic sense_val;

    res       = ams_i_default();
    active    = 0;
    has_sense = 0;
    i_sum     = 0.0;
    sense_i   = 0.0;
    sense_val = 1'bx;

    for (int k = 0; k < drivers.size(); k++) begin
      if (drivers[k].r_out < 0.0) begin
        has_sense = 1;
        sense_i   = drivers[k].i;
        sense_val = drivers[k].val;
      end else begin
        if (active == 0) res = drivers[k];
        if (drivers[k].val !== 1'bz) begin
          active = active + 1;
          i_sum  = i_sum + drivers[k].i;
          if (active == 1) res = drivers[k];
        end
      end
    end

    if (active > 0) begin
      res.i = i_sum;
    end else if (has_sense) begin
      res.val = sense_val;
      res.i   = sense_i;
    end
    return res;
  endfunction

  nettype ams_i_t ams_i_net with resolve_ams_i;

endpackage
