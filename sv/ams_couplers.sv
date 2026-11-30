// ams_couplers.sv — Lowercase AMS coupler primitives bridging SV UDNs to SPICE.
//
// Voltage couplers : l2v_in, r2v_in, v2l_out, v2r_out
// Supply coupler   : sup_in (r_src default 5 Ohm, live i_sup & v_pin readback)
// Current couplers : l2i_in, r2i_in, i2l_out, i2r_out
//
// Output couplers (`v2l_out`, `v2r_out`, `i2l_out`, `i2r_out`) and `sup_in`
// use `inout` UDN ports with a negative resistance sentinel (`r_out = -1.0` /
// `r_src = -1.0`) so the SV testbench can drive load/termination/threshold
// config directly on the UDN wire and read live SPICE sense values back on
// the exact same wire.

import ams_pkg::*;

// ===========================================================================
// 1. Voltage Couplers
// ===========================================================================

module l2v_in #(
  parameter string SPICE_NODE = "",
  parameter string SPICE_VSS  = "0"
) (
  input ams_v_net pin
);
  logic __val;
  real  __vdd, __vss, __v_x;
  real  __t_rise, __t_fall;
  real  __r_out, __r_z, __c_drv;

  assign __val    = pin.val;
  assign __vdd    = pin.vdd;
  assign __vss    = pin.vss;
  assign __v_x    = pin.v_x;
  assign __t_rise = pin.t_rise;
  assign __t_fall = pin.t_fall;
  assign __r_out  = pin.r_out;
  assign __r_z    = pin.r_z;
  assign __c_drv  = pin.c_drv;
endmodule

module r2v_in #(
  parameter string SPICE_NODE = "",
  parameter string SPICE_VSS  = "0"
) (
  input ams_v_net pin
);
  real __v;
  real __t_slew;
  real __r_out;
  real __c_drv;

  assign __v      = pin.v;
  assign __t_slew = pin.t_rise;
  assign __r_out  = pin.r_out;
  assign __c_drv  = pin.c_drv;
endmodule

module v2l_out #(
  parameter string SPICE_NODE = "",
  parameter string SPICE_VDD  = "vdd",
  parameter string SPICE_VSS  = "0"
) (
  inout ams_v_net pin
);
  // TB-controlled config fields read from UDN by VPI
  real __vtt, __r_tt, __c_load, __hyst;
  assign __vtt    = pin.vtt;
  assign __r_tt   = pin.r_tt;
  assign __c_load = pin.c_load;
  assign __hyst   = pin.hyst;

  // Sense fields driven by VPI from Ngspice (0.5*(VDD+VSS) trigger; 'x on brownout)
  logic __val = 1'bx;
  real  __v   = 0.0;

  ams_v_t __sense_drv;
  always_comb begin
    __sense_drv       = ams_v_default();
    __sense_drv.r_out = -1.0; // sentinel for resolve_ams_v sense-only merge
    __sense_drv.val   = __val;
    __sense_drv.v     = __v;
  end
  assign pin = __sense_drv;
endmodule

module v2r_out #(
  parameter string SPICE_NODE = "",
  parameter string SPICE_VSS  = "0"
) (
  inout ams_v_net pin
);
  // TB-controlled termination/load config read from UDN by VPI
  real __vtt, __r_tt, __c_load, __v_tol;
  assign __vtt    = pin.vtt;
  assign __r_tt   = pin.r_tt;
  assign __c_load = pin.c_load;
  assign __v_tol  = pin.v_tol;

  // Live voltage driven by VPI from Ngspice accepted timesteps
  real __v = 0.0;

  ams_v_t __sense_drv;
  always_comb begin
    __sense_drv       = ams_v_default();
    __sense_drv.r_out = -1.0;
    __sense_drv.val   = 1'b1;
    __sense_drv.v     = __v;
  end
  assign pin = __sense_drv;
endmodule

// ===========================================================================
// 2. Supply Coupler (defaults r_src = 5 Ohm, back-annotates i_sup & v_pin)
// ===========================================================================

module sup_in #(
  parameter string SPICE_NODE = "vdd",
  parameter string SPICE_VSS  = "0"
) (
  inout ams_sup_net pin
);
  logic __en;
  real  __v_nom, __t_ramp, __r_src, __l_bond, __c_decap;
  real  __v_min, __v_max, __i_tol;

  assign __en      = pin.en;
  assign __v_nom   = pin.v_nom;
  assign __t_ramp  = pin.t_ramp;
  assign __r_src   = pin.r_src;
  assign __l_bond  = pin.l_bond;
  assign __c_decap = pin.c_decap;
  assign __v_min   = pin.v_min;
  assign __v_max   = pin.v_max;
  assign __i_tol   = pin.i_tol;

  real __v_pin = 0.0;
  real __i_sup = 0.0;

  ams_sup_t __sense_drv;
  always_comb begin
    __sense_drv       = ams_sup_default();
    __sense_drv.r_src = -1.0;
    __sense_drv.v_pin = __v_pin;
    __sense_drv.i_sup = __i_sup;
  end
  assign pin = __sense_drv;
endmodule

// ===========================================================================
// 3. Current Couplers
// ===========================================================================

module r2i_in #(
  parameter string SPICE_NODE = "",
  parameter string SPICE_VSS  = "0"
) (
  input ams_i_net pin
);
  real __i;
  real __t_slew;
  real __r_out;
  real __c_drv;

  assign __i      = pin.i;
  assign __t_slew = pin.t_rise;
  assign __r_out  = pin.r_out;
  assign __c_drv  = pin.c_drv;
endmodule

module l2i_in #(
  parameter string SPICE_NODE = "",
  parameter string SPICE_VSS  = "0"
) (
  input ams_i_net pin
);
  logic __val;
  real  __i_on, __i_off;
  real  __t_rise, __t_fall;
  real  __r_out, __c_drv;

  assign __val    = pin.val;
  assign __i_on   = pin.i_on;
  assign __i_off  = pin.i_off;
  assign __t_rise = pin.t_rise;
  assign __t_fall = pin.t_fall;
  assign __r_out  = pin.r_out;
  assign __c_drv  = pin.c_drv;
endmodule

module i2r_out #(
  parameter string SPICE_NODE = "",
  parameter string SPICE_VSS  = "0"
) (
  inout ams_i_net pin
);
  real __vtt, __r_tt, __c_load, __i_tol;
  assign __vtt    = pin.vtt;
  assign __r_tt   = pin.r_tt;
  assign __c_load = pin.c_load;
  assign __i_tol  = pin.i_tol;

  real __i = 0.0;

  ams_i_t __sense_drv;
  always_comb begin
    __sense_drv       = ams_i_default();
    __sense_drv.r_out = -1.0;
    __sense_drv.val   = 1'b1;
    __sense_drv.i     = __i;
  end
  assign pin = __sense_drv;
endmodule

module i2l_out #(
  parameter string SPICE_NODE = "",
  parameter string SPICE_VSS  = "0"
) (
  inout ams_i_net pin
);
  real __vtt, __r_tt, __c_load, __i_ih, __i_il;
  assign __vtt    = pin.vtt;
  assign __r_tt   = pin.r_tt;
  assign __c_load = pin.c_load;
  assign __i_ih   = pin.i_ih;
  assign __i_il   = pin.i_il;

  logic __val = 1'bx;
  real  __i   = 0.0;

  ams_i_t __sense_drv;
  always_comb begin
    __sense_drv       = ams_i_default();
    __sense_drv.r_out = -1.0;
    __sense_drv.val   = __val;
    __sense_drv.i     = __i;
  end
  assign pin = __sense_drv;
endmodule
