// Auto-generated AMS wrapper for SPICE .subckt idac_core
// Source: idac_core.sp

import ams_pkg::*;

module idac_core_wrap (
  inout  ams_sup_net vdd,
  input  ams_i_net ibias,
  input  ams_v_net vref,
  input  ams_i_net itrim,
  input  ams_v_net therm [7],
  inout  ams_i_net iout,
  inout  ams_v_net vout,
  inout  ams_v_net gt_mid,
  inout  ams_i_net imon
);
  // Bound SPICE subcircuit: "idac_core"
  sup_in #(.SPICE_NODE("vdd"), .SPICE_VSS("0")) u_vdd (.pin(vdd));
  r2i_in #(.SPICE_NODE("ibias"), .SPICE_VSS("0")) u_ibias (.pin(ibias));
  r2v_in #(.SPICE_NODE("vref"), .SPICE_VSS("0")) u_vref (.pin(vref));
  l2i_in #(.SPICE_NODE("itrim"), .SPICE_VSS("0")) u_itrim (.pin(itrim));
  l2v_in #(.SPICE_NODE("therm_0"), .SPICE_VSS("0")) u_therm_0 (.pin(therm[0]));
  l2v_in #(.SPICE_NODE("therm_1"), .SPICE_VSS("0")) u_therm_1 (.pin(therm[1]));
  l2v_in #(.SPICE_NODE("therm_2"), .SPICE_VSS("0")) u_therm_2 (.pin(therm[2]));
  l2v_in #(.SPICE_NODE("therm_3"), .SPICE_VSS("0")) u_therm_3 (.pin(therm[3]));
  l2v_in #(.SPICE_NODE("therm_4"), .SPICE_VSS("0")) u_therm_4 (.pin(therm[4]));
  l2v_in #(.SPICE_NODE("therm_5"), .SPICE_VSS("0")) u_therm_5 (.pin(therm[5]));
  l2v_in #(.SPICE_NODE("therm_6"), .SPICE_VSS("0")) u_therm_6 (.pin(therm[6]));
  i2r_out #(.SPICE_NODE("iout"), .SPICE_VSS("0")) u_iout (.pin(iout));
  v2r_out #(.SPICE_NODE("vout"), .SPICE_VSS("0")) u_vout (.pin(vout));
  v2l_out #(.SPICE_NODE("gt_mid"), .SPICE_VSS("0"), .SPICE_VDD("vdd")) u_gt_mid (.pin(gt_mid));
  i2l_out #(.SPICE_NODE("imon"), .SPICE_VSS("0")) u_imon (.pin(imon));
endmodule
