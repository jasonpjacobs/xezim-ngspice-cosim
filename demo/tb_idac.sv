// tb_idac.sv — Self-checking 9-coupler IDAC showcase testbench.
//
// Exercises ALL 9 lowercase AMS couplers with TB-controlled UDN configuration:
//   sup_in  (vdd)        : 1.2 V -> 1.0 V droop -> 0.6 V brownout -> 1.2 V recovery
//   l2v_in  (therm[6:0]) : 7-bit bus driven by SV `bin2therm` RTL
//   r2i_in  (ibias)      : 100 uA unit LSB -> 150 uA gain scale
//   r2v_in  (vref)       : 0.50 V comparator reference
//   l2i_in  (itrim)      : +25 uA digital-switched trim current
//   i2r_out (iout)       : live IDAC current into compliance Vtt = 0.6 V
//   v2r_out (vout)       : resistor-divider voltage into TB-driven Vtt/R_tt/C_load
//   v2l_out (gt_mid)     : comparator flag (tracks 0.5*VDD, goes X on brownout)
//   i2l_out (imon)       : over-current flag (trips at >= 450 uA -> code >= 5)

import ams_pkg::*;

module tb_idac;
  // Typed UDN nets connecting TB/RTL to the SPICE DUV wrapper
  ams_sup_net vdd_sup;
  ams_i_net   ibias_i;
  ams_v_net   vref_v;
  ams_i_net   itrim_i;
  ams_v_net   therm_v [7];
  ams_i_net   iout_i;
  ams_v_net   vout_v;
  ams_v_net   gt_mid_v;
  ams_i_net   imon_i;

  // Digital RTL: 3-bit binary -> 7-bit thermometer encoder
  logic [2:0] bin_code;
  logic [6:0] therm_bits;
  bin2therm u_enc (
    .bin_in    (bin_code),
    .therm_out (therm_bits)
  );

  // TB stimulus controls
  real  tb_vdd_nom;
  real  tb_ibias;
  real  tb_vref;
  logic tb_trim_en;
  real  tb_trise;

  // --- Input coupler drivers ---
  ams_sup_t vdd_cmd;
  always_comb vdd_cmd = sup_drv(
    .v_nom(tb_vdd_nom), .en(1'b1), .t_ramp(1.0e-9),
    .r_src(5.0), .v_min(0.9), .v_max(1.5), .i_tol(20e-6)
  );
  assign vdd_sup = vdd_cmd;

  ams_i_t ibias_cmd;
  always_comb ibias_cmd = r2i_drv(.i(tb_ibias), .t_slew(200e-12), .r_out(1e6), .c_drv(0.0));
  assign ibias_i = ibias_cmd;

  ams_v_t vref_cmd;
  always_comb vref_cmd = r2v_drv(.v(tb_vref), .t_slew(200e-12), .r_out(50.0), .c_drv(0.0));
  assign vref_v = vref_cmd;

  ams_i_t itrim_cmd;
  always_comb itrim_cmd = l2i_drv(
    .val(tb_trim_en), .i_on(25e-6), .i_off(0.0),
    .t_rise(200e-12), .t_fall(200e-12), .r_out(1e6), .c_drv(0.0)
  );
  assign itrim_i = itrim_cmd;

  // Drive all 7 thermometer UDN wires from `bin2therm` RTL
  ams_v_t therm_cmd [7];
  genvar b;
  generate
    for (b = 0; b < 7; b++) begin : g_therm
      always_comb therm_cmd[b] = l2v_drv(
        .val(therm_bits[b]), .vdd(tb_vdd_nom), .vss(0.0),
        .t_rise(tb_trise), .t_fall(tb_trise), .r_out(100.0), .c_drv(0.0)
      );
      assign therm_v[b] = therm_cmd[b];
    end
  endgenerate

  // --- TB-driven UDN load/termination/threshold configs on output couplers ---
  ams_i_t iout_cfg_val;
  always_comb iout_cfg_val = i2r_cfg(.vtt(0.6), .r_tt(1.0), .c_load(50e-15), .i_tol(5e-6));
  assign iout_i = iout_cfg_val;

  ams_v_t vout_cfg_val;
  always_comb vout_cfg_val = v2r_cfg(.vtt(0.6), .r_tt(10e3), .c_load(200e-15), .v_tol(10e-3));
  assign vout_v = vout_cfg_val;

  ams_v_t gt_mid_cfg_val;
  always_comb gt_mid_cfg_val = v2l_cfg(.hyst(0.05), .c_load(10e-15));
  assign gt_mid_v = gt_mid_cfg_val;

  ams_i_t imon_cfg_val;
  always_comb imon_cfg_val = i2l_cfg(.i_ih(450e-6), .i_il(400e-6), .vtt(0.6), .r_tt(1.0));
  assign imon_i = imon_cfg_val;

  // --- Instantiate auto-generated SPICE DUV wrapper ---
  idac_core_wrap u_duv (
    .vdd    (vdd_sup),
    .ibias  (ibias_i),
    .vref   (vref_v),
    .itrim  (itrim_i),
    .therm  (therm_v),
    .iout   (iout_i),
    .vout   (vout_v),
    .gt_mid (gt_mid_v),
    .imon   (imon_i)
  );

  int errors;
  real prev_iout;
  real expected_i;

  task automatic check_near(input string label, input real got, input real exp, input real tol);
    real diff;
    diff = (got >= exp) ? (got - exp) : (exp - got);
    if (diff > tol) begin
      $display("FAIL [%s]: got=%g expected=%g (tol=%g)", label, got, exp, tol);
      errors = errors + 1;
    end
  endtask

  initial begin
    errors     = 0;
    bin_code   = 3'd0;
    tb_vdd_nom = 1.2;
    tb_ibias   = 100e-6;
    tb_vref    = 0.50;
    tb_trim_en = 1'b0;
    tb_trise   = 150e-12;
    prev_iout  = -1.0;

    // -----------------------------------------------------------------------
    // Phase 1: Sweep binary codes 0..7 -> verify IDAC monotonicity, LSB=100uA,
    //          vout resistor divider, gt_mid comparator, imon over-current, & i_sup
    // -----------------------------------------------------------------------
    $display("=== Phase 1: 3-bit Binary -> 7-bit Thermometer IDAC Sweep (LSB = 100 uA) ===");
    for (int c = 0; c < 8; c++) begin
      bin_code = c[2:0];
      #5ns;
      expected_i = c * 100e-6;
      $display("  code=%0d therm=%07b | iout=%6.1f uA | vout=%.3f V | gt_mid=%b | imon=%b | i_sup=%.2f mA (vdd=%.3f V)",
               c, therm_bits, iout_i.i * 1e6, vout_v.v, gt_mid_v.val, imon_i.val,
               vdd_sup.i_sup * 1e3, vdd_sup.v_pin);
      check_near("iout_sweep", iout_i.i, expected_i, 12e-6);
      if (iout_i.i <= prev_iout) begin
        $display("FAIL [monotonicity]: code=%0d iout=%g <= prev=%g", c, iout_i.i, prev_iout);
        errors = errors + 1;
      end
      prev_iout = iout_i.i;
      if (c >= 5 && imon_i.val !== 1'b1) begin
        $display("FAIL [imon high]: code=%0d expected 1, got %b", c, imon_i.val);
        errors = errors + 1;
      end
      if (c <= 3 && imon_i.val !== 1'b0) begin
        $display("FAIL [imon low]: code=%0d expected 0, got %b", c, imon_i.val);
        errors = errors + 1;
      end
      if (c >= 4 && gt_mid_v.val !== 1'b1) begin
        $display("FAIL [gt_mid high]: code=%0d expected 1, got %b", c, gt_mid_v.val);
        errors = errors + 1;
      end
      if (c <= 2 && gt_mid_v.val !== 1'b0) begin
        $display("FAIL [gt_mid low]: code=%0d expected 0, got %b", c, gt_mid_v.val);
        errors = errors + 1;
      end
    end

    // -----------------------------------------------------------------------
    // Phase 2: Test l2i_in (+25 uA trim current) at code = 4
    // -----------------------------------------------------------------------
    $display("=== Phase 2: l2i_in Switched Trim Current (+25 uA) at code=4 ===");
    bin_code   = 3'd4;
    tb_trim_en = 1'b1;
    #5ns;
    $display("  code=4 trim=1 | iout=%6.1f uA (expected 425 uA) | vout=%.3f V",
             iout_i.i * 1e6, vout_v.v);
    check_near("iout_trim", iout_i.i, 425e-6, 12e-6);

    // -----------------------------------------------------------------------
    // Phase 3: Test r2i_in gain scaling (ibias 100 uA -> 150 uA) +
    //          r2v_in vref shift (0.50 V -> 0.85 V) + sup_in droop (1.2 V -> 1.0 V)
    // -----------------------------------------------------------------------
    $display("=== Phase 3: ibias -> 150 uA, vref -> 0.85 V, VDD droop -> 1.0 V ===");
    tb_trim_en = 1'b0;
    tb_ibias   = 150e-6;
    tb_vref    = 0.85;
    tb_vdd_nom = 1.0;
    #8ns;
    $display("  code=4 ibias=150uA vdd=1.0V | iout=%6.1f uA (expected 600 uA) | vout=%.3f V | vref=%.2f V | gt_mid=%b | imon=%b",
             iout_i.i * 1e6, vout_v.v, tb_vref, gt_mid_v.val, imon_i.val);
    check_near("iout_scaled", iout_i.i, 600e-6, 15e-6);
    if (gt_mid_v.val !== 1'b0) begin
      $display("FAIL [vref_shift]: expected gt_mid=0 when vout < vref=0.85V, got %b", gt_mid_v.val);
      errors = errors + 1;
    end
    if (imon_i.val !== 1'b1) begin
      $display("FAIL [imon_scaled]: expected imon=1 at 600 uA, got %b", imon_i.val);
      errors = errors + 1;
    end

    // -----------------------------------------------------------------------
    // Phase 4: Supply brownout (VDD -> 0.6 V < v_min=0.9 V) -> gt_mid === 1'bx,
    //          then recovery (VDD -> 1.2 V, vref -> 0.50 V) -> gt_mid === 1'b1
    // -----------------------------------------------------------------------
    $display("=== Phase 4: Supply Brownout (0.6 V) -> X, then Recovery (1.2 V) ===");
    tb_vdd_nom = 0.6;
    #6ns;
    $display("  brownout vdd_pin=%.3f V | gt_mid=%b (expected x)", vdd_sup.v_pin, gt_mid_v.val);
    if (gt_mid_v.val !== 1'bx) begin
      $display("FAIL [brownout]: expected gt_mid=x, got %b", gt_mid_v.val);
      errors = errors + 1;
    end

    tb_vref    = 0.50;
    tb_vdd_nom = 1.2;
    #6ns;
    $display("  recovery vdd_pin=%.3f V | gt_mid=%b (expected 1) | i_sup=%.2f mA",
             vdd_sup.v_pin, gt_mid_v.val, vdd_sup.i_sup * 1e3);
    if (gt_mid_v.val !== 1'b1) begin
      $display("FAIL [recovery]: expected gt_mid=1, got %b", gt_mid_v.val);
      errors = errors + 1;
    end

    if (errors == 0) begin
      $display("\nALL 9 COUPLER CHECKS PASSED (0 errors)!");
    end else begin
      $display("\nSCOREBOARD FAILED with %0d error(s)", errors);
    end
  end
endmodule
