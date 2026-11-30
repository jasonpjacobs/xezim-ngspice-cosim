* idac_core.sp — 3-bit (7-element thermometer) Current-Steering IDAC +
*                Resistor-Divider I-to-V Output + Comparator + Current Monitor.
*
* Exercises all 9 lowercase AMS coupler flavors:
*   vdd          (sup_in)  : supply rail (r_src=5 Ohm, live i_sup & v_pin)
*   ibias        (r2i_in)  : unit bias current (100 uA -> 1 LSB)
*   vref         (r2v_in)  : comparator reference voltage
*   itrim        (l2i_in)  : digital-switched +25 uA trim current
*   therm_0..6   (l2v_in)  : 7-bit thermometer steering bus from SV RTL
*   iout         (i2r_out) : steered DAC current output (into compliance Vtt)
*   vout         (v2r_out) : resistor-divider voltage output (Vtt, R_tt, C_load)
*   gt_mid       (v2l_out) : comparator output (tracks 0.5*v(vdd), X on brownout)
*   imon         (i2l_out) : mirrored over-current monitor flag

.subckt idac_core vdd ibias vref itrim therm_0 therm_1 therm_2 therm_3 therm_4 therm_5 therm_6 iout vout gt_mid imon

* Core quiescent supply draw (~0.6 mA at 1.2 V)
R_q vdd 0 2k

* Unit bias current & trim current sense resistors (100 uA * 5k = 0.5 V)
R_bias ibias 0 5k
R_trim itrim 0 5k

* 7 current-steering unit cells: draw I_unit from vdd and steer into dac_sum
B_c0 vdd dac_sum I = (v(ibias)/5k) * 0.5 * (1 + tanh(12 * (v(therm_0) - 0.5*v(vdd))))
B_c1 vdd dac_sum I = (v(ibias)/5k) * 0.5 * (1 + tanh(12 * (v(therm_1) - 0.5*v(vdd))))
B_c2 vdd dac_sum I = (v(ibias)/5k) * 0.5 * (1 + tanh(12 * (v(therm_2) - 0.5*v(vdd))))
B_c3 vdd dac_sum I = (v(ibias)/5k) * 0.5 * (1 + tanh(12 * (v(therm_3) - 0.5*v(vdd))))
B_c4 vdd dac_sum I = (v(ibias)/5k) * 0.5 * (1 + tanh(12 * (v(therm_4) - 0.5*v(vdd))))
B_c5 vdd dac_sum I = (v(ibias)/5k) * 0.5 * (1 + tanh(12 * (v(therm_5) - 0.5*v(vdd))))
B_c6 vdd dac_sum I = (v(ibias)/5k) * 0.5 * (1 + tanh(12 * (v(therm_6) - 0.5*v(vdd))))

* Switched trim current summed into dac_sum
B_trim vdd dac_sum I = v(itrim) / 5k

* Internal 0 V ammeter passes total steered current directly to `iout`
V_dac_sense dac_sum iout dc 0

* Resistor-divider I-to-V output stage feeding `vout` (loaded by v2r_out Vtt/R_tt/C_load)
B_i2v vout_src 0 V = 0.1 + 1.2k * i(V_dac_sense)
R_div_ser vout_src vout 1k
R_div_shunt vout 0 10k

* Supply-referenced comparator: `gt_mid` high when v(vout) > v(vref)
B_cmp gt_mid 0 V = v(vdd) * 0.5 * (1 + tanh(30 * (v(vout) - v(vref))))

* Mirrored output current monitor feeding `imon` (i2l_out over-current detector)
B_imon vdd imon I = i(V_dac_sense)

.ends idac_core
