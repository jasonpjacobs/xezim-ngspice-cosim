// bin2therm.sv — Synthesizable 3-bit binary to 7-bit thermometer encoder RTL.

module bin2therm (
  input  logic [2:0] bin_in,
  output logic [6:0] therm_out
);
  always_comb begin
    case (bin_in)
      3'd0: therm_out = 7'b000_0000;
      3'd1: therm_out = 7'b000_0001;
      3'd2: therm_out = 7'b000_0011;
      3'd3: therm_out = 7'b000_0111;
      3'd4: therm_out = 7'b000_1111;
      3'd5: therm_out = 7'b001_1111;
      3'd6: therm_out = 7'b011_1111;
      3'd7: therm_out = 7'b111_1111;
      default: therm_out = 7'bxxx_xxxx;
    endcase
  end
endmodule
