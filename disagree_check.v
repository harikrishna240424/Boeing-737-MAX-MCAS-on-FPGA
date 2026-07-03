// ============================================================
//  disagree_check.v
//  Implements Boeing-style AOA sensor disagreement check and
//  stall proximity detection.
//
//  5.5 degrees in Q8.8: 5.5 * 256 = 1408 = 0x0580
//
//  Stall threshold is a parameter (default 15.0 deg = 0x0F00).
//  Set this to match your airframe's actual stall AOA.
//
//  Outputs:
//    sensor_disagree  : high when |Δα| ≥ 5.5°  → inhibit MCAS
//    near_stall       : high when α_avg ≥ STALL_THRESH (and sensors agree)
// ============================================================

module disagree_check #(
    // 5.5 deg * 256 = 1408 = 16'h0580
    parameter [15:0] DISAGREE_THRESH = 16'h0580,
    // 15.0 deg * 256 = 3840 = 16'h0F00  (tune per airframe)
    parameter signed [15:0] STALL_THRESH = 16'sh0F00
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        valid_in,
    input  wire signed [15:0] aoa_avg,      // fused AOA (Q8.8)
    input  wire        [15:0] aoa_diff,     // |Δα|      (Q8.8)
    output reg         sensor_disagree,     // inhibit flag
    output reg         near_stall,          // MCAS activation flag
    output reg         valid_out
);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sensor_disagree <= 1'b0;
            near_stall      <= 1'b0;
            valid_out       <= 1'b0;
        end else begin
            valid_out <= 1'b0;
            if (valid_in) begin
                // Sensor disagreement: |Δα| >= 5.5°
                sensor_disagree <= (aoa_diff >= DISAGREE_THRESH);

                // Near stall: fused AOA >= stall threshold AND sensors agree
                near_stall <= ($signed(aoa_avg) >= STALL_THRESH) &&
                              (aoa_diff < DISAGREE_THRESH);

                valid_out <= 1'b1;
            end
        end
    end

endmodule
