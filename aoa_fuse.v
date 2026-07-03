// ============================================================
//  aoa_fuse.v
//  Fuses two independent Kalman-filtered AOA estimates.
//
//  Operations:
//    aoa_avg  = (alpha1 + alpha2) / 2   (arithmetic mean, Q8.8)
//    aoa_diff = |alpha1 - alpha2|        (absolute difference, Q8.8)
//
//  Both inputs are Q8.8 signed.
//  Division by 2 is an arithmetic right-shift by 1.
// ============================================================

module aoa_fuse (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        valid_in,            // both KF outputs ready
    input  wire signed [15:0] alpha1,       // KF1 estimate (Q8.8)
    input  wire signed [15:0] alpha2,       // KF2 estimate (Q8.8)
    output reg  signed [15:0] aoa_avg,      // fused average (Q8.8)
    output reg         [15:0] aoa_diff,     // |alpha1 - alpha2| (Q8.8, unsigned)
    output reg         valid_out
);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aoa_avg   <= 16'sh0000;
            aoa_diff  <= 16'h0000;
            valid_out <= 1'b0;
        end else begin
            valid_out <= 1'b0;
            if (valid_in) begin
                // Average: sign-extend sum then arithmetic right shift
                aoa_avg  <= ($signed(alpha1) + $signed(alpha2)) >>> 1;

                // Absolute difference
                if ($signed(alpha1) >= $signed(alpha2))
                    aoa_diff <= alpha1 - alpha2;
                else
                    aoa_diff <= alpha2 - alpha1;

                valid_out <= 1'b1;
            end
        end
    end

endmodule
