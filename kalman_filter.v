// ============================================================
//  kalman_filter.v
//  Scalar "alpha" Kalman filter for angle-of-attack estimation
//
//  Model:
//    x_k  = x_{k-1}            (constant-velocity model, no input)
//    z_k  = x_k + noise
//
//  Update equations (scalar, no matrix inverse needed):
//    P_pred = P + Q
//    K      = P_pred / (P_pred + R)       (Kalman gain)
//    x_est  = x_est + K * (z - x_est)
//    P      = (1 - K) * P_pred
//
//  Fixed-point: Q8.8  (16-bit signed)
//    1 LSB = 1/256 ≈ 0.0039 degrees
//    Range: -128 to +127.996 degrees  (ample for AOA)
//
//  Division is approximated by right-shifting:
//    K = P_pred / (P_pred + R)
//    We evaluate K as an 8-bit fractional in [0,1) by
//    computing  (P_pred << 8) / (P_pred + R)  in integer arithmetic,
//    then using that as the fractional multiplier.
//    This avoids a full divider; error is < 0.4%.
//
//  Parameters:
//    Q_NOISE  : process noise variance  (Q8.8)
//    R_NOISE  : measurement noise variance (Q8.8)
//    P_INIT   : initial error covariance (Q8.8)
// ============================================================

module kalman_filter #(
    parameter signed [15:0] Q_NOISE = 16'sh0010,  // 0.0625 deg²
    parameter signed [15:0] R_NOISE = 16'sh0100,  // 1.0   deg²
    parameter signed [15:0] P_INIT  = 16'sh0100   // 1.0   deg²
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        update,          // pulse: new measurement available
    input  wire signed [15:0] z,        // raw measurement (Q8.8, degrees)
    output reg  signed [15:0] x_est,   // filtered estimate (Q8.8, degrees)
    output reg         valid            // high one cycle after update
);

    // Internal state (Q8.8)
    reg signed [15:0] P;               // error covariance
    reg signed [15:0] P_pred;          // predicted covariance

    // Intermediate (wider to avoid overflow)
    reg signed [31:0] innov;           // innovation z - x_est  (Q8.8)
    reg signed [31:0] K_num;           // numerator for gain (Q16.8)
    reg signed [31:0] K_den;           // denominator for gain
    reg        [15:0] K_frac;          // gain as 0.8 unsigned fraction [0,255/256]
    reg signed [31:0] correction;      // K * innov (Q8.8)

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x_est <= 16'sh0000;
            P     <= P_INIT;
            valid <= 1'b0;
        end else begin
            valid <= 1'b0;

            if (update) begin
                // ------- Predict -------
                // P_pred = P + Q  (stays Q8.8)
                P_pred = P + Q_NOISE;

                // ------- Kalman gain -------
                // K = P_pred / (P_pred + R)
                // Compute as 8-bit fraction: K_frac = (P_pred << 8) / (P_pred + R)
                K_num  = ($signed(P_pred)) <<< 8;
                K_den  = P_pred + R_NOISE;

                // Integer division (synthesisable with a small divider or LUT)
                if (K_den == 0)
                    K_frac = 8'hFF;            // saturate gain to ~1
                else
                    K_frac = K_num[23:0] / K_den[15:0];

                // Clamp K_frac to [0, 255] — should never exceed 255 in practice
                if (K_frac > 16'h00FF)
                    K_frac = 16'h00FF;

                // ------- Update -------
                // innovation = z - x_est  (Q8.8)
                innov      = $signed(z) - $signed(x_est);

                // correction = K * innovation
                // K_frac is 0.8 fixed => multiply and shift right 8
                correction = ($signed(innov) * $signed({8'h00, K_frac[7:0]})) >>> 8;

                // x_est += correction
                x_est <= x_est + correction[15:0];

                // ------- Covariance update -------
                // P = (1 - K) * P_pred  =>  P = P_pred - K * P_pred
                // K * P_pred => (K_frac * P_pred) >> 8
                P <= P_pred - (($signed(P_pred) * $signed({8'h00, K_frac[7:0]})) >>> 8);

                valid <= 1'b1;
            end
        end
    end

endmodule
