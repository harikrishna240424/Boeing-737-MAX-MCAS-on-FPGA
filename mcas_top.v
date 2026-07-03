// ============================================================
//  mcas_top.v
//  Top-level MCAS Kalman + PID integration
//
//  Clock domain: single synchronous design.
//  All data paths use Q8.8 signed fixed-point.
//
//  Port overview:
//    clk            : system clock
//    rst_n          : active-low synchronous reset
//    aoa_raw_1/2    : raw AOA sensor readings (Q8.8, degrees)
//    sensor_update  : pulse when new sensor data is available
//    trim_cmd       : stabilizer nose-up trim output (Q8.8, degrees)
//    mcas_active    : MCAS PID is running
//    mcas_inhibited : sensor disagree flag (mirrors cockpit warning)
//    near_stall     : stall proximity detected
// ============================================================

module mcas_top #(
    // Kalman tuning (Q8.8)
    parameter signed [15:0] Q_NOISE     = 16'sh0010,  // process noise
    parameter signed [15:0] R_NOISE     = 16'sh0100,  // measurement noise
    parameter signed [15:0] P_INIT      = 16'sh0100,  // initial covariance
    // Thresholds (Q8.8)
    parameter        [15:0] DISAGREE_TH = 16'h0580,   // 5.5 deg
    parameter signed [15:0] STALL_TH    = 16'sh0F00   // 15.0 deg
)(
    input  wire        clk,
    input  wire        rst_n,

    // Sensor inputs
    input  wire signed [15:0] aoa_raw_1,   // sensor 1 (Q8.8)
    input  wire signed [15:0] aoa_raw_2,   // sensor 2 (Q8.8)
    input  wire               sensor_update,

    // Outputs
    output wire signed [15:0] trim_cmd,    // to stabilizer actuator
    output wire               mcas_active,
    output wire               mcas_done,
    output wire               mcas_inhibited,
    output wire               near_stall
);

    // ---- KF1 ----
    wire signed [15:0] alpha1;
    wire               kf1_valid;

    kalman_filter #(
        .Q_NOISE(Q_NOISE),
        .R_NOISE(R_NOISE),
        .P_INIT (P_INIT)
    ) kf1 (
        .clk    (clk),
        .rst_n  (rst_n),
        .update (sensor_update),
        .z      (aoa_raw_1),
        .x_est  (alpha1),
        .valid  (kf1_valid)
    );

    // ---- KF2 ----
    wire signed [15:0] alpha2;
    wire               kf2_valid;

    kalman_filter #(
        .Q_NOISE(Q_NOISE),
        .R_NOISE(R_NOISE),
        .P_INIT (P_INIT)
    ) kf2 (
        .clk    (clk),
        .rst_n  (rst_n),
        .update (sensor_update),
        .z      (aoa_raw_2),
        .x_est  (alpha2),
        .valid  (kf2_valid)
    );

    // ---- Fuse (both KFs tick together, use kf1_valid) ----
    wire signed [15:0] aoa_avg;
    wire        [15:0] aoa_diff;
    wire               fuse_valid;

    aoa_fuse fuse (
        .clk      (clk),
        .rst_n    (rst_n),
        .valid_in (kf1_valid & kf2_valid),
        .alpha1   (alpha1),
        .alpha2   (alpha2),
        .aoa_avg  (aoa_avg),
        .aoa_diff (aoa_diff),
        .valid_out(fuse_valid)
    );

    // ---- Disagree check + stall detection ----
    wire sensor_disagree_w;
    wire near_stall_w;
    wire check_valid;

    disagree_check #(
        .DISAGREE_THRESH(DISAGREE_TH),
        .STALL_THRESH   (STALL_TH)
    ) chk (
        .clk            (clk),
        .rst_n          (rst_n),
        .valid_in       (fuse_valid),
        .aoa_avg        (aoa_avg),
        .aoa_diff       (aoa_diff),
        .sensor_disagree(sensor_disagree_w),
        .near_stall     (near_stall_w),
        .valid_out      (check_valid)
    );

    // ---- PID (enabled only when near_stall AND sensors agree) ----
    wire pid_enable = near_stall_w & ~sensor_disagree_w;

    pid_controller #(
        .STALL_TH (STALL_TH)  // not used internally but for reference
    ) pid (
        .clk        (clk),
        .rst_n      (rst_n),
        .enable     (pid_enable),
        .valid_in   (check_valid),
        .aoa_fused  (aoa_avg),
        .trim_cmd   (trim_cmd),
        .mcas_active(mcas_active),
        .mcas_done  (mcas_done)
    );

    // Output assignments
    assign mcas_inhibited = sensor_disagree_w;
    assign near_stall     = near_stall_w;

endmodule
