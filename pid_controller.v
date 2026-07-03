module pid_controller #(
    parameter signed [15:0] FIVE_DEG = 16'sh0500,
    parameter signed [15:0] KP_GAIN  = 16'sh0020,
    parameter signed [15:0] KI_GAIN  = 16'sh0008,
    parameter signed [15:0] KD_GAIN  = 16'sh0010,
    parameter signed [31:0] IMAX     = 32'sh00800000,
    parameter signed [15:0] MAX_TRIM = 16'sh1E00,
    parameter signed [15:0] DEADBAND = 16'sh0019
)(
    input  wire               clk,
    input  wire               rst_n,
    input  wire               enable,
    input  wire               valid_in,
    input  wire signed [15:0] aoa_fused,

    output reg  signed [15:0] trim_cmd,
    output reg                mcas_active,
    output reg                mcas_done
);

    //---------------------------------------------------------
    // Registers
    //---------------------------------------------------------
    reg signed [15:0] alpha_target;
    reg               was_enabled;

    reg signed [31:0] integrator;
    reg signed [15:0] prev_error;

    wire signed [15:0] error;
    assign error = alpha_target - aoa_fused;

    // Temporary variables (must be declared here in Verilog)
    reg signed [31:0] P_term;
    reg signed [31:0] I_term;
    reg signed [31:0] D_term;
    reg signed [31:0] pid_out;
    reg signed [31:0] new_integrator;
    reg signed [15:0] deriv;

    //---------------------------------------------------------
    // PID Logic
    //---------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            trim_cmd      <= 16'sh0000;
            mcas_active   <= 1'b0;
            mcas_done     <= 1'b0;
            integrator    <= 32'sh00000000;
            prev_error    <= 16'sh0000;
            alpha_target  <= 16'sh0000;
            was_enabled   <= 1'b0;

            P_term        <= 32'sd0;
            I_term        <= 32'sd0;
            D_term        <= 32'sd0;
            pid_out       <= 32'sd0;
            new_integrator<= 32'sd0;
            deriv         <= 16'sd0;

        end else begin

            // Rising edge of enable
            if (enable && !was_enabled) begin
                alpha_target <= aoa_fused - FIVE_DEG;
                integrator   <= 32'sd0;
                prev_error   <= 16'sd0;
                mcas_done    <= 1'b0;
            end

            was_enabled <= enable;

            // Disable
            if (!enable) begin
                mcas_active <= 1'b0;
                mcas_done   <= 1'b0;
            end

            if (enable && valid_in && !mcas_done) begin

                mcas_active <= 1'b1;

                if ((error <= DEADBAND) && (error >= -DEADBAND)) begin

                    mcas_done   <= 1'b1;
                    mcas_active <= 1'b0;
                    trim_cmd    <= 16'sd0;

                end
                else begin

                    // Proportional
                    P_term = ($signed(KP_GAIN) * $signed(error)) >>> 8;

                    // Integral
                    new_integrator = integrator + error;

                    if (new_integrator > IMAX)
                        new_integrator = IMAX;
                    else if (new_integrator < -IMAX)
                        new_integrator = -IMAX;

                    integrator <= new_integrator;

                    I_term = ($signed(KI_GAIN) * new_integrator) >>> 16;

                    // Derivative
                    deriv = error - prev_error;
                    prev_error <= error;

                    D_term = ($signed(KD_GAIN) * $signed(deriv)) >>> 8;

                    // PID Sum
                    pid_out = P_term + I_term + D_term;

                    if (pid_out > MAX_TRIM)
                        pid_out = MAX_TRIM;
                    else if (pid_out < -MAX_TRIM)
                        pid_out = -MAX_TRIM;

                    trim_cmd <= pid_out[15:0];

                end
            end
        end
    end

endmodule