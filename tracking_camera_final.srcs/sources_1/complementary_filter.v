`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 15.05.2026 18:08:44
// Design Name: 
// Module Name: complementary_filter
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////

// =========================================================================
// MODULE: COMPLEMENTARY FILTER (Strictly Decoupled 2D Architecture)
// Revision: 20 (Precision Tilt Compensation + Parametric Z-Offset)
// =========================================================================
module complementary_filter (
    input  wire        clk,
    input  wire        rst,
    input  wire        imu_data_ready, 

    // Raw Inputs
    input  wire signed [15:0] raw_accel_x, raw_accel_y, raw_accel_z,
    input  wire signed [15:0] raw_gyro_x, raw_gyro_y, raw_gyro_z,
    input  wire signed [15:0] raw_mag_x, raw_mag_y, raw_mag_z,

    // Filtered Outputs (Center 90 deg = 16384)
    output reg  signed [15:0] out_tilt_angle, 
    output reg  signed [15:0] out_pan_angle,
    output reg                status_led       
);

    // --- Configurable Z-Axis Offset ---
    // If Yaw still drifts when Pitching, adjust this value up or down.
    // (Estimated true offset without vertical earth field for Thailand is ~185 or ~245)
    localparam signed [15:0] MAG_Z_OFFSET = 16'sd218; 

    // --- Rising Edge Detector ---
    reg imu_data_ready_d = 1'b0;
    wire imu_pulse = imu_data_ready & ~imu_data_ready_d;

    // --- State Machine ---
    localparam [2:0] ST_INIT_LOCK  = 3'd0,
                     ST_GYRO_CALIB = 3'd1,
                     ST_READY      = 3'd2,
                     ST_ACTIVE     = 3'd3;

    reg [2:0]  state_reg = ST_INIT_LOCK;
    reg [31:0] timer_cnt = 0;
    reg [10:0] sample_cnt = 0; 

    // --- Calibration Registers ---
    reg signed [31:0] gyro_x_acc, gyro_y_acc, gyro_z_acc;
    reg signed [15:0] gyro_x_bias, gyro_y_bias, gyro_z_bias;

    // --- Magnetometer Calibration ---
    wire signed [15:0] hard_iron_x = raw_mag_x - (-16'sd145);
    wire signed [15:0] hard_iron_y = raw_mag_y - (16'sd124);
    wire signed [15:0] hard_iron_z = raw_mag_z - MAG_Z_OFFSET;

    wire signed [31:0] soft_iron_x_temp = hard_iron_x * 32'sd104;
    wire signed [15:0] calib_mag_x      = soft_iron_x_temp / 32'sd100;
    wire signed [15:0] calib_mag_y      = hard_iron_y;
    
    // --- High-Precision Tilt Compensation for Yaw (Y-axis projection) ---
    // Equation: Y_comp = (M_y * A_z - M_z * A_y)
    wire signed [31:0] mag_y_az = calib_mag_y * raw_accel_z;
    wire signed [31:0] mag_z_ay = hard_iron_z * raw_accel_y;
    wire signed [31:0] y_comp_32 = mag_y_az - mag_z_ay;

    // --- Baselines ---
    reg signed [15:0] initial_pitch = 0;
    reg signed [15:0] initial_yaw   = 0;
    
    // Internal accumulators
    reg signed [31:0] filter_pitch_units = 0;
    reg signed [31:0] filter_yaw_units   = 0;

    // =========================================================================
    // ENGINE 1: PITCH (Strictly Accel + Gyro X)
    // =========================================================================
    wire signed [15:0] accel_pitch_units;
    
    cordic_atan2 u_cordic_pitch (
        .y(raw_accel_y),
        .x(raw_accel_z),
        .angle(accel_pitch_units)
    );

    wire signed [15:0] clean_gyro_pitch = raw_gyro_x - gyro_x_bias; 
    wire signed [31:0] d_pitch_q8 = (clean_gyro_pitch * 32'sd14080) / 32'sd1000;
    wire signed [15:0] raw_pitch_err_16 = accel_pitch_units - filter_pitch_units[23:8];
    wire signed [31:0] pitch_err_q8 = {{16{raw_pitch_err_16[15]}}, raw_pitch_err_16} << 8;
    wire signed [15:0] rel_pitch_16 = filter_pitch_units[23:8] - initial_pitch;
    wire signed [31:0] calc_out_pitch = 32'sd16384 - rel_pitch_16;

    // =========================================================================
    // ENGINE 2: YAW (Strictly Mag + Gyro Z with Tilt Compensation)
    // =========================================================================
    wire signed [15:0] mag_yaw_units;
    
    // Precision scaling: Instead of dividing y_comp_32 by 16384 and then shifting left by 6,
    // we shift right by 8. ( >> 14 << 6 is equivalent to >> 8 ). This keeps fractional data!
    wire signed [15:0] scaled_mag_x = calib_mag_x <<< 6;
    wire signed [15:0] scaled_mag_y = y_comp_32 >>> 8; 

    cordic_atan2 u_cordic_yaw (
        .y(scaled_mag_y),
        .x(scaled_mag_x),
        .angle(mag_yaw_units)
    );

    wire signed [15:0] clean_gyro_yaw = raw_gyro_z - gyro_z_bias; 
    wire signed [31:0] d_yaw_q8 = (clean_gyro_yaw * 32'sd14080) / 32'sd1000;
    wire signed [15:0] raw_yaw_err_16 = mag_yaw_units - filter_yaw_units[23:8];
    wire signed [31:0] yaw_err_q8 = {{16{raw_yaw_err_16[15]}}, raw_yaw_err_16} << 8;
    wire signed [15:0] rel_yaw_16 = filter_yaw_units[23:8] - initial_yaw;
    wire signed [31:0] calc_out_yaw = 32'sd16384 + rel_yaw_16;

    // =========================================================================
    // MAIN CONTROL FINITE STATE MACHINE & SEPARATED UPDATES
    // =========================================================================
    always @(posedge clk) begin
        imu_data_ready_d <= imu_data_ready;

        if (rst) begin
            state_reg  <= ST_INIT_LOCK;
            timer_cnt  <= 0;
            sample_cnt <= 0;
            status_led <= 0;
            gyro_x_acc <= 0; gyro_y_acc <= 0; gyro_z_acc <= 0;
            gyro_x_bias <= 0; gyro_y_bias <= 0; gyro_z_bias <= 0;
        end else begin
            case (state_reg)
                ST_INIT_LOCK: begin
                    if (timer_cnt < 32'd250_000_000) timer_cnt <= timer_cnt + 1;
                    else begin timer_cnt <= 0; state_reg <= ST_GYRO_CALIB; end
                end

                ST_GYRO_CALIB: begin
                    if (imu_pulse) begin
                        gyro_x_acc <= gyro_x_acc + raw_gyro_x;
                        gyro_y_acc <= gyro_y_acc + raw_gyro_y;
                        gyro_z_acc <= gyro_z_acc + raw_gyro_z;
                        sample_cnt <= sample_cnt + 1;
                        if (sample_cnt == 11'd1023) begin
                            gyro_x_bias <= gyro_x_acc / 32'sd1024;
                            gyro_y_bias <= gyro_y_acc / 32'sd1024;
                            gyro_z_bias <= gyro_z_acc / 32'sd1024;
                            state_reg <= ST_READY;
                        end
                    end
                end

                ST_READY: begin
                    status_led <= 1'b1;
                    state_reg  <= ST_ACTIVE;
                end
                
                ST_ACTIVE: begin
                    // State kept alive. Updates are handled in dedicated blocks below.
                end
            endcase
        end
    end

    // --- PITCH DEDICATED UPDATE BLOCK ---
    always @(posedge clk) begin
        if (rst) begin
            filter_pitch_units <= 0;
            initial_pitch <= 0;
            out_tilt_angle <= 16'sd16384;
        end else if (state_reg == ST_GYRO_CALIB && sample_cnt == 11'd1023 && imu_pulse) begin
            filter_pitch_units <= {{16{accel_pitch_units[15]}}, accel_pitch_units} << 8;
            initial_pitch <= accel_pitch_units;
        end else if (state_reg == ST_ACTIVE && imu_pulse) begin
            filter_pitch_units <= filter_pitch_units + d_pitch_q8 + (pitch_err_q8 >>> 6);
            out_tilt_angle <= calc_out_pitch[15:0];
        end
    end

    // --- YAW DEDICATED UPDATE BLOCK ---
    always @(posedge clk) begin
        if (rst) begin
            filter_yaw_units <= 0;
            initial_yaw <= 0;
            out_pan_angle <= 16'sd16384;
        end else if (state_reg == ST_GYRO_CALIB && sample_cnt == 11'd1023 && imu_pulse) begin
            filter_yaw_units <= {{16{mag_yaw_units[15]}}, mag_yaw_units} << 8;
            initial_yaw <= mag_yaw_units;
        end else if (state_reg == ST_ACTIVE && imu_pulse) begin
            filter_yaw_units <= filter_yaw_units + d_yaw_q8 + (yaw_err_q8 >>> 6);
            out_pan_angle <= calc_out_yaw[15:0];
        end
    end

endmodule

// =========================================================================
// MODULE: UNROLLED COMBINATIONAL CORDIC ATAN2 (Vectoring Mode)
// =========================================================================
module cordic_atan2 (
    input  wire signed [15:0] y,
    input  wire signed [15:0] x,
    output wire signed [15:0] angle 
);
    wire signed [15:0] x0 = (x < 0) ? ((y < 0) ? -y : y)  : x;
    wire signed [15:0] y0 = (x < 0) ? ((y < 0) ? x  : -x) : y;
    wire signed [15:0] z0 = (x < 0) ? ((y < 0) ? -16'sd16384 : 16'sd16384) : 0;

    wire signed [15:0] x1, x2, x3, x4, x5, x6, x7, x8, x9, x10, x11, x12, x13;
    wire signed [15:0] y1, y2, y3, y4, y5, y6, y7, y8, y9, y10, y11, y12;
    wire signed [15:0] z1, z2, z3, z4, z5, z6, z7, z8, z9, z10, z11, z12, z13;

    assign x1 = (y0 >= 0) ? x0 + y0 : x0 - y0;
    assign y1 = (y0 >= 0) ? y0 - x0 : y0 + x0;
    assign z1 = (y0 >= 0) ? z0 + 16'sd8192 : z0 - 16'sd8192;

    assign x2 = (y1 >= 0) ? x1 + ($signed(y1) >>> 1) : x1 - ($signed(y1) >>> 1);
    assign y2 = (y1 >= 0) ? y1 - ($signed(x1) >>> 1) : y1 + ($signed(x1) >>> 1);
    assign z2 = (y1 >= 0) ? z1 + 16'sd4836  : z1 - 16'sd4836;

    assign x3 = (y2 >= 0) ? x2 + ($signed(y2) >>> 2) : x2 - ($signed(y2) >>> 2);
    assign y3 = (y2 >= 0) ? y2 - ($signed(x2) >>> 2) : y2 + ($signed(x2) >>> 2);
    assign z3 = (y2 >= 0) ? z2 + 16'sd2555  : z2 - 16'sd2555;

    assign x4 = (y3 >= 0) ? x3 + ($signed(y3) >>> 3) : x3 - ($signed(y3) >>> 3);
    assign y4 = (y3 >= 0) ? y3 - ($signed(x3) >>> 3) : y3 + ($signed(x3) >>> 3);
    assign z4 = (y3 >= 0) ? z3 + 16'sd1297  : z3 - 16'sd1297;

    assign x5 = (y4 >= 0) ? x4 + ($signed(y4) >>> 4) : x4 - ($signed(y4) >>> 4);
    assign y5 = (y4 >= 0) ? y4 - ($signed(x4) >>> 4) : y4 + ($signed(x4) >>> 4);
    assign z5 = (y4 >= 0) ? z4 + 16'sd651   : z4 - 16'sd651;

    assign x6 = (y5 >= 0) ? x5 + ($signed(y5) >>> 5) : x5 - ($signed(y5) >>> 5);
    assign y6 = (y5 >= 0) ? y5 - ($signed(x5) >>> 5) : y5 + ($signed(x5) >>> 5);
    assign z6 = (y5 >= 0) ? z5 + 16'sd326   : z5 - 16'sd326;

    assign x7 = (y6 >= 0) ? x6 + ($signed(y6) >>> 6) : x6 - ($signed(y6) >>> 6);
    assign y7 = (y6 >= 0) ? y6 - ($signed(x6) >>> 6) : y6 + ($signed(x6) >>> 6);
    assign z7 = (y6 >= 0) ? z6 + 16'sd163   : z6 - 16'sd163;

    assign x8 = (y7 >= 0) ? x7 + ($signed(y7) >>> 7) : x7 - ($signed(y7) >>> 7);
    assign y8 = (y7 >= 0) ? y7 - ($signed(x7) >>> 7) : y7 + ($signed(x7) >>> 7);
    assign z8 = (y7 >= 0) ? z7 + 16'sd81    : z7 - 16'sd81;

    assign x9 = (y8 >= 0) ? x8 + ($signed(y8) >>> 8) : x8 - ($signed(y8) >>> 8);
    assign y9 = (y8 >= 0) ? y8 - ($signed(x8) >>> 8) : y8 + ($signed(x8) >>> 8);
    assign z9 = (y8 >= 0) ? z8 + 16'sd41    : z8 - 16'sd41;

    assign x10 = (y9 >= 0) ? x9 + ($signed(y9) >>> 9) : x9 - ($signed(y9) >>> 9);
    assign y10 = (y9 >= 0) ? y9 - ($signed(x9) >>> 9) : y9 + ($signed(x9) >>> 9);
    assign z10 = (y9 >= 0) ? z9 + 16'sd20    : z9 - 16'sd20;

    assign x11 = (y10 >= 0) ? x10 + ($signed(y10) >>> 10) : x10 - ($signed(y10) >>> 10);
    assign y11 = (y10 >= 0) ? y10 - ($signed(x10) >>> 10) : y10 + ($signed(x10) >>> 10);
    assign z11 = (y10 >= 0) ? z10 + 16'sd10    : z10 - 16'sd10;

    assign x12 = (y11 >= 0) ? x11 + ($signed(y11) >>> 11) : x11 - ($signed(y11) >>> 11);
    assign y12 = (y11 >= 0) ? y11 - ($signed(x11) >>> 11) : y11 + ($signed(x11) >>> 11);
    assign z12 = (y11 >= 0) ? z11 + 16'sd5     : z11 - 16'sd5;

    assign x13 = (y12 >= 0) ? x12 + ($signed(y12) >>> 12) : x12 - ($signed(y12) >>> 12);
    wire signed [15:0] y12_next = (y12 >= 0) ? y12 - ($signed(x12) >>> 12) : y12 + ($signed(x12) >>> 12);
    assign z13 = (y12 >= 0) ? z12 + 16'sd3     : z12 - 16'sd3;

    assign angle = z13;

endmodule