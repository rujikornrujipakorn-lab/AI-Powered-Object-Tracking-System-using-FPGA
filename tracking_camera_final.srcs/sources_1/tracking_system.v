`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 19.05.2026 14:22:11
// Design Name: 
// Module Name: tracking_system
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: Fixed Deadband Derivative Kick & Integral Amnesia
// 
//////////////////////////////////////////////////////////////////////////////////

module tracking_system (
    input wire clk,                  // System clock 50 MHz
    input wire rst,                  // Reset signal
    
    input wire valid_pkt_pulse,
    input wire [15:0] bb_center_x,
    input wire [15:0] bb_center_y,
    input wire [15:0] bb_width,
    input wire [15:0] bb_height,
    
    input wire [15:0] current_pan_deg, 
    input wire [15:0] current_tilt_deg,
    
    output reg [31:0] target_pulse_pan,
    output reg [31:0] target_pulse_tilt,
    output reg signed [15:0] target_pan_deg,
    output reg signed [15:0] target_tilt_deg,
    output reg signed [15:0] err_x,
    output reg signed [15:0] err_y,
    output reg signed [31:0] integral_err_x,
    output reg signed [31:0] integral_err_y
);

    // 1280x720 Screen Resolution Center
    localparam signed [15:0] CENTER_X = 16'sd640;
    localparam signed [15:0] CENTER_Y = 16'sd360;
    
    // =========================================================================
    // BASE PID Gain Tuning Block (Maximum responsiveness for distant targets)
    // =========================================================================
    
    // Pan Axis Base Gains
    localparam signed [31:0] BASE_PAN_KP = 32'sd41;
    localparam signed [31:0] BASE_PAN_KI = 32'sd2;
    localparam signed [31:0] BASE_PAN_KD = 32'sd60;

    // Tilt Axis Base Gains
    localparam signed [31:0] BASE_TILT_KP = 32'sd38;
    localparam signed [31:0] BASE_TILT_KI = 32'sd3;
    localparam signed [31:0] BASE_TILT_KD = 32'sd52;

    // Overall gain divider
    localparam signed [31:0] PID_SCALE = 32'sd1000;

    // =========================================================================
    // DYNAMIC GAIN SCALING LOGIC (Percentage-based Gain Scheduling)
    // =========================================================================
    reg signed [31:0] gain_scale_factor;
    
    always @(*) begin
        if (bb_width > 16'd450) begin
            gain_scale_factor = 32'sd102; // Very Close: ~40% Gain (102/256)
        end else if (bb_width > 16'd300) begin
            gain_scale_factor = 32'sd153; // Close: ~60% Gain (153/256)
        end else if (bb_width > 16'd150) begin
            gain_scale_factor = 32'sd204; // Medium Range: ~80% Gain (204/256)
        end else begin
            gain_scale_factor = 32'sd230; // Far Range: ~90% Gain (230/256)
        end
    end

    wire signed [31:0] dyn_pan_kp = (BASE_PAN_KP * gain_scale_factor) >>> 8;
    wire signed [31:0] dyn_pan_ki = (BASE_PAN_KI * gain_scale_factor) >>> 8;
    wire signed [31:0] dyn_pan_kd = (BASE_PAN_KD * gain_scale_factor) >>> 8;

    wire signed [31:0] dyn_tilt_kp = (BASE_TILT_KP * gain_scale_factor) >>> 8;
    wire signed [31:0] dyn_tilt_ki = (BASE_TILT_KI * gain_scale_factor) >>> 8;
    wire signed [31:0] dyn_tilt_kd = (BASE_TILT_KD * gain_scale_factor) >>> 8;

    // =========================================================================
    // Registers for PID & Timeout System
    // =========================================================================
    
    // PID Memory (Previous states)
    reg signed [15:0] prev_err_x = 16'sd0;
    reg signed [15:0] prev_err_y = 16'sd0;

    // Timer for 10-second timeout (50MHz * 10s = 500,000,000 clock cycles)
    reg [29:0] timeout_counter = 0;
    localparam [29:0] TIMEOUT_10SEC = 30'd500_000_000;

    // Check for missing target
    wire is_target_lost = (bb_width == 0 && bb_height == 0 && bb_center_x == 0 && bb_center_y == 0);
    
    // Out-of-bounds filter
    wire is_frame_corrupted = (bb_center_x > 16'd1280 || bb_center_y > 16'd720);

    // =========================================================================
    // Intermediate Calculation Registers
    // =========================================================================
    reg signed [15:0] real_err_x, real_err_y;
    reg signed [15:0] diff_x, diff_y;
    reg signed [31:0] next_integral_x, next_integral_y;
    reg signed [31:0] pid_out_x, pid_out_y;
    reg signed [15:0] deg_adj_x, deg_adj_y;
    reg signed [15:0] next_pan, next_tilt;

    // =========================================================================
    // Main Calculation Logic (Sequential)
    // =========================================================================
    always @(posedge clk) begin
        if (rst) begin
            target_pan_deg    <= 16'sd45;
            target_tilt_deg   <= 16'sd90;
            prev_err_x        <= 16'sd0;
            prev_err_y        <= 16'sd0;
            integral_err_x    <= 32'sd0;
            integral_err_y    <= 32'sd0;
            timeout_counter   <= 0;
            err_x             <= 16'sd0;
            err_y             <= 16'sd0;
        end else begin
            
            // --- 1. Timeout Counter Management ---
            if (valid_pkt_pulse && !is_target_lost && !is_frame_corrupted) begin
                timeout_counter <= 0;
            end else begin
                if (timeout_counter < TIMEOUT_10SEC) begin
                    timeout_counter <= timeout_counter + 1;
                end
            end

            // --- 2. Decision and Drive Calculation ---
            if (timeout_counter >= TIMEOUT_10SEC) begin
                target_pan_deg  <= 16'sd45;
                target_tilt_deg <= 16'sd90;
                
                integral_err_x  <= 32'sd0;
                integral_err_y  <= 32'sd0;
                prev_err_x      <= 16'sd0;
                prev_err_y      <= 16'sd0;
                err_x           <= 16'sd0;
                err_y           <= 16'sd0;
                
            end else if (valid_pkt_pulse) begin
                
                if (is_target_lost || is_frame_corrupted) begin
                    target_pan_deg  <= current_pan_deg;
                    target_tilt_deg <= current_tilt_deg;
                    
                    integral_err_x  <= 32'sd0; 
                    integral_err_y  <= 32'sd0;
                end else begin
                    // 1. Calculate REAL Current Error (for Derivative logic)
                    real_err_x = CENTER_X - $signed(bb_center_x);
                    real_err_y = CENTER_Y - $signed(bb_center_y);
                    
                    // 1.5. Deadband protection & Integral FREEZE (The Fix) 
                    if (real_err_x > -16'sd10 && real_err_x < 16'sd10) begin
                        err_x = 16'sd0;
                        next_integral_x = integral_err_x; // FREEZE: Do not erase memory
                    end else begin
                        err_x = real_err_x;
                        next_integral_x = integral_err_x + real_err_x;
                    end
                    
                    if (real_err_y > -16'sd10 && real_err_y < 16'sd10) begin
                        err_y = 16'sd0;
                        next_integral_y = integral_err_y; // FREEZE
                    end else begin
                        err_y = real_err_y;
                        next_integral_y = integral_err_y + real_err_y;
                    end
                    
                    // 2. Calculate Error Difference (Derivative Term uses REAL error to avoid Kick)
                    diff_x = real_err_x - prev_err_x;
                    diff_y = real_err_y - prev_err_y;
                    
                    // 3. Accumulate Error (Integral Term with Standard Anti-Windup Clamping)
                    if (next_integral_x > 32'sd5000)  next_integral_x = 32'sd5000;
                    if (next_integral_x < -32'sd3000) next_integral_x = -32'sd3000;
                    integral_err_x <= next_integral_x; 
                    
                    if (next_integral_y > 32'sd3000)  next_integral_y = 32'sd3000;
                    if (next_integral_y < -32'sd4000) next_integral_y = -32'sd4000;
                    integral_err_y <= next_integral_y;
                    
                    // 4. PID Equation (Using dynamically scaled gains)
                    // Note: Uses deadband-filtered 'err_x' for P, but continuous 'next_integral_x' and 'diff_x'
                    pid_out_x = (err_x * dyn_pan_kp) + (next_integral_x * dyn_pan_ki) + (diff_x * dyn_pan_kd);
                    pid_out_y = (err_y * dyn_tilt_kp) + (next_integral_y * dyn_tilt_ki) + (diff_y * dyn_tilt_kd);
                    
                    deg_adj_x = pid_out_x / PID_SCALE;
                    deg_adj_y = pid_out_y / PID_SCALE;
                    
                    // 5. Update next target angles
                    next_pan  = $signed(current_pan_deg) + deg_adj_x;
                    next_tilt = $signed(current_tilt_deg) + deg_adj_y;
                    
                    // 6. Hardware Safety Clamp
                    target_pan_deg  <= (next_pan < 0) ? 16'sd0 : ((next_pan > 180) ? 16'sd180 : next_pan);
                    target_tilt_deg <= (next_tilt < 45) ? 16'sd45 : ((next_tilt > 135) ? 16'sd135 : next_tilt);
                    
                    // 7. Save REAL Current Error for next cycle's derivative calculation
                    prev_err_x <= real_err_x;
                    prev_err_y <= real_err_y;
                end
            end
        end
    end

    // =========================================================================
    // 13. Servo Pulse Mapping
    // =========================================================================
    localparam [31:0] YAW_PWM_MIN = 32'd25000;
    localparam [31:0] YAW_PWM_MAX = 32'd123200;
    localparam [31:0] YAW_PWM_RANGE = YAW_PWM_MAX - YAW_PWM_MIN;

    localparam [31:0] PITCH_PWM_MIN = 32'd51874;
    localparam [31:0] PITCH_PWM_MAX = 32'd104904;
    localparam [31:0] PITCH_PWM_RANGE = PITCH_PWM_MAX - PITCH_PWM_MIN;

    always @(*) begin
        target_pulse_pan  = YAW_PWM_MIN   + ((target_pan_deg * YAW_PWM_RANGE) / 180);
        target_pulse_tilt = PITCH_PWM_MIN + (((target_tilt_deg - 16'sd45) * PITCH_PWM_RANGE) / 90);
    end
endmodule