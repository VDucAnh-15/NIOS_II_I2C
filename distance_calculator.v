// =============================================================================
// Module: distance_calculator
// Description: Tinh nang luong thay doi gyro trung binh giua hai mau lien tiep
//              E = dX^2 + dY^2 + dZ^2 voi dX = X[n] - X[n-1]
//              So sanh E_avg voi threshold^2 de tranh dung sqrt trong FPGA
// =============================================================================
module distance_calculator #(
    parameter BUFFER_DEPTH = 256,
    parameter ADDR_WIDTH   = 8,
    parameter DEFAULT_THRESHOLD = 1000
)(
    input  wire        clk,
    input  wire        rst,

    input  wire        start_calc,
    output reg         busy,
    output reg         done,

    output reg         buf_rd_en,
    input  wire [15:0] gyro_x_data,
    input  wire [15:0] gyro_y_data,
    input  wire [15:0] gyro_z_data,
    input  wire        buf_empty,
    input  wire [ADDR_WIDTH:0] buf_count,
    input  wire [31:0] threshold,

    output reg [31:0]  distance_avg,
    output reg         threshold_exceeded
);

    localparam IDLE        = 3'd0;
    localparam READ_SAMPLE = 3'd1;
    localparam CALC_SUM    = 3'd2;
    localparam ACCUM       = 3'd3;
    localparam CALC_AVG    = 3'd4;
    localparam FINISH      = 3'd5;

    reg [2:0] state;
    reg [ADDR_WIDTH:0] sample_idx;
    reg [ADDR_WIDTH:0] total_samples;

    reg signed [15:0] latch_x, latch_y, latch_z;
    reg signed [15:0] prev_x, prev_y, prev_z;
    reg               have_prev_sample;

    reg [35:0] sum_sq;
    reg [47:0] energy_sum;
    reg [31:0] threshold_sq_latched;
    reg [35:0] avg_result;

    wire signed [16:0] delta_x = latch_x - prev_x;
    wire signed [16:0] delta_y = latch_y - prev_y;
    wire signed [16:0] delta_z = latch_z - prev_z;

    wire [16:0] abs_dx = delta_x[16] ? (~delta_x + 1'b1) : delta_x;
    wire [16:0] abs_dy = delta_y[16] ? (~delta_y + 1'b1) : delta_y;
    wire [16:0] abs_dz = delta_z[16] ? (~delta_z + 1'b1) : delta_z;
    wire [15:0] threshold_raw = threshold[15:0];

    wire [ADDR_WIDTH:0] effective_samples =
        (total_samples > 1) ? (total_samples - 1'b1) : {(ADDR_WIDTH+1){1'b0}};

    wire [33:0] x_sq_next = abs_dx * abs_dx;
    wire [33:0] y_sq_next = abs_dy * abs_dy;
    wire [33:0] z_sq_next = abs_dz * abs_dz;
    wire [35:0] sum_sq_next = x_sq_next + y_sq_next + z_sq_next;
    wire [35:0] avg_result_next =
        (effective_samples != 0) ? (energy_sum / effective_samples) : 36'd0;
    wire [31:0] distance_avg_next =
        (|avg_result_next[35:32]) ? 32'hFFFF_FFFF : avg_result_next[31:0];

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state              <= IDLE;
            sample_idx         <= {(ADDR_WIDTH+1){1'b0}};
            total_samples      <= {(ADDR_WIDTH+1){1'b0}};
            busy               <= 1'b0;
            done               <= 1'b0;
            buf_rd_en          <= 1'b0;
            latch_x            <= 16'd0;
            latch_y            <= 16'd0;
            latch_z            <= 16'd0;
            prev_x             <= 16'd0;
            prev_y             <= 16'd0;
            prev_z             <= 16'd0;
            have_prev_sample   <= 1'b0;
            sum_sq             <= 36'd0;
            energy_sum         <= 48'd0;
            distance_avg       <= 32'd0;
            threshold_exceeded <= 1'b0;
            threshold_sq_latched <= DEFAULT_THRESHOLD * DEFAULT_THRESHOLD;
            avg_result         <= 36'd0;
        end else begin
            buf_rd_en <= 1'b0;
            done      <= 1'b0;

            case (state)
                IDLE: begin
                    if (start_calc && !buf_empty) begin
                        busy             <= 1'b1;
                        sample_idx       <= {(ADDR_WIDTH+1){1'b0}};
                        total_samples    <= buf_count;
                        energy_sum       <= 48'd0;
                        avg_result       <= 36'd0;
                        prev_x           <= 16'd0;
                        prev_y           <= 16'd0;
                        prev_z           <= 16'd0;
                        have_prev_sample <= 1'b0;
                        threshold_sq_latched <= threshold_raw * threshold_raw;
                        state            <= READ_SAMPLE;
                    end
                end

                READ_SAMPLE: begin
                    if (!buf_empty) begin
                        latch_x   <= gyro_x_data;
                        latch_y   <= gyro_y_data;
                        latch_z   <= gyro_z_data;
                        buf_rd_en <= 1'b1;
                        state     <= CALC_SUM;
                    end else begin
                        state <= CALC_AVG;
                    end
                end

                CALC_SUM: begin
                    if (!have_prev_sample) begin
                        sum_sq <= 36'd0;
                    end else begin
                        sum_sq <= sum_sq_next;
                    end
                    state <= ACCUM;
                end

                ACCUM: begin
                    if (have_prev_sample) begin
                        energy_sum <= energy_sum + sum_sq;
                    end

                    prev_x <= latch_x;
                    prev_y <= latch_y;
                    prev_z <= latch_z;
                    have_prev_sample <= 1'b1;
                    sample_idx <= sample_idx + 1'b1;

                    if (sample_idx + 1'b1 >= total_samples) begin
                        state <= CALC_AVG;
                    end else begin
                        state <= READ_SAMPLE;
                    end
                end

                CALC_AVG: begin
                    avg_result         <= avg_result_next;
                    distance_avg       <= distance_avg_next;
                    threshold_exceeded <= (avg_result_next > {4'd0, threshold_sq_latched});
                    state              <= FINISH;
                end

                FINISH: begin
                    distance_avg <= (|avg_result[35:32]) ? 32'hFFFF_FFFF : avg_result[31:0];
                    busy         <= 1'b0;
                    done         <= 1'b1;
                    state        <= IDLE;
                end

                default: state <= IDLE;
            endcase
        end
    end

endmodule
