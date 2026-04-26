module config_buffer (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        wr_en,
    input  wire [7:0]  wr_addr,
    input  wire [7:0]  wr_data,

    input  wire [7:0]  rd_addr,
    output reg  [7:0]  rd_data,

    output reg         cfg_valid_pulse,
    output reg         sys_enable,
    output reg         start_pulse,
    output reg         irq_clear_pulse,
    output reg  [31:0] threshold,
    output reg  [31:0] mpu_cfg0,
    output reg  [31:0] mpu_cfg1,
    output reg  [31:0] mpu_cfg2,
    output reg  [31:0] mpu_cfg3,
    input  wire        mpu_init_done,
    input  wire        mpu_error,
    input  wire [31:0] mpu_sample_count,
    input  wire [15:0] mpu_accel_x,
    input  wire [15:0] mpu_accel_y,
    input  wire [15:0] mpu_accel_z,
    input  wire [15:0] mpu_gyro_x,
    input  wire [15:0] mpu_gyro_y,
    input  wire [15:0] mpu_gyro_z,
    input  wire [31:0] distance_avg,
    input  wire        threshold_exceeded,
    input  wire        distance_calc_busy,
    input  wire        trigger_irq
);

    // 0x00..0x0F: phase-1 config space
    localparam [7:0] REG_CFG_LAST     = 8'h0F;
    // 0x10..0x11: phase-1 runtime threshold
    localparam [7:0] REG_THRESHOLD_L  = 8'h10;
    localparam [7:0] REG_THRESHOLD_H  = 8'h11;
    // 0x12: readback status
    localparam [7:0] REG_STATUS       = 8'h12;
    // 0x13: write 0x01 to clear the latched IRQ/threshold event
    localparam [7:0] REG_IRQ_CLEAR    = 8'h13;
    // 0xFF: commit/apply phase-1 and start phase-2
    localparam [7:0] REG_APPLY        = 8'hFF;

    localparam [3:0] CFG_IDX_PWR_MGMT_1   = 4'h0;
    localparam [3:0] CFG_IDX_SMPLRT_DIV   = 4'h1;
    localparam [3:0] CFG_IDX_CONFIG       = 4'h2;
    localparam [3:0] CFG_IDX_GYRO_CONFIG  = 4'h3;
    localparam [3:0] CFG_IDX_ACCEL_CONFIG = 4'h4;
    localparam [3:0] CFG_IDX_INT_ENABLE   = 4'h5;

    reg [7:0] cfg_value [0:15];
    reg       irq_latched;

    // Optional readback helper: target MPU6050 register mapped by each
    // config index (value is stored in cfg_value[index]).
    function [7:0] cfg_target_reg_addr;
        input [3:0] cfg_index;
        begin
            case (cfg_index)
                CFG_IDX_PWR_MGMT_1:   cfg_target_reg_addr = 8'h6B;
                CFG_IDX_SMPLRT_DIV:   cfg_target_reg_addr = 8'h19;
                CFG_IDX_CONFIG:       cfg_target_reg_addr = 8'h1A;
                CFG_IDX_GYRO_CONFIG:  cfg_target_reg_addr = 8'h1B;
                CFG_IDX_ACCEL_CONFIG: cfg_target_reg_addr = 8'h1C;
                CFG_IDX_INT_ENABLE:   cfg_target_reg_addr = 8'h38;
                default:              cfg_target_reg_addr = 8'h00;
            endcase
        end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cfg_valid_pulse <= 1'b0;
            sys_enable      <= 1'b0;
            start_pulse     <= 1'b0;
            irq_clear_pulse <= 1'b0;
            irq_latched     <= 1'b0;
            threshold       <= 32'd1000;
            // Packed config mirror used by the legacy interface; keep defaults aligned.
            mpu_cfg0        <= {1'b0, 8'h00, 8'h01, 2'b00, 2'b00, 3'b011, 8'd7};
            mpu_cfg1        <= 32'd0;
            mpu_cfg2        <= 32'd0;
            mpu_cfg3        <= 32'd0;

            cfg_value[4'h0] <= 8'd0;
            cfg_value[4'h1] <= 8'd0;
            cfg_value[4'h2] <= 8'd0;
            cfg_value[4'h3] <= 8'd0;
            cfg_value[4'h4] <= 8'd0;
            cfg_value[4'h5] <= 8'd0;
            cfg_value[4'h6] <= 8'd0;
            cfg_value[4'h7] <= 8'd0;
            cfg_value[4'h8] <= 8'd0;
            cfg_value[4'h9] <= 8'd0;
            cfg_value[4'hA] <= 8'd0;
            cfg_value[4'hB] <= 8'd0;
            cfg_value[4'hC] <= 8'd0;
            cfg_value[4'hD] <= 8'd0;
            cfg_value[4'hE] <= 8'd0;
            cfg_value[4'hF] <= 8'd0;
            cfg_value[CFG_IDX_PWR_MGMT_1]   <= 8'h00;
            cfg_value[CFG_IDX_SMPLRT_DIV]   <= 8'd7;
            cfg_value[CFG_IDX_CONFIG]       <= 8'h03;
            cfg_value[CFG_IDX_GYRO_CONFIG]  <= 8'h00;
            cfg_value[CFG_IDX_ACCEL_CONFIG] <= 8'h00;
            cfg_value[CFG_IDX_INT_ENABLE]   <= 8'h01;
        end else begin
            cfg_valid_pulse <= 1'b0;
            start_pulse     <= 1'b0;
            irq_clear_pulse <= 1'b0;
            threshold[31:16] <= 16'd0;
            mpu_cfg1        <= 32'd0;
            mpu_cfg2        <= 32'd0;
            mpu_cfg3        <= 32'd0;

            if (trigger_irq) begin
                irq_latched <= 1'b1;
            end

            if (wr_en) begin
                cfg_valid_pulse <= 1'b1;

                if (wr_addr <= REG_CFG_LAST) begin
                    cfg_value[wr_addr[3:0]] <= wr_data;
                end else begin
                    case (wr_addr)
                        REG_THRESHOLD_L: threshold[7:0]  <= wr_data;
                        REG_THRESHOLD_H: threshold[15:8] <= wr_data;
                        REG_IRQ_CLEAR: begin
                            if (wr_data[0]) begin
                                irq_latched     <= 1'b0;
                                irq_clear_pulse <= 1'b1;
                            end
                        end
                        REG_APPLY: begin
                            if (wr_data == 8'h01) begin
                                // 0xFF = 0x01 marks config complete and triggers phase-2.
                                sys_enable      <= 1'b1;
                                start_pulse     <= 1'b1;
                                irq_clear_pulse <= 1'b1;
                                irq_latched     <= 1'b0;
                            end
                        end
                        default: ;
                    endcase
                end
            end

            // Keep compatibility with current MPU6050 block interface.
            mpu_cfg0 <= {
                1'b0,
                cfg_value[CFG_IDX_PWR_MGMT_1],
                cfg_value[CFG_IDX_INT_ENABLE],
                cfg_value[CFG_IDX_GYRO_CONFIG][4:3],
                cfg_value[CFG_IDX_ACCEL_CONFIG][4:3],
                cfg_value[CFG_IDX_CONFIG][2:0],
                cfg_value[CFG_IDX_SMPLRT_DIV]
            };
        end
    end

    always @(*) begin
        if (rd_addr <= REG_CFG_LAST) begin
            rd_data = cfg_value[rd_addr[3:0]];
        end else begin
            case (rd_addr)
                REG_THRESHOLD_L: rd_data = threshold[7:0];
                REG_THRESHOLD_H: rd_data = threshold[15:8];
                REG_STATUS:      rd_data = {1'b0, irq_latched, distance_calc_busy, threshold_exceeded, trigger_irq, mpu_error, mpu_init_done, sys_enable};
                REG_IRQ_CLEAR:   rd_data = {7'd0, irq_latched};
                8'h20:           rd_data = mpu_sample_count[7:0];
                8'h21:           rd_data = mpu_sample_count[15:8];
                8'h22:           rd_data = mpu_sample_count[23:16];
                8'h23:           rd_data = mpu_sample_count[31:24];
                8'h24:           rd_data = mpu_accel_x[15:8];
                8'h25:           rd_data = mpu_accel_x[7:0];
                8'h26:           rd_data = mpu_accel_y[15:8];
                8'h27:           rd_data = mpu_accel_y[7:0];
                8'h28:           rd_data = mpu_accel_z[15:8];
                8'h29:           rd_data = mpu_accel_z[7:0];
                8'h2A:           rd_data = mpu_gyro_x[15:8];
                8'h2B:           rd_data = mpu_gyro_x[7:0];
                8'h2C:           rd_data = mpu_gyro_y[15:8];
                8'h2D:           rd_data = mpu_gyro_y[7:0];
                8'h2E:           rd_data = mpu_gyro_z[15:8];
                8'h2F:           rd_data = mpu_gyro_z[7:0];
                8'h30:           rd_data = distance_avg[7:0];
                8'h31:           rd_data = distance_avg[15:8];
                8'h32:           rd_data = distance_avg[23:16];
                8'h33:           rd_data = distance_avg[31:24];
                8'h80:           rd_data = cfg_target_reg_addr(4'h0);
                8'h81:           rd_data = cfg_target_reg_addr(4'h1);
                8'h82:           rd_data = cfg_target_reg_addr(4'h2);
                8'h83:           rd_data = cfg_target_reg_addr(4'h3);
                8'h84:           rd_data = cfg_target_reg_addr(4'h4);
                8'h85:           rd_data = cfg_target_reg_addr(4'h5);
                default:         rd_data = 8'd0;
            endcase
        end
    end

endmodule
