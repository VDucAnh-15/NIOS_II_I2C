module config_buffer #(
    parameter ADDR_WIDTH = 4
)(
    input  wire                   clk,
    input  wire                   rst_n,

    input  wire                   wr_en,
    input  wire [ADDR_WIDTH-1:0]   wr_addr,
    input  wire [31:0]            wr_data,

    input  wire [ADDR_WIDTH-1:0]   rd_addr,
    output reg  [31:0]            rd_data,

    output reg                    cfg_valid_pulse,
    output reg                    sys_enable,
    output reg                    start_pulse,
    output reg                    irq_clear_pulse,
    output reg  [31:0]            threshold,
    output reg  [31:0]            mpu_cfg0,
    output reg  [31:0]            mpu_cfg1,
    output reg  [31:0]            mpu_cfg2,
    output reg  [31:0]            mpu_cfg3
);

    localparam REG_CONTROL   = 4'h0;
    localparam REG_THRESHOLD = 4'h1;
    localparam REG_MPU_CFG0  = 4'h2;
    localparam REG_MPU_CFG1  = 4'h3;
    localparam REG_MPU_CFG2  = 4'h4;
    localparam REG_MPU_CFG3  = 4'h5;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cfg_valid_pulse <= 1'b0;
            sys_enable      <= 1'b0;
            start_pulse     <= 1'b0;
            irq_clear_pulse <= 1'b0;
            threshold       <= 32'd1000;
            mpu_cfg0        <= 32'd0;
            mpu_cfg1        <= 32'd0;
            mpu_cfg2        <= 32'd0;
            mpu_cfg3        <= 32'd0;
        end else begin
            cfg_valid_pulse <= 1'b0;
            start_pulse     <= 1'b0;
            irq_clear_pulse <= 1'b0;

            if (wr_en) begin
                cfg_valid_pulse <= 1'b1;
                case (wr_addr)
                    REG_CONTROL: begin
                        sys_enable      <= wr_data[0];
                        irq_clear_pulse <= wr_data[1];
                        start_pulse     <= wr_data[2];
                    end
                    REG_THRESHOLD: threshold <= wr_data;
                    REG_MPU_CFG0:  mpu_cfg0  <= wr_data;
                    REG_MPU_CFG1:  mpu_cfg1  <= wr_data;
                    REG_MPU_CFG2:  mpu_cfg2  <= wr_data;
                    REG_MPU_CFG3:  mpu_cfg3  <= wr_data;
                    default: ;
                endcase
            end
        end
    end

    always @(*) begin
        case (rd_addr)
            REG_CONTROL:   rd_data = {28'd0, start_pulse, irq_clear_pulse, 1'b0, sys_enable};
            REG_THRESHOLD: rd_data = threshold;
            REG_MPU_CFG0:  rd_data = mpu_cfg0;
            REG_MPU_CFG1:  rd_data = mpu_cfg1;
            REG_MPU_CFG2:  rd_data = mpu_cfg2;
            REG_MPU_CFG3:  rd_data = mpu_cfg3;
            default:       rd_data = 32'd0;
        endcase
    end

endmodule
