`timescale 1 ps / 1 ps

module top (
    input  wire clk_clk,
    input  wire reset_n_reset_n,
    inout  wire i2c_sda,
    inout  wire i2c_scl
);

    localparam [17:0] MPU_IRQ_STRETCH_CYCLES = 18'd4;

    wire i2c_external_sda_in;
    wire i2c_external_scl_in;
    wire i2c_external_sda_oe;
    wire i2c_external_scl_oe;

    wire [15:0] mpu_accel_x;
    wire [15:0] mpu_accel_y;
    wire [15:0] mpu_accel_z;
    wire [15:0] mpu_gyro_x;
    wire [15:0] mpu_gyro_y;
    wire [15:0] mpu_gyro_z;
    wire        mpu_data_valid;
    wire        mpu_init_done;
    wire [31:0] mpu_sample_count;
    wire        mpu_error;
    wire        mpu_trigger_irq;

    reg [17:0]  mpu_irq_hold_cnt;

    // Keep Qsys I2C core idle because bus ownership is moved to mpu6050_i2c below.
    assign i2c_external_sda_in = 1'b1;
    assign i2c_external_scl_in = 1'b1;

    assign mpu_trigger_irq = 1'b0;

    always @(posedge clk_clk or negedge reset_n_reset_n) begin
        if (!reset_n_reset_n) begin
            mpu_irq_hold_cnt <= 18'd0;
        end else if (mpu_data_valid) begin
            mpu_irq_hold_cnt <= MPU_IRQ_STRETCH_CYCLES;
        end else if (mpu_irq_hold_cnt != 18'd0) begin
            mpu_irq_hold_cnt <= mpu_irq_hold_cnt - 1'b1;
        end
    end

    mpu6050_i2c u_mpu6050_i2c (
        .clk_sys   (clk_clk),
        .rst       (reset_n_reset_n),
        .accel_x   (mpu_accel_x),
        .accel_y   (mpu_accel_y),
        .accel_z   (mpu_accel_z),
        .gyro_x    (mpu_gyro_x),
        .gyro_y    (mpu_gyro_y),
        .gyro_z    (mpu_gyro_z),
        .data_valid(mpu_data_valid),
        .init_done (mpu_init_done),
        .sample_count(mpu_sample_count),
        .error     (mpu_error),
        .sda       (i2c_sda),
        .scl       (i2c_scl)
    );

    example u0 (
        .clk_clk             (clk_clk),
        .i2c_external_sda_in (i2c_external_sda_in),
        .i2c_external_scl_in (i2c_external_scl_in),
        .i2c_external_sda_oe (i2c_external_sda_oe),
        .i2c_external_scl_oe (i2c_external_scl_oe),
        .mpu_accel_x         (mpu_accel_x),
        .mpu_accel_y         (mpu_accel_y),
        .mpu_accel_z         (mpu_accel_z),
        .mpu_gyro_x          (mpu_gyro_x),
        .mpu_gyro_y          (mpu_gyro_y),
        .mpu_gyro_z          (mpu_gyro_z),
        .mpu_data_valid      (mpu_data_valid),
        .mpu_init_done       (mpu_init_done),
        .mpu_sample_count    (mpu_sample_count),
        .mpu_error           (mpu_error),
        .mpu_trigger_irq     (mpu_trigger_irq),
        .reset_n_reset_n     (reset_n_reset_n)
    );

endmodule