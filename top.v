`timescale 1 ps / 1 ps

module top (
    input  wire clk_clk,
    input  wire reset_n_reset_n,
    inout  wire i2c_sda,
    inout  wire i2c_scl
);

    wire i2c_external_sda_in;
    wire i2c_external_scl_in;
    wire i2c_external_sda_oe;
    wire i2c_external_scl_oe;
    wire cfg_i2c_sda_bus;
    wire cfg_i2c_scl_bus;
    wire cfg_slave_sda_oe;

    wire        cfg_wr_en;
    wire [3:0]  cfg_wr_addr;
    wire [31:0] cfg_wr_data;
    wire [3:0]  cfg_rd_addr;
    wire [31:0] cfg_rd_data;
    wire        cfg_addr_valid;
    wire        cfg_read_req;
    wire        cfg_valid_pulse;
    wire        sys_enable;
    wire        start_pulse;
    wire        irq_clear_pulse;
    wire [31:0] threshold;
    wire [31:0] mpu_cfg0;
    wire [31:0] mpu_cfg1;
    wire [31:0] mpu_cfg2;
    wire [31:0] mpu_cfg3;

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

    // Internal open-drain style bus between the Nios2 I2C master and the
    // custom configuration slave. The external pins are reserved for the
    // MPU6050 transaction engine below.
    assign cfg_i2c_sda_bus = (i2c_external_sda_oe || cfg_slave_sda_oe) ? 1'b0 : 1'b1;
    assign cfg_i2c_scl_bus = i2c_external_scl_oe ? 1'b0 : 1'b1;

    assign i2c_external_sda_in = cfg_i2c_sda_bus;
    assign i2c_external_scl_in = cfg_i2c_scl_bus;

    i2c_slave u_i2c_slave (
        .clk           (clk_clk),
        .rst_n         (reset_n_reset_n),
        .sda_in        (cfg_i2c_sda_bus),
        .scl_in        (cfg_i2c_scl_bus),
        .sda_oe        (cfg_slave_sda_oe),
        .cfg_wr_en     (cfg_wr_en),
        .cfg_wr_addr   (cfg_wr_addr),
        .cfg_wr_data   (cfg_wr_data),
        .cfg_rd_addr   (cfg_rd_addr),
        .cfg_rd_data   (cfg_rd_data),
        .cfg_addr_valid(cfg_addr_valid),
        .cfg_read_req  (cfg_read_req)
    );

    config_buffer u_config_buffer (
        .clk            (clk_clk),
        .rst_n          (reset_n_reset_n),
        .wr_en          (cfg_wr_en),
        .wr_addr        (cfg_wr_addr),
        .wr_data        (cfg_wr_data),
        .rd_addr        (cfg_rd_addr),
        .rd_data        (cfg_rd_data),
        .cfg_valid_pulse(cfg_valid_pulse),
        .sys_enable     (sys_enable),
        .start_pulse    (start_pulse),
        .irq_clear_pulse(irq_clear_pulse),
        .threshold      (threshold),
        .mpu_cfg0       (mpu_cfg0),
        .mpu_cfg1       (mpu_cfg1),
        .mpu_cfg2       (mpu_cfg2),
        .mpu_cfg3       (mpu_cfg3)
    );

    mpu6050_i2c u_mpu6050_i2c (
        .clk_sys      (clk_clk),
        .rst          (reset_n_reset_n),
        .cfg_enable   (sys_enable),
        .cfg_start    (start_pulse),
        .cfg_mpu_cfg0 (mpu_cfg0),
        .cfg_mpu_cfg1 (mpu_cfg1),
        .cfg_mpu_cfg2 (mpu_cfg2),
        .cfg_mpu_cfg3 (mpu_cfg3),
        .accel_x      (mpu_accel_x),
        .accel_y      (mpu_accel_y),
        .accel_z      (mpu_accel_z),
        .gyro_x       (mpu_gyro_x),
        .gyro_y       (mpu_gyro_y),
        .gyro_z       (mpu_gyro_z),
        .data_valid   (mpu_data_valid),
        .init_done    (mpu_init_done),
        .sample_count(mpu_sample_count),
        .error        (mpu_error),
        .sda          (i2c_sda),
        .scl          (i2c_scl)
    );

    // The generated Platform Designer system currently exports only clock,
    // reset, and the external I2C conduit signals.
    example u0 (
        .clk_clk             (clk_clk),
        .i2c_external_sda_in (i2c_external_sda_in),
        .i2c_external_scl_in (i2c_external_scl_in),
        .i2c_external_sda_oe (i2c_external_sda_oe),
        .i2c_external_scl_oe (i2c_external_scl_oe),
        .reset_n_reset_n     (reset_n_reset_n)
    );

endmodule
