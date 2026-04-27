`timescale 1 ps / 1 ps

module top (
    input  wire clk_clk,
    input  wire reset_n_reset_n,
    inout  wire i2c_sda,
    inout  wire i2c_scl,
    output wire trigger_irq,
    output wire ledr0
);

    localparam integer GYRO_WINDOW_SAMPLES = 32;
    localparam integer GYRO_WINDOW_ADDR_W  = 5;

    wire rst_proc;
    wire i2c_external_sda_in;
    wire i2c_external_scl_in;
    wire i2c_external_sda_oe;
    wire i2c_external_scl_oe;
    wire cfg_i2c_sda_bus;
    wire cfg_i2c_scl_bus;
    wire cfg_slave_sda_oe;

    wire        cfg_wr_en;
    wire [7:0]  cfg_wr_addr;
    wire [7:0]  cfg_wr_data;
    wire [7:0]  cfg_rd_addr;
    wire [7:0]  cfg_rd_data;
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
    wire        gyro_buf_rd_en;
    wire [15:0] gyro_buf_x;
    wire [15:0] gyro_buf_y;
    wire [15:0] gyro_buf_z;
    wire        gyro_buf_full;
    wire        gyro_buf_empty;
    wire [GYRO_WINDOW_ADDR_W:0]  gyro_buf_count;
    wire [31:0] distance_avg;
    wire        distance_calc_busy;
    wire        distance_calc_done;
    wire        threshold_exceeded;

    wire        calc_start_pulse;
    wire        trigger_irq_r;
    wire        threshold_irq_level;
    wire [7:0]  irq_export_bus;

    assign rst_proc   = ~reset_n_reset_n || !sys_enable || start_pulse;
    assign threshold_irq_level = threshold_exceeded;
    assign irq_export_bus = {6'b0, trigger_irq_r, threshold_irq_level};
    assign trigger_irq = trigger_irq_r;
    assign ledr0 = threshold_irq_level;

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
        .cfg_rd_data   (cfg_rd_data)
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
        .mpu_cfg3       (mpu_cfg3),
        .mpu_init_done  (mpu_init_done),
        .mpu_error      (mpu_error),
        .mpu_sample_count(mpu_sample_count),
        .mpu_accel_x    (mpu_accel_x),
        .mpu_accel_y    (mpu_accel_y),
        .mpu_accel_z    (mpu_accel_z),
        .mpu_gyro_x     (mpu_gyro_x),
        .mpu_gyro_y     (mpu_gyro_y),
        .mpu_gyro_z     (mpu_gyro_z),
        .distance_avg   (distance_avg),
        .threshold_exceeded(threshold_exceeded),
        .distance_calc_busy(distance_calc_busy),
        .trigger_irq    (trigger_irq_r)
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
        .trigger_irq  (),
        .error        (mpu_error),
        .sda          (i2c_sda),
        .scl          (i2c_scl)
    );

    buffer_gyro_x_y_z #(
        .BUFFER_DEPTH (GYRO_WINDOW_SAMPLES),
        .ADDR_WIDTH   (GYRO_WINDOW_ADDR_W)
    ) u_buffer_gyro_x_y_z (
        .clk        (clk_clk),
        .rst        (rst_proc),
        .gyro_x_in  (mpu_gyro_x),
        .gyro_y_in  (mpu_gyro_y),
        .gyro_z_in  (mpu_gyro_z),
        .wr_en      (mpu_data_valid),
        .rd_en      (gyro_buf_rd_en),
        .gyro_x_out (gyro_buf_x),
        .gyro_y_out (gyro_buf_y),
        .gyro_z_out (gyro_buf_z),
        .data_ready (),
        .full       (gyro_buf_full),
        .empty      (gyro_buf_empty),
        .count      (gyro_buf_count)
    );

    distance_calculator #(
        .BUFFER_DEPTH      (GYRO_WINDOW_SAMPLES),
        .ADDR_WIDTH        (GYRO_WINDOW_ADDR_W),
        .DEFAULT_THRESHOLD (1000)
    ) u_distance_calculator (
        .clk                (clk_clk),
        .rst                (rst_proc),
        .start_calc         (calc_start_pulse),
        .busy               (distance_calc_busy),
        .done               (distance_calc_done),
        .buf_rd_en          (gyro_buf_rd_en),
        .gyro_x_data        (gyro_buf_x),
        .gyro_y_data        (gyro_buf_y),
        .gyro_z_data        (gyro_buf_z),
        .buf_empty          (gyro_buf_empty),
        .buf_count          (gyro_buf_count),
        .threshold          (threshold),
        .distance_avg       (distance_avg),
        .threshold_exceeded (threshold_exceeded)
    );

    phase2_controller #(
        .IRQ_PULSE_CYCLES (32'd250000)
    ) u_phase2_controller (
        .clk                (clk_clk),
        .rst                (rst_proc),
        .sys_enable         (sys_enable),
        .mpu_init_done      (mpu_init_done),
        .mpu_error          (mpu_error),
        .gyro_buf_full      (gyro_buf_full),
        .gyro_buf_empty     (gyro_buf_empty),
        .distance_calc_busy (distance_calc_busy),
        .distance_calc_done (distance_calc_done),
        .threshold_exceeded (threshold_exceeded),
        .irq_clear_pulse    (irq_clear_pulse),
        .calc_start_pulse   (calc_start_pulse),
        .trigger_irq        (trigger_irq_r)
    );

    // The generated Platform Designer system currently exports only clock,
    // reset, and the external I2C conduit signals.
    example u0 (
        .clk_clk             (clk_clk),
        .reset_n_reset_n     (reset_n_reset_n),
        .i2c_external_sda_in (i2c_external_sda_in),
        .i2c_external_scl_in (i2c_external_scl_in),
        .i2c_external_sda_oe (i2c_external_sda_oe),
        .i2c_external_scl_oe (i2c_external_scl_oe),
        .irq_export          (irq_export_bus)
    );

endmodule
