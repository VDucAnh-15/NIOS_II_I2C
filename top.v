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

    assign i2c_external_sda_in = i2c_sda;
    assign i2c_external_scl_in = i2c_scl;

    assign i2c_sda = (i2c_external_sda_oe) ? 1'b0 : 1'bz;
    assign i2c_scl = (i2c_external_scl_oe) ? 1'b0 : 1'bz;

    example u0 (
        .clk_clk             (clk_clk),
        .i2c_external_sda_in (i2c_external_sda_in),
        .i2c_external_scl_in (i2c_external_scl_in),
        .i2c_external_sda_oe (i2c_external_sda_oe),
        .i2c_external_scl_oe (i2c_external_scl_oe),
        .reset_n_reset_n     (reset_n_reset_n)
    );

endmodule