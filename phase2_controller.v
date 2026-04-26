module phase2_controller #(
    parameter [31:0] IRQ_PULSE_CYCLES = 32'd250000
) (
    input  wire clk,
    input  wire rst,
    input  wire sys_enable,
    input  wire mpu_init_done,
    input  wire mpu_error,
    input  wire gyro_buf_full,
    input  wire gyro_buf_empty,
    input  wire distance_calc_busy,
    input  wire distance_calc_done,
    input  wire threshold_exceeded,
    input  wire irq_clear_pulse,
    output reg  calc_start_pulse,
    output reg  trigger_irq
);

    localparam [2:0] ST_IDLE          = 3'd0;
    localparam [2:0] ST_CONFIG_SENSOR = 3'd1;
    localparam [2:0] ST_READ_LOOP     = 3'd2;
    localparam [2:0] ST_PROCESS       = 3'd3;
    localparam [2:0] ST_COMPARE       = 3'd4;
    localparam [2:0] ST_IRQ           = 3'd5;

    reg [2:0]  state;
    reg [31:0] irq_counter;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state            <= ST_IDLE;
            irq_counter      <= 32'd0;
            calc_start_pulse <= 1'b0;
            trigger_irq      <= 1'b0;
        end else begin
            calc_start_pulse <= 1'b0;

            case (state)
                ST_IDLE: begin
                    irq_counter <= 32'd0;
                    trigger_irq <= 1'b0;

                    if (sys_enable) begin
                        state <= ST_CONFIG_SENSOR;
                    end
                end

                ST_CONFIG_SENSOR: begin
                    irq_counter <= 32'd0;
                    trigger_irq <= 1'b0;

                    if (!sys_enable) begin
                        state <= ST_IDLE;
                    end else if (mpu_init_done && !mpu_error) begin
                        state <= ST_READ_LOOP;
                    end
                end

                ST_READ_LOOP: begin
                    irq_counter <= 32'd0;
                    trigger_irq <= 1'b0;

                    if (!sys_enable) begin
                        state <= ST_IDLE;
                    end else if (!mpu_init_done && !distance_calc_busy) begin
                        state <= ST_CONFIG_SENSOR;
                    end else if (gyro_buf_full && !gyro_buf_empty && !distance_calc_busy) begin
                        calc_start_pulse <= 1'b1;
                        state            <= ST_PROCESS;
                    end
                end

                ST_PROCESS: begin
                    if (!sys_enable) begin
                        irq_counter <= 32'd0;
                        trigger_irq <= 1'b0;
                        state       <= ST_IDLE;
                    end else if (!mpu_init_done && !distance_calc_busy) begin
                        irq_counter <= 32'd0;
                        trigger_irq <= 1'b0;
                        state       <= ST_CONFIG_SENSOR;
                    end else if (distance_calc_done) begin
                        state <= ST_COMPARE;
                    end
                end

                ST_COMPARE: begin
                    if (threshold_exceeded) begin
                        trigger_irq <= 1'b1;
                        irq_counter <= 32'd1;
                        state       <= ST_IRQ;
                    end else begin
                        irq_counter <= 32'd0;
                        trigger_irq <= 1'b0;
                        state       <= ST_READ_LOOP;
                    end
                end

                ST_IRQ: begin
                    if (!sys_enable) begin
                        irq_counter <= 32'd0;
                        trigger_irq <= 1'b0;
                        state       <= ST_IDLE;
                    end else if (irq_clear_pulse) begin
                        irq_counter <= 32'd0;
                        trigger_irq <= 1'b0;
                        state       <= ST_READ_LOOP;
                    end else if (irq_counter >= IRQ_PULSE_CYCLES) begin
                        irq_counter <= 32'd0;
                        trigger_irq <= 1'b0;
                        state       <= ST_READ_LOOP;
                    end else begin
                        irq_counter <= irq_counter + 1'b1;
                        trigger_irq <= 1'b1;
                    end
                end

                default: begin
                    state            <= ST_IDLE;
                    irq_counter      <= 32'd0;
                    calc_start_pulse <= 1'b0;
                    trigger_irq      <= 1'b0;
                end
            endcase
        end
    end

endmodule
