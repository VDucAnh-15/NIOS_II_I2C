module i2c_slave (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        sda_in,
    input  wire        scl_in,
    output reg         sda_oe,
    output reg         cfg_wr_en,
    output reg  [7:0]  cfg_wr_addr,
    output reg  [7:0]  cfg_wr_data,
    output reg  [7:0]  cfg_rd_addr,
    input  wire [7:0]  cfg_rd_data
);

    parameter [6:0] SLAVE_ADDR = 7'h26;

    localparam ST_IDLE     = 4'd0;
    localparam ST_ADDR     = 4'd1;
    localparam ST_ACK      = 4'd2;
    localparam ST_REG      = 4'd3;
    localparam ST_WRITE    = 4'd4;
    localparam ST_READ_LOAD= 4'd5;
    localparam ST_READ     = 4'd6;
    localparam ST_READ_ACK = 4'd7;

    reg [3:0]  state;
    reg [3:0]  next_state_after_ack;
    reg [2:0]  bit_cnt;
    reg [7:0]  shift_reg;
    reg [7:0]  tx_shift;
    reg [7:0]  reg_addr_latched;
    reg        ack_phase;
    reg        ack_drive_low;
    reg [2:0]  scl_sync;
    reg [2:0]  sda_sync;
    reg        master_ack;
    reg        read_ack_sampled;

    wire sda_sample = sda_sync[2];
    wire scl_high   = scl_sync[2];
    wire scl_rise   = (scl_sync[2:1] == 2'b01);
    wire scl_fall   = (scl_sync[2:1] == 2'b10);
    wire sda_rise   = (sda_sync[2:1] == 2'b01);
    wire sda_fall   = (sda_sync[2:1] == 2'b10);
    wire start_detect = sda_fall && scl_high;
    wire stop_detect  = sda_rise && scl_high;
    wire [7:0] rx_byte_next = {shift_reg[6:0], sda_sample};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            scl_sync <= 3'b111;
            sda_sync <= 3'b111;
        end else begin
            scl_sync <= {scl_sync[1:0], scl_in};
            sda_sync <= {sda_sync[1:0], sda_in};
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state                  <= ST_IDLE;
            next_state_after_ack   <= ST_IDLE;
            bit_cnt                <= 3'd0;
            shift_reg              <= 8'd0;
            tx_shift               <= 8'd0;
            reg_addr_latched       <= 8'd0;
            ack_phase              <= 1'b0;
            ack_drive_low          <= 1'b0;
            master_ack             <= 1'b0;
            read_ack_sampled       <= 1'b0;
            sda_oe                 <= 1'b0;
            cfg_wr_en              <= 1'b0;
            cfg_wr_addr            <= 8'd0;
            cfg_wr_data            <= 8'd0;
            cfg_rd_addr            <= 8'd0;
        end else begin
            cfg_wr_en      <= 1'b0;

            if (start_detect) begin
                state                  <= ST_ADDR;
                bit_cnt                <= 3'd0;
                shift_reg              <= 8'd0;
                ack_phase              <= 1'b0;
                ack_drive_low          <= 1'b0;
                master_ack             <= 1'b0;
                read_ack_sampled       <= 1'b0;
                sda_oe                 <= 1'b0;
            end else if (stop_detect) begin
                state                  <= ST_IDLE;
                bit_cnt                <= 3'd0;
                shift_reg              <= 8'd0;
                ack_phase              <= 1'b0;
                ack_drive_low          <= 1'b0;
                master_ack             <= 1'b0;
                read_ack_sampled       <= 1'b0;
                sda_oe                 <= 1'b0;
            end else begin
                case (state)
                    ST_IDLE: begin
                        sda_oe <= 1'b0;
                    end

                    ST_ADDR: begin
                        if (scl_rise) begin
                            shift_reg <= rx_byte_next;
                            if (bit_cnt == 3'd7) begin
                                if (rx_byte_next[7:1] == SLAVE_ADDR) begin
                                    ack_drive_low <= 1'b1;
                                    if (rx_byte_next[0] == 1'b0) begin
                                        // Write phase: [ADDR+W][REG_INDEX][DATA...]
                                        next_state_after_ack <= ST_REG;
                                    end else begin
                                        // Read phase: [ADDR+R][DATA...] from current reg_addr_latched.
                                        cfg_rd_addr          <= reg_addr_latched;
                                        next_state_after_ack <= ST_READ_LOAD;
                                    end
                                end else begin
                                    ack_drive_low        <= 1'b0;
                                    next_state_after_ack <= ST_IDLE;
                                end
                                ack_phase              <= 1'b0;
                                state                  <= ST_ACK;
                                bit_cnt                <= 3'd0;
                            end else begin
                                bit_cnt <= bit_cnt + 3'd1;
                            end
                        end
                    end

                    ST_ACK: begin
                        if (!ack_phase) begin
                            if (scl_fall) begin
                                sda_oe    <= ack_drive_low;
                                ack_phase <= 1'b1;
                            end
                        end else if (scl_fall) begin
                            sda_oe    <= 1'b0;
                            ack_phase <= 1'b0;

                            if (ack_drive_low) begin
                                state <= next_state_after_ack;
                            end else begin
                                state <= ST_IDLE;
                            end
                        end
                    end

                    ST_REG: begin
                        if (scl_rise) begin
                            shift_reg <= rx_byte_next;
                            if (bit_cnt == 3'd7) begin
                                reg_addr_latched       <= rx_byte_next;
                                cfg_rd_addr            <= rx_byte_next;
                                next_state_after_ack   <= ST_WRITE;
                                ack_drive_low          <= 1'b1;
                                ack_phase              <= 1'b0;
                                state                  <= ST_ACK;
                                bit_cnt                <= 3'd0;
                            end else begin
                                bit_cnt <= bit_cnt + 3'd1;
                            end
                        end
                    end

                    ST_WRITE: begin
                        if (scl_rise) begin
                            shift_reg <= rx_byte_next;
                            if (bit_cnt == 3'd7) begin
                                cfg_wr_en             <= 1'b1;
                                cfg_wr_addr           <= reg_addr_latched;
                                cfg_wr_data           <= rx_byte_next;
                                reg_addr_latched      <= reg_addr_latched + 8'd1;
                                cfg_rd_addr           <= reg_addr_latched + 8'd1;
                                next_state_after_ack  <= ST_WRITE;
                                ack_drive_low         <= 1'b1;
                                ack_phase             <= 1'b0;
                                state                 <= ST_ACK;
                                bit_cnt               <= 3'd0;
                            end else begin
                                bit_cnt <= bit_cnt + 3'd1;
                            end
                        end
                    end

                    ST_READ_LOAD: begin
                        // Latch read data for current register and drive MSB first.
                        tx_shift         <= cfg_rd_data;
                        bit_cnt          <= 3'd0;
                        master_ack       <= 1'b0;
                        read_ack_sampled <= 1'b0;
                        sda_oe           <= ~cfg_rd_data[7];
                        state            <= ST_READ;
                    end

                    ST_READ: begin
                        if (scl_rise) begin
                            if (bit_cnt == 3'd7) begin
                                state            <= ST_READ_ACK;
                                ack_phase        <= 1'b0;
                                read_ack_sampled <= 1'b0;
                                bit_cnt          <= 3'd0;
                            end else begin
                                bit_cnt <= bit_cnt + 3'd1;
                            end
                        end else if (scl_fall) begin
                            tx_shift <= {tx_shift[6:0], 1'b0};
                            sda_oe   <= ~tx_shift[6];
                        end
                    end

                    ST_READ_ACK: begin
                        if (!ack_phase) begin
                            if (scl_fall) begin
                                sda_oe    <= 1'b0; // release SDA for master's ACK/NACK bit
                                ack_phase <= 1'b1;
                            end
                        end else if (!read_ack_sampled) begin
                            if (scl_rise) begin
                                master_ack       <= (sda_sample == 1'b0);
                                read_ack_sampled <= 1'b1;
                            end
                        end else if (scl_fall) begin
                            ack_phase        <= 1'b0;
                            read_ack_sampled <= 1'b0;

                            if (master_ack) begin
                                reg_addr_latched <= reg_addr_latched + 8'd1;
                                cfg_rd_addr      <= reg_addr_latched + 8'd1;
                                state            <= ST_READ_LOAD;
                            end else begin
                                sda_oe <= 1'b0;
                                state  <= ST_IDLE;
                            end
                        end
                    end

                    default: begin
                        state  <= ST_IDLE;
                        sda_oe <= 1'b0;
                    end
                endcase
            end
        end
    end

endmodule
