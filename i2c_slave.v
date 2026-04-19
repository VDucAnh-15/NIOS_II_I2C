module i2c_slave (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        sda_in,
    input  wire        scl_in,
    output reg         sda_oe,
    output reg         cfg_wr_en,
    output wire [3:0]  cfg_wr_addr,
    output wire [31:0] cfg_wr_data,
    output wire [3:0]  cfg_rd_addr,
    input  wire [31:0] cfg_rd_data,
    output reg         cfg_addr_valid,
    output reg         cfg_read_req
);

    parameter [6:0] SLAVE_ADDR = 7'h26;

    localparam ST_IDLE     = 4'd0;
    localparam ST_ADDR     = 4'd1;
    localparam ST_ACK      = 4'd2;
    localparam ST_REG      = 4'd3;
    localparam ST_WRITE    = 4'd4;
    localparam ST_READ     = 4'd5;
    localparam ST_READ_ACK = 4'd6;

    reg [3:0]  state;
    reg [3:0]  next_state_after_ack;
    reg [2:0]  bit_cnt;
    reg [1:0]  byte_cnt;
    reg [7:0]  shift_reg;
    reg [7:0]  tx_shift;
    reg [31:0] write_data;
    reg [31:0] read_data_latched;
    reg [3:0]  reg_addr_latched;
    reg        ack_phase;
    reg        ack_drive_low;
    reg        start_read_after_ack;
    reg        commit_write_after_ack;
    reg        read_ack_sampled;
    reg        master_ack;
    reg [2:0]  scl_sync;
    reg [2:0]  sda_sync;

    wire sda_sample = sda_sync[2];
    wire scl_high   = scl_sync[2];
    wire scl_rise   = (scl_sync[2:1] == 2'b01);
    wire scl_fall   = (scl_sync[2:1] == 2'b10);
    wire sda_rise   = (sda_sync[2:1] == 2'b01);
    wire sda_fall   = (sda_sync[2:1] == 2'b10);
    wire start_detect = sda_fall && scl_high;
    wire stop_detect  = sda_rise && scl_high;
    wire [7:0] rx_byte_next = {shift_reg[6:0], sda_sample};

    assign cfg_wr_addr = reg_addr_latched;
    assign cfg_wr_data = write_data;
    assign cfg_rd_addr = reg_addr_latched;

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
            byte_cnt               <= 2'd0;
            shift_reg              <= 8'd0;
            tx_shift               <= 8'd0;
            write_data             <= 32'd0;
            read_data_latched      <= 32'd0;
            reg_addr_latched       <= 4'd0;
            ack_phase              <= 1'b0;
            ack_drive_low          <= 1'b0;
            start_read_after_ack   <= 1'b0;
            commit_write_after_ack <= 1'b0;
            read_ack_sampled       <= 1'b0;
            master_ack             <= 1'b0;
            sda_oe                 <= 1'b0;
            cfg_wr_en              <= 1'b0;
            cfg_addr_valid         <= 1'b0;
            cfg_read_req           <= 1'b0;
        end else begin
            cfg_wr_en      <= 1'b0;
            cfg_addr_valid <= 1'b0;
            cfg_read_req   <= 1'b0;

            if (start_detect) begin
                state                  <= ST_ADDR;
                bit_cnt                <= 3'd0;
                byte_cnt               <= 2'd0;
                shift_reg              <= 8'd0;
                ack_phase              <= 1'b0;
                ack_drive_low          <= 1'b0;
                start_read_after_ack   <= 1'b0;
                commit_write_after_ack <= 1'b0;
                read_ack_sampled       <= 1'b0;
                master_ack             <= 1'b0;
                sda_oe                 <= 1'b0;
            end else if (stop_detect) begin
                state                  <= ST_IDLE;
                bit_cnt                <= 3'd0;
                byte_cnt               <= 2'd0;
                shift_reg              <= 8'd0;
                ack_phase              <= 1'b0;
                ack_drive_low          <= 1'b0;
                start_read_after_ack   <= 1'b0;
                commit_write_after_ack <= 1'b0;
                read_ack_sampled       <= 1'b0;
                master_ack             <= 1'b0;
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
                                next_state_after_ack   <= rx_byte_next[0] ? ST_READ : ST_REG;
                                ack_drive_low          <= (rx_byte_next[7:1] == SLAVE_ADDR);
                                start_read_after_ack   <= (rx_byte_next[7:1] == SLAVE_ADDR) && rx_byte_next[0];
                                commit_write_after_ack <= 1'b0;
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
                                if (commit_write_after_ack) begin
                                    cfg_wr_en <= 1'b1;
                                end

                                if (start_read_after_ack) begin
                                    read_data_latched <= cfg_rd_data;
                                    byte_cnt          <= 2'd0;
                                    bit_cnt           <= 3'd0;
                                    tx_shift          <= {cfg_rd_data[30:24], 1'b0};
                                    sda_oe            <= ~cfg_rd_data[31];
                                    cfg_read_req      <= 1'b1;
                                    read_ack_sampled  <= 1'b0;
                                    master_ack        <= 1'b0;
                                    state             <= ST_READ;
                                end else begin
                                    state <= next_state_after_ack;
                                end
                            end else begin
                                state <= ST_IDLE;
                            end

                            start_read_after_ack   <= 1'b0;
                            commit_write_after_ack <= 1'b0;
                        end
                    end

                    ST_REG: begin
                        if (scl_rise) begin
                            shift_reg <= rx_byte_next;
                            if (bit_cnt == 3'd7) begin
                                reg_addr_latched       <= rx_byte_next[3:0];
                                cfg_addr_valid         <= 1'b1;
                                next_state_after_ack   <= ST_WRITE;
                                ack_drive_low          <= 1'b1;
                                start_read_after_ack   <= 1'b0;
                                commit_write_after_ack <= 1'b0;
                                ack_phase              <= 1'b0;
                                state                  <= ST_ACK;
                                bit_cnt                <= 3'd0;
                                byte_cnt               <= 2'd0;
                                write_data             <= 32'd0;
                            end else begin
                                bit_cnt <= bit_cnt + 3'd1;
                            end
                        end
                    end

                    ST_WRITE: begin
                        if (scl_rise) begin
                            shift_reg <= rx_byte_next;
                            if (bit_cnt == 3'd7) begin
                                write_data <= {write_data[23:0], rx_byte_next};
                                if (byte_cnt == 2'd3) begin
                                    next_state_after_ack   <= ST_IDLE;
                                    commit_write_after_ack <= 1'b1;
                                end else begin
                                    next_state_after_ack   <= ST_WRITE;
                                    commit_write_after_ack <= 1'b0;
                                    byte_cnt               <= byte_cnt + 2'd1;
                                end
                                ack_drive_low        <= 1'b1;
                                start_read_after_ack <= 1'b0;
                                ack_phase            <= 1'b0;
                                state                <= ST_ACK;
                                bit_cnt              <= 3'd0;
                            end else begin
                                bit_cnt <= bit_cnt + 3'd1;
                            end
                        end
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
                            sda_oe   <= ~tx_shift[7];
                            tx_shift <= {tx_shift[6:0], 1'b0};
                        end
                    end

                    ST_READ_ACK: begin
                        if (!ack_phase) begin
                            if (scl_fall) begin
                                sda_oe    <= 1'b0;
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

                            if (master_ack && (byte_cnt != 2'd3)) begin
                                byte_cnt <= byte_cnt + 2'd1;
                                case (byte_cnt)
                                    2'd0: begin
                                        tx_shift <= {read_data_latched[22:16], 1'b0};
                                        sda_oe   <= ~read_data_latched[23];
                                    end
                                    2'd1: begin
                                        tx_shift <= {read_data_latched[14:8], 1'b0};
                                        sda_oe   <= ~read_data_latched[15];
                                    end
                                    default: begin
                                        tx_shift <= {read_data_latched[6:0], 1'b0};
                                        sda_oe   <= ~read_data_latched[7];
                                    end
                                endcase
                                state <= ST_READ;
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
