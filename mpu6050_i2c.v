module mpu6050_i2c(
    input  wire        clk_sys,
    input  wire        rst,
    input  wire        cfg_enable,
    input  wire        cfg_start,
    input  wire [31:0] cfg_mpu_cfg0,
    input  wire [31:0] cfg_mpu_cfg1,
    input  wire [31:0] cfg_mpu_cfg2,
    input  wire [31:0] cfg_mpu_cfg3,
    output wire [15:0] accel_x,
    output wire [15:0] accel_y,
    output wire [15:0] accel_z,
    output wire [15:0] gyro_x,
    output wire [15:0] gyro_y,
    output wire [15:0] gyro_z,
    output wire        data_valid,
    output wire        init_done,
    output wire [31:0] sample_count,
    output wire        trigger_irq,
    output wire        error,
    inout  wire        sda,
    inout  wire        scl
);
    parameter divider      = 500;       // 50MHz/100kHz (on-board wires usually stable hơn)
    parameter sample_delay = 500000;    // so chu ky cho giua 2 lan doc
    parameter startup_delay = 5000000;  // delay khoi dong cam bien ~100ms @50MHz
    parameter retry_delay   = 500000;   // delay retry sau loi ~10ms @50MHz
    parameter transaction_timeout = 5000000; // timeout moi transaction ~100ms @50MHz
    parameter read_error_reinit_threshold = 8; //1501 so lan loi doc lien tiep truoc khi re-init
    parameter frame_glitch_reinit_threshold = 8; // so khung glitch lien tiep truoc khi bo moc so sanh prev sample
    parameter [16:0] GLITCH_ACCEL_DELTA_THR = 17'd8192;
    parameter [16:0] GLITCH_GYRO_DELTA_THR  = 17'd12288;
    parameter [15:0] GYRO_THRESHOLD_DEFAULT  = 16'd500;
    parameter [7:0]   GYRO_BUF_SIZE          = 8'd16;

    // Tham so cau hinh MPU6050
    parameter [7:0] CFG_SMPLRT_DIV   = 8'd7;   // Fs = 1kHz/(1+CFG_SMPLRT_DIV) khi DLPF bat
    parameter [2:0] CFG_DLPF_CFG     = 3'd3;   // DLPF ~44Hz cho accel, ~42Hz cho gyro
    parameter [1:0] CFG_ACCEL_FS_SEL = 2'd0;   // 0:+/-2g, 1:+/-4g, 2:+/-8g, 3:+/-16g
    parameter [1:0] CFG_GYRO_FS_SEL  = 2'd0;   // 0:+/-250dps, 1:+/-500dps, 2:+/-1000dps, 3:+/-2000dps
    parameter [7:0] CFG_INT_ENABLE   = 8'h01;  // bit0=DATA_RDY_EN

    parameter REG_SMPLRT_DIV   = 8'h19;
    parameter REG_CONFIG       = 8'h1A;
    parameter REG_GYRO_CONFIG  = 8'h1B;
    parameter REG_ACCEL_CONFIG = 8'h1C;
    parameter REG_ACCEL_XOUT_H = 8'h3B;
    parameter REG_INT_ENABLE   = 8'h38;
    parameter REG_PWR_MGMT_1   = 8'h6B;

    parameter IDLE        = 3'd0;
    parameter CFG_LOAD    = 3'd1;
    parameter CFG_REQ     = 3'd2;
    parameter CFG_WAIT    = 3'd3;
    parameter WAIT_SAMPLE = 3'd4;
    parameter READ_REQ    = 3'd5;
    parameter READ_WAIT   = 3'd6;
    parameter ERROR_ST    = 3'd7;

    parameter [2:0] CFG_STEP_PWR_MGMT_1   = 3'd0;
    parameter [2:0] CFG_STEP_SMPLRT_DIV   = 3'd1;
    parameter [2:0] CFG_STEP_CONFIG       = 3'd2;
    parameter [2:0] CFG_STEP_GYRO_CONFIG  = 3'd3;
    parameter [2:0] CFG_STEP_ACCEL_CONFIG = 3'd4;
    parameter [2:0] CFG_STEP_INT_ENABLE   = 3'd5;

    reg [2:0]  state;
    reg [2:0]  cfg_step;
    reg [31:0] cnt_delay;
    reg [31:0] trans_timer;
    reg        startup_done;
    reg        run_armed;
    reg [3:0]  read_error_streak;
    reg [2:0]  frame_glitch_streak;
    reg        have_prev_sample;
    reg [7:0]  cfg_pwr_mgmt_1_r;
    reg [7:0]  cfg_smplrt_div_r;
    reg [2:0]  cfg_dlpf_cfg_r;
    reg [1:0]  cfg_accel_fs_sel_r;
    reg [1:0]  cfg_gyro_fs_sel_r;
    reg [7:0]  cfg_int_enable_r;
    reg [31:0] sample_delay_r;
    reg [16:0] glitch_accel_delta_thr_r;
    reg [16:0] glitch_gyro_delta_thr_r;

    reg        r_w;
    reg [7:0]  reg_addr;
    reg [7:0]  data_wr;
    reg        startfr;
    reg        stopfr;

    // Doc 14 bytes: Accel(6) + Temp(2) + Gyro(6)
    wire [111:0] data_rd;
    wire        writebytedone;
    wire        readbytedone;
    wire        done;
    wire        ack_error;

    // Raw words from current 14-byte burst: Accel(6) + Temp(2) + Gyro(6)
    wire [15:0] rd_accel_x = data_rd[111:96];
    wire [15:0] rd_accel_y = data_rd[95:80];
    wire [15:0] rd_accel_z = data_rd[79:64];
    wire [15:0] rd_gyro_x  = data_rd[47:32];
    wire [15:0] rd_gyro_y  = data_rd[31:16];
    wire [15:0] rd_gyro_z  = data_rd[15:0];

    wire sat_ax = (rd_accel_x == 16'h7fff) || (rd_accel_x == 16'h8000);
    wire sat_ay = (rd_accel_y == 16'h7fff) || (rd_accel_y == 16'h8000);
    wire sat_az = (rd_accel_z == 16'h7fff) || (rd_accel_z == 16'h8000);
    wire sat_gx = (rd_gyro_x  == 16'h7fff) || (rd_gyro_x  == 16'h8000);
    wire sat_gy = (rd_gyro_y  == 16'h7fff) || (rd_gyro_y  == 16'h8000);
    wire sat_gz = (rd_gyro_z  == 16'h7fff) || (rd_gyro_z  == 16'h8000);
    wire [3:0] sat_word_count = sat_ax + sat_ay + sat_az + sat_gx + sat_gy + sat_gz;

    wire [15:0] abs_ax = rd_accel_x[15] ? (~rd_accel_x + 1'b1) : rd_accel_x;
    wire [15:0] abs_ay = rd_accel_y[15] ? (~rd_accel_y + 1'b1) : rd_accel_y;
    wire [15:0] abs_az = rd_accel_z[15] ? (~rd_accel_z + 1'b1) : rd_accel_z;
    wire [15:0] abs_gx = rd_gyro_x[15]  ? (~rd_gyro_x  + 1'b1) : rd_gyro_x;
    wire [15:0] abs_gy = rd_gyro_y[15]  ? (~rd_gyro_y  + 1'b1) : rd_gyro_y;
    wire [15:0] abs_gz = rd_gyro_z[15]  ? (~rd_gyro_z  + 1'b1) : rd_gyro_z;
    wire [15:0] gyro_sample_sum = abs_gx + abs_gy + abs_gz;
    wire [15:0] gyro_buf_old = gyro_buf[gyro_wr_idx];
    wire [31:0] gyro_sum_next = (gyro_buf_count == GYRO_BUF_SIZE)
                              ? (gyro_sum_r - gyro_buf_old + gyro_sample_sum)
                              : (gyro_sum_r + gyro_sample_sum);
    wire [15:0] gyro_avg_next = (gyro_buf_count == 0)
                              ? 16'd0
                              : (gyro_sum_next / (gyro_buf_count == GYRO_BUF_SIZE ? GYRO_BUF_SIZE : (gyro_buf_count + 1'b1)));

    // Magnitudes near full-scale across many channels are very unlikely in normal motion.
    wire large_ax = (abs_ax >= 16'h7000);
    wire large_ay = (abs_ay >= 16'h7000);
    wire large_az = (abs_az >= 16'h7000);
    wire large_gx = (abs_gx >= 16'h7000);
    wire large_gy = (abs_gy >= 16'h7000);
    wire large_gz = (abs_gz >= 16'h7000);
    wire [3:0] large_word_count = large_ax + large_ay + large_az + large_gx + large_gy + large_gz;

    // Corrupted I2C frame heuristic: require stronger evidence to avoid false positives.
    function [16:0] abs_diff_16;
        input [15:0] a;
        input [15:0] b;
        reg   signed [16:0] d;
        begin
            d = $signed({a[15], a}) - $signed({b[15], b});
            if (d < 0)
                abs_diff_16 = $unsigned(-d);
            else
                abs_diff_16 = $unsigned(d);
        end
    endfunction

    wire [16:0] d_ax = abs_diff_16(rd_accel_x, accel_x_r);
    wire [16:0] d_ay = abs_diff_16(rd_accel_y, accel_y_r);
    wire [16:0] d_az = abs_diff_16(rd_accel_z, accel_z_r);
    wire [16:0] d_gx = abs_diff_16(rd_gyro_x,  gyro_x_r);
    wire [16:0] d_gy = abs_diff_16(rd_gyro_y,  gyro_y_r);
    wire [16:0] d_gz = abs_diff_16(rd_gyro_z,  gyro_z_r);

    wire jump_ax = (d_ax >= glitch_accel_delta_thr_r);
    wire jump_ay = (d_ay >= glitch_accel_delta_thr_r);
    wire jump_az = (d_az >= glitch_accel_delta_thr_r);
    wire jump_gx = (d_gx >= glitch_gyro_delta_thr_r);
    wire jump_gy = (d_gy >= glitch_gyro_delta_thr_r);
    wire jump_gz = (d_gz >= glitch_gyro_delta_thr_r);
    wire [3:0] jump_word_count = jump_ax + jump_ay + jump_az + jump_gx + jump_gy + jump_gz;

    wire frame_glitch_level = (sat_word_count >= 4'd3) || (large_word_count >= 4'd5);
    wire frame_glitch_jump  = have_prev_sample && (jump_word_count >= 4'd4);
    wire frame_glitch = frame_glitch_level || frame_glitch_jump;

    reg [15:0] accel_x_r;
    reg [15:0] accel_y_r;
    reg [15:0] accel_z_r;
    reg [15:0] gyro_x_r;
    reg [15:0] gyro_y_r;
    reg [15:0] gyro_z_r;
    reg        data_valid_r;
    reg        init_done_r;
    reg [31:0] sample_count_r;
    reg        error_r;
    reg        trigger_irq_r;
    reg [15:0] gyro_buf [0:15];
    reg [7:0]  gyro_wr_idx;
    reg [7:0]  gyro_buf_count;
    reg [15:0] gyro_threshold_r;
    reg [31:0] gyro_sum_r;
    reg [15:0] gyro_avg_r;
    integer    i;

    i2c_master #(
        .divider      (divider),
        .MPU6050_ADDR (7'h68),
        .READ_BYTES   (14)       // Accel(6) + Temp(2) + Gyro(6)
    ) i2c_inst (
        .clk_sys      (clk_sys),
        .rst          (rst),
        .reg_addr     (reg_addr),
        .data_wr      (data_wr),
        .r_w          (r_w),
        .startfr      (startfr),
        .stopfr       (stopfr),
        .sda          (sda),
        .scl          (scl),
        .data_rd      (data_rd),
        .writebytedone(writebytedone),
        .readbytedone (readbytedone),
        .ack_error    (ack_error),
        .done         (done)
    );

    assign accel_x    = accel_x_r;
    assign accel_y    = accel_y_r;
    assign accel_z    = accel_z_r;
    assign gyro_x     = gyro_x_r;
    assign gyro_y     = gyro_y_r;
    assign gyro_z     = gyro_z_r;
    assign data_valid  = data_valid_r;
    assign init_done   = init_done_r;
    assign sample_count = sample_count_r;
    assign trigger_irq = trigger_irq_r;
    assign error       = error_r;

    always @(posedge clk_sys or negedge rst) begin
        if (!rst) begin
            state        <= IDLE;
            cfg_step     <= CFG_STEP_PWR_MGMT_1;
            cnt_delay    <= 32'd0;
            trans_timer  <= 32'd0;
            startup_done <= 1'b0;
            run_armed    <= 1'b0;
            read_error_streak <= 4'd0;
            frame_glitch_streak <= 3'd0;
            have_prev_sample <= 1'b0;
            cfg_pwr_mgmt_1_r <= 8'h00;
            cfg_smplrt_div_r <= CFG_SMPLRT_DIV;
            cfg_dlpf_cfg_r <= CFG_DLPF_CFG;
            cfg_accel_fs_sel_r <= CFG_ACCEL_FS_SEL;
            cfg_gyro_fs_sel_r <= CFG_GYRO_FS_SEL;
            cfg_int_enable_r <= CFG_INT_ENABLE;
            sample_delay_r <= sample_delay;
            glitch_accel_delta_thr_r <= GLITCH_ACCEL_DELTA_THR;
            glitch_gyro_delta_thr_r <= GLITCH_GYRO_DELTA_THR;
            gyro_threshold_r <= GYRO_THRESHOLD_DEFAULT;
            gyro_wr_idx <= 8'd0;
            gyro_buf_count <= 8'd0;
            gyro_sum_r <= 32'd0;
            gyro_avg_r <= 16'd0;
            trigger_irq_r <= 1'b0;
            r_w          <= 1'b0;
            reg_addr     <= 8'h00;
            data_wr      <= 8'h00;
            startfr      <= 1'b0;
            stopfr       <= 1'b0;
            accel_x_r    <= 16'd0;
            accel_y_r    <= 16'd0;
            accel_z_r    <= 16'd0;
            gyro_x_r     <= 16'd0;
            gyro_y_r     <= 16'd0;
            gyro_z_r     <= 16'd0;
            data_valid_r <= 1'b0;
            init_done_r  <= 1'b0;
            sample_count_r <= 32'd0;
            error_r      <= 1'b0;
        end else begin
            startfr      <= 1'b0;
            stopfr       <= 1'b0;
            data_valid_r <= 1'b0;

            if (!cfg_enable) begin
                state                <= IDLE;
                cfg_step             <= CFG_STEP_PWR_MGMT_1;
                cnt_delay            <= 32'd0;
                trans_timer          <= 32'd0;
                startup_done         <= 1'b0;
                run_armed            <= 1'b0;
                read_error_streak    <= 4'd0;
                frame_glitch_streak  <= 3'd0;
                have_prev_sample     <= 1'b0;
                r_w                  <= 1'b0;
                reg_addr             <= 8'h00;
                data_wr              <= 8'h00;
                init_done_r          <= 1'b0;
                error_r              <= 1'b0;
                trigger_irq_r        <= 1'b0;
            end else if (cfg_start) begin
                cfg_pwr_mgmt_1_r      <= cfg_mpu_cfg0[30:23];
                cfg_smplrt_div_r        <= cfg_mpu_cfg0[7:0];
                cfg_dlpf_cfg_r          <= cfg_mpu_cfg0[10:8];
                cfg_accel_fs_sel_r      <= cfg_mpu_cfg0[12:11];
                cfg_gyro_fs_sel_r       <= cfg_mpu_cfg0[14:13];
                cfg_int_enable_r        <= cfg_mpu_cfg0[22:15];
                sample_delay_r          <= (cfg_mpu_cfg1 != 32'd0) ? cfg_mpu_cfg1 : sample_delay;
                glitch_accel_delta_thr_r<= (cfg_mpu_cfg2[16:0] != 17'd0) ? cfg_mpu_cfg2[16:0] : GLITCH_ACCEL_DELTA_THR;
                glitch_gyro_delta_thr_r <= (cfg_mpu_cfg3[16:0] != 17'd0) ? cfg_mpu_cfg3[16:0] : GLITCH_GYRO_DELTA_THR;
                gyro_threshold_r        <= (cfg_mpu_cfg3[15:0] != 16'd0) ? cfg_mpu_cfg3[15:0] : GYRO_THRESHOLD_DEFAULT;
                gyro_wr_idx             <= 8'd0;
                gyro_buf_count          <= 8'd0;
                gyro_sum_r              <= 32'd0;
                gyro_avg_r              <= 16'd0;
                trigger_irq_r           <= 1'b0;
                state                <= IDLE;
                cfg_step             <= CFG_STEP_PWR_MGMT_1;
                cnt_delay            <= 32'd0;
                trans_timer          <= 32'd0;
                startup_done         <= 1'b0;
                run_armed            <= 1'b1;
                read_error_streak    <= 4'd0;
                frame_glitch_streak  <= 3'd0;
                have_prev_sample     <= 1'b0;
                r_w                  <= 1'b0;
                reg_addr             <= 8'h00;
                data_wr              <= 8'h00;
                init_done_r          <= 1'b0;
                error_r              <= 1'b0;
                sample_count_r       <= 32'd0;
            end else begin
                case (state)
                    IDLE: begin
                        trans_timer <= 32'd0;
                        if (!run_armed) begin
                            cnt_delay <= 32'd0;
                        end else if (!startup_done) begin
                            if (cnt_delay >= startup_delay - 1) begin
                                cnt_delay    <= 32'd0;
                                startup_done <= 1'b1;
                                cfg_step     <= CFG_STEP_PWR_MGMT_1;
                                error_r      <= 1'b0;
                                state        <= CFG_LOAD;
                            end else begin
                                cnt_delay <= cnt_delay + 1'b1;
                            end
                        end else begin
                            if (cnt_delay >= retry_delay - 1) begin
                                cnt_delay <= 32'd0;
                                cfg_step  <= CFG_STEP_PWR_MGMT_1;
                                error_r   <= 1'b0;
                                state     <= CFG_LOAD;
                            end else begin
                                cnt_delay <= cnt_delay + 1'b1;
                            end
                        end
                    end

                    CFG_LOAD: begin
                        r_w <= 1'b0;

                        case (cfg_step)
                            CFG_STEP_PWR_MGMT_1: begin
                                reg_addr <= REG_PWR_MGMT_1;
                                data_wr  <= cfg_pwr_mgmt_1_r;
                            end
                            CFG_STEP_SMPLRT_DIV: begin
                                reg_addr <= REG_SMPLRT_DIV;
                                data_wr  <= cfg_smplrt_div_r;
                            end
                            CFG_STEP_CONFIG: begin
                                reg_addr <= REG_CONFIG;
                                data_wr  <= {5'b00000, cfg_dlpf_cfg_r};
                            end
                            CFG_STEP_GYRO_CONFIG: begin
                                reg_addr <= REG_GYRO_CONFIG;
                                data_wr  <= {3'b000, cfg_gyro_fs_sel_r, 3'b000};
                            end
                            CFG_STEP_ACCEL_CONFIG: begin
                                reg_addr <= REG_ACCEL_CONFIG;
                                data_wr  <= {3'b000, cfg_accel_fs_sel_r, 3'b000};
                            end
                            default: begin
                                reg_addr <= REG_INT_ENABLE;
                                data_wr  <= cfg_int_enable_r;
                            end
                        endcase

                        state <= CFG_REQ;
                    end

                    CFG_REQ: begin
                        r_w        <= 1'b0;
                        stopfr     <= 1'b1;
                        startfr    <= 1'b1;
                        trans_timer<= 32'd0;
                        state      <= CFG_WAIT;
                    end

                    CFG_WAIT: begin
                        if (ack_error) begin
                            error_r     <= 1'b1;
                            init_done_r <= 1'b0;
                            cnt_delay   <= 32'd0;
                            state       <= ERROR_ST;
                        end else if (done) begin
                            trans_timer <= 32'd0;
                            if (cfg_step == CFG_STEP_INT_ENABLE) begin
                                init_done_r           <= 1'b1;
                                error_r               <= 1'b0;
                                read_error_streak     <= 4'd0;
                                frame_glitch_streak   <= 3'd0;
                                have_prev_sample      <= 1'b0;
                                cnt_delay             <= 32'd0;
                                state                 <= WAIT_SAMPLE;
                            end else begin
                                cfg_step <= cfg_step + 1'b1;
                                state    <= CFG_LOAD;
                            end
                        end else if (trans_timer >= transaction_timeout - 1) begin
                            error_r     <= 1'b1;
                            init_done_r <= 1'b0;
                            cnt_delay   <= 32'd0;
                            state       <= ERROR_ST;
                        end else begin
                            trans_timer <= trans_timer + 1'b1;
                        end
                    end

                    WAIT_SAMPLE: begin
                        if (cnt_delay >= sample_delay_r - 1) begin
                            cnt_delay <= 32'd0;
                            state     <= READ_REQ;
                        end else begin
                            cnt_delay <= cnt_delay + 1'b1;
                        end
                    end

                    READ_REQ: begin
                        reg_addr     <= REG_ACCEL_XOUT_H;
                        r_w          <= 1'b1;
                        stopfr       <= 1'b1;
                        startfr      <= 1'b1;
                        trans_timer  <= 32'd0;
                        state        <= READ_WAIT;
                    end

                    READ_WAIT: begin
                        if (ack_error) begin
                            error_r             <= 1'b1;
                            cnt_delay           <= 32'd0;
                            frame_glitch_streak <= 3'd0;
                            if (read_error_streak >= read_error_reinit_threshold - 1) begin
                                init_done_r        <= 1'b0;
                                read_error_streak  <= 4'd0;
                                state              <= ERROR_ST;
                            end else begin
                                read_error_streak <= read_error_streak + 1'b1;
                                state             <= WAIT_SAMPLE;
                            end
                        end else if (done) begin
                            trans_timer <= 32'd0;
                            error_r     <= 1'b0;
                            init_done_r <= 1'b1;
                            if (!frame_glitch) begin
                                read_error_streak   <= 4'd0;
                                frame_glitch_streak <= 3'd0;
                                accel_x_r           <= rd_accel_x;
                                accel_y_r           <= rd_accel_y;
                                accel_z_r           <= rd_accel_z;
                                gyro_x_r            <= rd_gyro_x;
                                gyro_y_r            <= rd_gyro_y;
                                gyro_z_r            <= rd_gyro_z;
                                data_valid_r        <= 1'b1;
                                sample_count_r      <= sample_count_r + 1'b1;
                                have_prev_sample    <= 1'b1;
                                gyro_sum_r          <= gyro_sum_next;
                                gyro_buf[gyro_wr_idx] <= gyro_sample_sum;
                                gyro_wr_idx         <= gyro_wr_idx + 1'b1;
                                if (gyro_buf_count < GYRO_BUF_SIZE)
                                    gyro_buf_count <= gyro_buf_count + 1'b1;
                                gyro_avg_r          <= gyro_avg_next;
                                trigger_irq_r       <= (gyro_avg_next >= gyro_threshold_r);
                                state               <= WAIT_SAMPLE;
                            end else begin
                                /*
                                 * Data plausibility glitches are treated as dropped samples.
                                 * Re-initializing the sensor here makes the runtime unstable
                                 * under short bursts of corrupted frames, while the I2C link
                                 * itself is still healthy. After enough consecutive bad frames
                                 * we only clear the previous-sample reference so jump-based
                                 * detection can recover on the next clean frame.
                                 */
                                read_error_streak <= 4'd0;
                                cnt_delay         <= 32'd0;
                                trigger_irq_r     <= 1'b0;
                                if (frame_glitch_streak >= frame_glitch_reinit_threshold - 1) begin
                                    frame_glitch_streak <= 3'd0;
                                    have_prev_sample    <= 1'b0;
                                end else begin
                                    frame_glitch_streak <= frame_glitch_streak + 1'b1;
                                end
                                state <= WAIT_SAMPLE;
                            end
                        end else if (trans_timer >= transaction_timeout - 1) begin
                            error_r             <= 1'b1;
                            cnt_delay           <= 32'd0;
                            frame_glitch_streak <= 3'd0;
                            if (read_error_streak >= read_error_reinit_threshold - 1) begin
                                init_done_r       <= 1'b0;
                                read_error_streak <= 4'd0;
                                state             <= ERROR_ST;
                            end else begin
                                read_error_streak <= read_error_streak + 1'b1;
                                state             <= WAIT_SAMPLE;
                            end
                        end else begin
                            trans_timer <= trans_timer + 1'b1;
                        end
                    end

                    ERROR_ST: begin
                        error_r <= 1'b1;
                        state   <= IDLE;
                    end

                    default: state <= IDLE;
                endcase
            end
        end
    end
endmodule
