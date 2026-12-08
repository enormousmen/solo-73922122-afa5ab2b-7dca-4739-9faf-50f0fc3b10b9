// =============================================================================
// tb_stamp_capture.v
// 双工位触发采集器仿真平台（Icarus Verilog，Verilog-2001）
//
// 时钟：10 kHz（周期 100 us；timescale 1ns/1ps -> 半周期 50000 ns）
// 夹具：每拍递增 16 位样本，复位后第 c 拍写入样本 value = c & 16'hFFFF
//
// plusarg 调参（网页/脚本共用）：
//   +T0=<n>      工位 0 触发拍（默认 512）
//   +GAP=<n>     工位 1 相对工位 0 的拍数（默认 1，即相邻拍触发）
//   +STOP=<n>    读端从首次触发拍起停收拍数（默认 1024，0 = 不停收）
//   +EARLY=<n>   非 0 时在第 100 拍（armed 前）注入触发，应被忽略
//   +RSTTEST=<n> 非 0 时在停收中段复位并校验复位清空 + 重新采集
//   +VCD=<path>  输出 VCD 波形
//   +LOG=<path>  逐拍 CSV 日志（供网页画波形与对照）
//   +BEATS=<path> 握手拍 CSV 日志（cycle,data,sof,eof,station,segment,index）
//
// 自检项：
//   1. armed 前触发被忽略（pend 不增加）；armed 后两段按触发顺序送出；
//   2. 每段 512 点，段内第 i 点 = (该段触发拍 - 256 + i) & 0xFFFF；
//   3. sof/eof 位置与工位标志正确；
//   4. 停收期间 valid/data/sof/eof 保持不变；
//   5. 恢复后读完两段拍数 <= 1040（104 ms @10 kHz）；
//   6. 共 1024 个握手拍；
//   7. pend_seg：两次触发被接受后报 2，读完后归零；
//   8. RSTTEST：复位清空待读/valid，重新攒满后触发、数据正确。
// =============================================================================
`timescale 1ns/1ps

module tb_stamp_capture;

    localparam CLK_HALF = 50000;    // 50 us -> 10 kHz
    localparam DATA_W   = 16;
    localparam PRE_LEN  = 256;
    localparam SEG_LEN  = 512;

    reg               clk;
    reg               rst_n;
    reg  [DATA_W-1:0] sample;
    reg               trig0, trig1;
    wire              m_valid;
    reg               m_ready;
    wire [DATA_W-1:0] m_data;
    wire              m_sof, m_eof;
    wire [1:0]        m_station;
    wire              armed;
    wire [1:0]        pend_seg;

    integer t0, gap, stop_len, early_en, rst_test;
    integer cycle, rcycle, t1, stop_end;
    integer resume_cycle, beats, seg_idx, cur_seg;
    integer last_beat_cycle, idle_wait;
    integer hold_viol, data_errs, expect_val;
    integer log_fd, beat_fd, i;
    integer fin_wait;
    integer exp_pend, exp_pend_max;
    reg [1023:0] log_path, beat_path, vcd_path;
    reg        log_en, beat_en, vcd_en;
    reg [DATA_W-1:0] hold_data;
    reg              hold_sof, hold_eof, hold_seen;
    integer reset_cycle, trig_after_rst;
    reg      post_rst;
    reg      early_fired;
    reg      pend2_seen, pend2_expected;
    reg      prev_armed, prev_done;

    // 时钟
    initial clk = 1'b0;
    always #CLK_HALF clk = ~clk;

    // DUT
    stamp_capture #(
        .DATA_W(16), .PRE_LEN(256), .POST_LEN(256), .RAM_DEPTH(4096)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .sample_i(sample), .trig0_i(trig0), .trig1_i(trig1),
        .m_valid_o(m_valid), .m_ready_i(m_ready),
        .m_data_o(m_data), .m_sof_o(m_sof), .m_eof_o(m_eof),
        .m_station_o(m_station),
        .armed_o(armed), .pend_seg_o(pend_seg)
    );

    // 参数
    initial begin
        if (!$value$plusargs("T0=%d", t0))          t0 = 512;
        if (!$value$plusargs("GAP=%d", gap))        gap = 1;
        if (!$value$plusargs("STOP=%d", stop_len))  stop_len = 1024;
        if (!$value$plusargs("EARLY=%d", early_en)) early_en = 0;
        if (!$value$plusargs("RSTTEST=%d", rst_test)) rst_test = 0;
        log_en  = $value$plusargs("LOG=%s", log_path);
        beat_en = $value$plusargs("BEATS=%s", beat_path);
        vcd_en  = $value$plusargs("VCD=%s", vcd_path);
        if (vcd_en) begin
            $dumpfile(vcd_path);
            $dumpvars(0, tb_stamp_capture);
        end

        t1             = t0 + gap;
        stop_end       = t0 + stop_len;
        reset_cycle    = t0 + 200;
        trig_after_rst = 400;          // 复位释放后第 400 拍重新触发（已 armed）
        // pend 可达 2 的条件：trig1 不晚于段 0 末拍交付（否则段 0 先读完，
        // pend 峰值为 1，属正确行为而非缺陷）
        if (rst_test)
            pend2_expected = 1'b1;     // 复位后两触发相邻（间隔 1 拍）
        else if (stop_len > 0)
            pend2_expected = (gap <= stop_len + SEG_LEN - 1);
        else
            pend2_expected = (gap <= SEG_LEN + 1);
        // 读段计时须扣除「段 0 读完后空等 trig1」的拍数（无数据可读，非吞吐问题）
        idle_wait = (gap > stop_len + SEG_LEN) ? gap - stop_len - SEG_LEN : 0;
    end

    // 主激励：negedge 驱动，随后 posedge 由 DUT 采样
    initial begin
        rst_n    = 1'b0;
        trig0    = 1'b0;
        trig1    = 1'b0;
        m_ready  = 1'b1;
        sample   = 16'd0;
        cycle    = 0;
        rcycle   = 0;
        post_rst = 1'b0;
        repeat (5) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;

        for (i = 0; i < 30000; i = i + 1) begin
            @(negedge clk);
            cycle  = cycle + 1;
            rcycle = post_rst ? rcycle + 1 : cycle;
            // 递增样本夹具：值始终跟随「本次上电/复位后」的拍号
            sample = rcycle[DATA_W-1:0];

            trig0 = 1'b0;
            trig1 = 1'b0;
            if (early_en && !post_rst && rcycle == 100)
                trig0 = 1'b1;                         // armed 前，应被忽略
            if (rst_test && post_rst) begin
                if (rcycle == trig_after_rst)     trig0 = 1'b1;
                if (rcycle == trig_after_rst + 1) trig1 = 1'b1;
            end else if (!rst_test || !post_rst) begin
                if (rcycle == t0) trig0 = 1'b1;
                if (rcycle == t1) trig1 = 1'b1;
            end

            if (rst_test) begin
                // 停收到复位拍；复位期间及之后保持 ready=1
                if (!post_rst && rcycle >= t0 && rcycle < reset_cycle)
                    m_ready = 1'b0;
                else
                    m_ready = 1'b1;
            end else if (stop_len > 0) begin
                m_ready = (rcycle >= t0 && rcycle < stop_end) ? 1'b0 : 1'b1;
            end

            @(posedge clk);
            #1;
        end

        $display("ERROR: simulation timeout at cycle %0d", cycle);
        $finish;
    end

    // RSTTEST：reset_cycle 拍 negedge 已驱动就绪，这里拉低复位 3 拍
    initial begin
        if (rst_test) begin
            @(posedge rst_n);
            forever begin
                @(negedge clk);
                if (cycle == reset_cycle) begin
                    rst_n = 1'b0;
                    repeat (3) @(posedge clk);
                    @(negedge clk);
                    rst_n    = 1'b1;
                    post_rst = 1'b1;
                    rcycle   = 0;        // 复位后拍号重新计
                end
            end
        end
    end

    // 检查与日志
    initial begin
        beats = 0; seg_idx = 0; cur_seg = 0;
        hold_viol = 0; data_errs = 0;
        resume_cycle = -1; hold_seen = 1'b0;
        early_fired = 1'b0;
        pend2_seen = 1'b0; fin_wait = 0;
        exp_pend = 0; exp_pend_max = 0;
        prev_armed = 1'b0; prev_done = 1'b0;

        if (log_en) begin
            log_fd = $fopen(log_path, "w");
            $fdisplay(log_fd,
                "cycle,sample,trig0,trig1,armed,pend,valid,ready,data,sof,eof,station");
        end
        if (beat_en) begin
            beat_fd = $fopen(beat_path, "w");
            $fdisplay(beat_fd, "cycle,data,sof,eof,station,segment,index");
        end

        forever begin
            @(posedge clk);
            #2;
            if (!rst_n) begin
                beats = 0; seg_idx = 0; cur_seg = 0;
                hold_seen = 1'b0;
                pend2_seen = 1'b0; fin_wait = 0;
                exp_pend = 0; exp_pend_max = 0;
                prev_armed = 1'b0; prev_done = 1'b0;
            end else begin
                // armed 前触发应被忽略
                if (early_en && rcycle == 100) early_fired = 1'b1;
                if (early_fired && rcycle > 100 && rcycle < t0 && pend_seg != 0)
                    data_errs = data_errs + 1;

                // pend_seg 逐拍模型：本拍接受的触发（armed 用上一拍值，与
                // DUT 采样对齐）即计入；上一拍的 eof 交付本拍扣减。
                exp_pend = exp_pend
                         + (prev_armed ? (trig0 + trig1) : 0)
                         - (prev_done ? 1 : 0);
                if (exp_pend > exp_pend_max) exp_pend_max = exp_pend;
                if (pend_seg !== exp_pend[1:0]) begin
                    $display("FAIL pend_seg mismatch at cycle %0d: dut=%0d expect=%0d",
                             cycle, pend_seg, exp_pend);
                    data_errs = data_errs + 1;
                end
                prev_armed = armed;
                prev_done  = m_valid && m_ready && m_eof;

                // pend_seg：两次触发被接受后应报 2
                if (pend_seg == 2'd2) pend2_seen = 1'b1;

                // 记录恢复拍
                if (resume_cycle < 0 && stop_len > 0 && !rst_test &&
                    rcycle >= stop_end && m_ready)
                    resume_cycle = rcycle;

                // 反压保持
                if (m_valid && !m_ready) begin
                    if (hold_seen) begin
                        if (m_data !== hold_data || m_sof !== hold_sof ||
                            m_eof !== hold_eof)
                            hold_viol = hold_viol + 1;
                    end
                    hold_data  = m_data;
                    hold_sof   = m_sof;
                    hold_eof   = m_eof;
                    hold_seen  = 1'b1;
                end else
                    hold_seen = 1'b0;

                // 握手拍
                if (m_valid && m_ready) begin
                    if (rst_test && post_rst) begin
                        // 复位后两段分别在 trig_after_rst 与 +1 拍触发
                        if (cur_seg == 0)
                            expect_val = (trig_after_rst - PRE_LEN + seg_idx) & 16'hFFFF;
                        else
                            expect_val = (trig_after_rst + 1 - PRE_LEN + seg_idx) & 16'hFFFF;
                    end else if (cur_seg == 0)
                        expect_val = (t0 - PRE_LEN + seg_idx) & 16'hFFFF;
                    else
                        expect_val = (t1 - PRE_LEN + seg_idx) & 16'hFFFF;

                    if (m_data !== expect_val[DATA_W-1:0])
                        data_errs = data_errs + 1;
                    // sof/eof 与段内位置一致即正确
                    if (m_sof && seg_idx != 0)            data_errs = data_errs + 1;
                    if (m_eof && seg_idx != SEG_LEN-1)    data_errs = data_errs + 1;
                    if (!m_sof && seg_idx == 0)           data_errs = data_errs + 1;
                    if (!m_eof && seg_idx == SEG_LEN-1)   data_errs = data_errs + 1;
                    if (m_station !== cur_seg[1:0])
                        data_errs = data_errs + 1;

                    if (beat_en)
                        $fdisplay(beat_fd, "%0d,%0d,%0d,%0d,%0d,%0d,%0d",
                                  cycle, m_data, m_sof, m_eof, m_station,
                                  cur_seg, seg_idx);

                    beats = beats + 1;
                    if (beats == 2 * SEG_LEN) last_beat_cycle = cycle;
                    seg_idx = seg_idx + 1;
                    if (seg_idx == SEG_LEN) begin
                        seg_idx = 0;
                        cur_seg = cur_seg + 1;
                    end
                end

                if (log_en)
                    $fdisplay(log_fd,
                        "%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d",
                        cycle, sample, trig0, trig1, armed, pend_seg,
                        m_valid, m_ready, m_data, m_sof, m_eof, m_station);
            end

            if ((!rst_test || post_rst) && beats == 2 * SEG_LEN) begin
                // 末拍握手后再等 3 拍：pend_seg 应已归零，随后汇总
                fin_wait = fin_wait + 1;
                if (fin_wait == 3) begin
                    if (pend_seg !== 2'd0) begin
                        $display("FAIL pend_seg not zero after readout: %0d",
                                 pend_seg);
                        data_errs = data_errs + 1;
                    end
                    if (pend2_expected && !pend2_seen) begin
                        $display("FAIL pend_seg never reported 2");
                        data_errs = data_errs + 1;
                    end
                    if (rst_test) report_rst; else report_normal;
                    $finish;
                end
            end
        end
    end

    // 复位生效拍检查清空
    initial begin
        if (rst_test) begin
            @(negedge rst_n);
            @(posedge clk);
            #2;
            if (pend_seg !== 2'd0 || m_valid !== 1'b0 || armed !== 1'b0) begin
                $display("FAIL reset-clear: pend=%0d valid=%0d armed=%0d",
                         pend_seg, m_valid, armed);
                data_errs = data_errs + 1;
            end
        end
    end

    task report_normal;
        integer readout_cycles;
        begin
            if (log_en)  $fclose(log_fd);
            if (beat_en) $fclose(beat_fd);
            // 扣除段 0 读完后空等 trig1 的拍数（idle_wait），只计读吞吐
            readout_cycles = ((stop_len > 0 && resume_cycle > 0)
                              ? last_beat_cycle - resume_cycle + 1
                              : last_beat_cycle - t0) - idle_wait;
            $display("==== SIM SUMMARY (normal) ====");
            $display("t0=%0d gap=%0d stop=%0d resume=%0d end=%0d",
                     t0, gap, stop_len, resume_cycle, last_beat_cycle);
            $display("beats=%0d (expect %0d)", beats, 2 * SEG_LEN);
            $display("hold_violations=%0d data_errors=%0d", hold_viol, data_errs);
            $display("pend_max=%0d (expect %0d)", exp_pend_max,
                     pend2_expected ? 2 : 1);
            $display("readout_cycles_after_resume=%0d (limit 1040)", readout_cycles);
            if (beats == 2 * SEG_LEN && hold_viol == 0 && data_errs == 0 &&
                readout_cycles <= 1040)
                $display("RESULT: PASS");
            else
                $display("RESULT: FAIL");
        end
    endtask

    task report_rst;
        begin
            if (log_en)  $fclose(log_fd);
            if (beat_en) $fclose(beat_fd);
            $display("==== SIM SUMMARY (reset test) ====");
            $display("post_reset_beats=%0d data_errors=%0d", beats, data_errs);
            if (beats == 2 * SEG_LEN && data_errs == 0)
                $display("RESULT: PASS");
            else
                $display("RESULT: FAIL");
        end
    endtask

endmodule
