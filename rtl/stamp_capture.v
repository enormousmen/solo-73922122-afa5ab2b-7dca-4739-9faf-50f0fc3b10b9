// =============================================================================
// stamp_capture.v
// 双工位冲压台相邻触发采集器（单时钟、同步复位、可综合 Verilog-2001）
//
// 功能：
//   - 每时钟拍写入一个 16 位样本到环形缓冲（深度 RAM_DEPTH，2 的幂）。
//   - 复位后须先攒满 PRE_LEN(256) 个样本（armed），之后才接受本轮触发。
//   - 每轮两个工位各允许触发一次（trig0_i/trig1_i），允许相邻拍各触发一次；
//     同一拍两个触发同时到达时同时入队，工位 0 为队首（先交付工位 0）。
//   - 每段 = 触发前 PRE_LEN(256) 点 + 从触发拍起 POST_LEN(256) 点，共 512 点。
//   - 段按触发顺序经 valid/ready 握手送出，段首/段尾各拍分别置位 sof/eof，
//     工位号 m_station_o 与样本逐拍对齐。
//   - 读端停收（m_ready_i=0）时保持 valid、样本、工位与 sof/eof 不变（反压）。
//   - 同步复位清空全部未交付波形：描述符 FIFO、待交付计数、读 FSM 与输出
//     寄存器；环形 RAM 为无复位存储原语，其残留内容随后被新样本顺序覆盖，
//     任何合法路径都不会读出复位前数据（见 README.md「复位语义」）。
//
// 触发交接（关键修复）：
//   描述符 FIFO 用「双槽位 + 队首指针」实现：入队写槽、队首退役（hd 翻转）、
//   队首剩余长度递减三者作用于不同槽位或不同周期，同一 always 块内互不覆盖。
//   旧实现为 q0/q1 移位队列，入队逻辑与读 FSM 同拍分别写 q0/q1；当「新触发
//   被接受」与「队首段最后一点预取（deq）」同拍时，FSM 的清队列赋值覆盖入队
//   赋值，新段描述符被静默丢弃——工位 1 已触发却永远读不出（T0=512、
//   GAP=1534、STOP=1024 可复现：trig1 与 deq 同拍）。现实现中 deq 与入队可
//   同拍发生：新描述符写入空出槽位并成为新队首，读指针同拍重定向到新段段首，
//   段间零气泡。
//
// 读通路（单读指针 + 两级 valid/ready skid）：
//   描述符 FIFO 记录每段 {段首地址, 剩余长度, 工位}；
//   寻址 FSM（S_IDLE/S_RUN）在级1 可装载且下一点已写入时，把 rd_ptr 指向的
//   样本经异步 RAM 读入级1（pf_*），并在同拍推进 rd_ptr、递减 remain；
//   级2（o_*）按 valid/ready 从级1 取数并直接驱动握手口。
//   段首由 remain==SEG_LEN 识别（sof），段尾由 remain==1 识别（eof），
//   段尾同拍把 rd_ptr 重定向到下一段段首（下一段已在队尾，或本拍刚入队），
//   段间零气泡。读端停收 -> 级2 不取 -> 级1 填满 -> 寻址 FSM 冻结，
//   valid/样本/工位/段界全部保持不变。
//
// pend_seg_o：已接受但未交付完的段数。接受触发即 +1（两次触发都被接受后
//   报 2），一段的 eof 拍在输出口完成握手即 -1（读完后归零）。
//
// 无意外锁存器：所有时序逻辑在每拍给所有寄存器赋确定值；组合逻辑全分支。
// =============================================================================
`timescale 1ns/1ps

module stamp_capture #(
    parameter DATA_W    = 16,
    parameter PRE_LEN   = 256,
    parameter POST_LEN  = 256,
    parameter SEG_LEN   = PRE_LEN + POST_LEN,
    parameter RAM_DEPTH = 4096            // 环形样本缓冲，须为 2 的幂
) (
    input  wire              clk,
    input  wire              rst_n,

    input  wire [DATA_W-1:0] sample_i,
    input  wire              trig0_i,
    input  wire              trig1_i,

    output reg               m_valid_o,
    input  wire              m_ready_i,
    output reg  [DATA_W-1:0] m_data_o,
    output reg               m_sof_o,
    output reg               m_eof_o,
    output wire [1:0]        m_station_o,

    output wire              armed_o,
    output wire [1:0]        pend_seg_o
);

    localparam AW = 12; // $clog2(RAM_DEPTH)，RAM_DEPTH=4096
    localparam S_IDLE = 1'b0, S_RUN = 1'b1;

    // -------------------------------------------------------------------------
    // 环形样本 RAM：同步写、异步读
    // -------------------------------------------------------------------------
    reg [DATA_W-1:0] ram [0:RAM_DEPTH-1];
    reg [AW-1:0]     wr_ptr;
    reg [AW-1:0]     rd_ptr;
    wire [DATA_W-1:0] rd_data = ram[rd_ptr];

    reg [9:0]  fill_cnt;
    wire       armed = (fill_cnt == PRE_LEN[9:0]);

    // -------------------------------------------------------------------------
    // 段描述符 FIFO：双槽位 + 队首指针（退役不搬移数据）
    // 描述符 = {段首地址(AW), 剩余长度(10), 工位(1)}
    //   hd     ：队首槽位号，另一槽位为队尾
    //   q_used ：FIFO 内描述符数（0..2），用于满/空判断与入队槽位选择
    //   pend   ：已接受但未交付完的段数（输出 pend_seg_o）
    // -------------------------------------------------------------------------
    localparam Q_W = AW + 10 + 1;
    reg [Q_W-1:0] qmem0, qmem1;
    reg           hd;
    reg [1:0]     q_used;
    reg [1:0]     pend;
    reg           arm0, arm1;

    // 寻址 FSM
    reg             r_state;
    // 级1：预取寄存器
    reg             pf_v;
    reg [DATA_W-1:0] pf_data;
    reg             pf_sof, pf_eof;
    reg [1:0]       pf_station;
    // 级2：输出寄存器
    reg             o_v;
    reg [DATA_W-1:0] o_data;
    reg             o_sof, o_eof;
    reg [1:0]       o_station;

    // 队首/队尾解包
    wire [Q_W-1:0] head_desc    = hd ? qmem1 : qmem0;
    wire [Q_W-1:0] tail_desc    = hd ? qmem0 : qmem1;
    wire [AW-1:0]  head_addr    = head_desc[Q_W-1:11];
    wire [9:0]     head_remain  = head_desc[10:1];
    wire           head_station = head_desc[0];
    wire [AW-1:0]  tail_addr    = tail_desc[Q_W-1:11];
    wire           head_v       = (q_used != 2'd0);

    // -------------------------------------------------------------------------
    // 触发接受与段描述符（armed 后、每工位每轮各一次、FIFO 未满才接受）
    // -------------------------------------------------------------------------
    wire           fire0 = armed && arm0 && trig0_i && (q_used < 2'd2);
    wire           fire1 = armed && arm1 && trig1_i && (q_used < 2'd2);
    wire [1:0]     enq_cnt = {1'b0, fire0} + {1'b0, fire1};
    wire [AW-1:0]  seg_start = wr_ptr - PRE_LEN[AW-1:0];
    wire [Q_W-1:0] desc0 = {seg_start, SEG_LEN[9:0], 1'b0};
    wire [Q_W-1:0] desc1 = {seg_start, SEG_LEN[9:0], 1'b1};
    // 单发入队槽位：空队列写队首槽（hd 不动）；否则写队尾槽
    wire           wr_slot = (q_used == 2'd0) ? hd : ~hd;

    // -------------------------------------------------------------------------
    // 经典两级 valid/ready skid：
    //   级2(o_*) 面向读端，级1(pf_*) 面向 RAM 寻址 FSM。
    //   o_ready：级2 能否再收一个。仅当读端本拍可接收(m_ready)且级2 空闲或
    //            本拍握手腾出时才为真——读端停收时级2 不从级1 拉数，反压逐级
    //            上传，级1 填满后 pf_push=0，寻址 FSM 冻结、所有输出保持。
    // -------------------------------------------------------------------------
    wire o_ack     = o_v && m_ready_i;
    wire o_ready   = m_ready_i && (!o_v || o_ack);
    wire pf_ack    = pf_v && o_ready;       // 级1 内容本拍进入级2
    wire pf_ready  = !pf_v || pf_ack;
    // rd_ptr 当前指向的点是否已写入（追上写指针即不可读）
    wire run_avail = head_v && (rd_ptr != wr_ptr);
    wire pf_push   = (r_state == S_RUN) && pf_ready && run_avail;
    // 队首段最后一点本拍预取 -> 描述符退役（deq）
    wire deq       = pf_push && (head_remain == 10'd1);

    // 段尾同拍的下一段重定向：下一段已在队尾（q_used==2），或本拍刚被接受
    // （deq 与入队同拍：新描述符即新队首，其段首地址 = seg_start）
    wire           nx_v     = (q_used == 2'd2) || fire0 || fire1;
    wire [AW-1:0]  nx_addr  = (q_used == 2'd2) ? tail_addr : seg_start;
    wire           nx_avail = (nx_addr != wr_ptr);
    // IDLE 进入条件：有待读段且其段首点已写入
    wire           idle_go  = head_v && (head_addr != wr_ptr);
    // 一段在输出口完成交付（eof 拍握手成功）
    wire           seg_done = o_ack && o_eof;

    // -------------------------------------------------------------------------
    // RAM 写
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        ram[wr_ptr] <= sample_i;
    end

    // -------------------------------------------------------------------------
    // 主时序逻辑
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            wr_ptr    <= {AW{1'b0}};
            fill_cnt  <= 10'd0;
            qmem0     <= {Q_W{1'b0}};
            qmem1     <= {Q_W{1'b0}};
            hd        <= 1'b0;
            q_used    <= 2'd0;
            pend      <= 2'd0;
            arm0      <= 1'b1;
            arm1      <= 1'b1;
            r_state   <= S_IDLE;
            rd_ptr    <= {AW{1'b0}};
            pf_v      <= 1'b0;
            pf_data   <= {DATA_W{1'b0}};
            pf_sof    <= 1'b0;
            pf_eof    <= 1'b0;
            pf_station<= 2'd0;
            o_v       <= 1'b0;
            o_data    <= {DATA_W{1'b0}};
            o_sof     <= 1'b0;
            o_eof     <= 1'b0;
            o_station <= 2'd0;
        end else begin
            // -- 写侧 -------------------------------------------------------
            wr_ptr <= wr_ptr + 1'b1;
            if (fill_cnt < PRE_LEN[9:0])
                fill_cnt <= fill_cnt + 10'd1;

            // -- 触发锁存（每轮每工位各接受一次） ---------------------------
            if (fire0) arm0 <= 1'b0;
            if (fire1) arm1 <= 1'b0;

            // -- 描述符 FIFO ------------------------------------------------
            // (a) 队首剩余长度递减：仅作用队首槽、仅 RUN 预取拍；与入队写
            //     （空队列的队首槽 / 非空的队尾槽）永不落在同一槽位。
            if (pf_push && (head_remain != 10'd1)) begin
                if (hd) qmem1[10:1] <= head_remain - 10'd1;
                else    qmem0[10:1] <= head_remain - 10'd1;
            end
            // (b) 入队：同拍双触发时工位 0 入队首槽、工位 1 入队尾槽
            //     （先交付工位 0）；单发写入 wr_slot 选中的槽位。
            if (fire0 && fire1) begin
                if (hd) begin
                    qmem1 <= desc0;
                    qmem0 <= desc1;
                end else begin
                    qmem0 <= desc0;
                    qmem1 <= desc1;
                end
            end else if (fire0 || fire1) begin
                if (wr_slot) qmem1 <= (fire0 ? desc0 : desc1);
                else         qmem0 <= (fire0 ? desc0 : desc1);
            end
            // (c) 队首退役：仅翻转队首指针，不搬移描述符
            if (deq)
                hd <= ~hd;
            q_used <= q_used + enq_cnt - (deq ? 2'd1 : 2'd0);

            // -- 待交付段计数：接受触发 +，段交付完成 - ---------------------
            pend <= pend + enq_cnt - (seg_done ? 2'd1 : 2'd0);

            // -- 寻址 FSM + 读指针 ------------------------------------------
            case (r_state)
                S_IDLE: begin
                    if (idle_go) begin
                        rd_ptr  <= head_addr;   // 定向队首段段首
                        r_state <= S_RUN;
                    end
                end

                S_RUN: begin
                    if (pf_push) begin
                        if (head_remain == 10'd1) begin
                            // 段尾点：重定向到下一段段首（零气泡）或回 IDLE
                            if (nx_v && nx_avail) begin
                                rd_ptr <= nx_addr;
                            end else begin
                                rd_ptr  <= rd_ptr + 1'b1;
                                r_state <= S_IDLE;
                            end
                        end else begin
                            rd_ptr <= rd_ptr + 1'b1;
                        end
                    end
                    // pf_push=0（级1 满且读端停收）：冻结，全部保持
                end

                default: r_state <= S_IDLE;
            endcase

            // -- 级1：push 时装新点；被级2 取走且无新点时腾空 --------------
            if (pf_push) begin
                pf_v       <= 1'b1;
                pf_data    <= rd_data;
                pf_sof     <= (head_remain == SEG_LEN[9:0]);
                pf_eof     <= (head_remain == 10'd1);
                pf_station <= {1'b0, head_station};
            end else if (pf_ack) begin
                pf_v <= 1'b0;
            end

            // -- 级1 -> 级2：级2 准备好且级1 有效时搬运 ---------------------
            if (pf_ack) begin
                o_v       <= 1'b1;
                o_data    <= pf_data;
                o_sof     <= pf_sof;
                o_eof     <= pf_eof;
                o_station <= pf_station;
            end else if (o_ack) begin
                o_v <= 1'b0;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 输出
    // -------------------------------------------------------------------------
    always @(*) begin
        m_valid_o = o_v;
        m_data_o  = o_data;
        m_sof_o   = o_sof;
        m_eof_o   = o_eof;
    end

    assign m_station_o = o_station;
    assign armed_o     = armed;
    assign pend_seg_o  = pend;

endmodule
