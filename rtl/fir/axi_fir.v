`timescale 1ns/1ps
`default_nettype none

// -----------------------------------------------------------------------------
// AXI4 FIR 外设
// -----------------------------------------------------------------------------
// 本模块把 fir_81tap 运算核心封装为 32 bit AXI4 从设备。
//
// 支持能力：
//   - AXI 写地址、写数据、写响应、读地址、读数据五个通道。
//   - 支持单拍传输。
//   - 支持 INCR burst 传输。
//   - 一次只接收一个读事务或一个写事务，便于保证逻辑清晰和可验证。
//   - 写输入样本窗口时，每个 32 bit beat 的低 16 bit 作为一个输入样本。
//   - FIR 输出进入内部 FIFO，读输出样本窗口时可以用 burst 连续读出。
//
// 地址空间：
//   0x000 CTRL          bit0 enable，bit1 clear，bit2 irq_en
//   0x004 STATUS        bit0 out_valid，bit1 out_fifo_empty，bit2 out_fifo_full
//                       bit3 overflow，bit4 irq
//   0x008 DATA_IN       单拍写输入样本
//   0x00C DATA_OUT      读取最新 16 bit 输出样本，不弹出 FIFO
//   0x010 OUT_ACC_LOW   读取最新 40 bit 累加结果低 32 bit
//   0x014 OUT_ACC_HIGH  读取最新 40 bit 累加结果高 8 bit
//   0x018 SHIFT         输出算术右移位数
//   0x100..0x240        COEF[0]..COEF[80]
//   0x400..0x7FC        输入样本 burst 写窗口，每个 beat 推入一个样本
//   0x800..0xBFC        输出样本 burst 读窗口，每个 beat 弹出一个结果
//
// 说明：
//   - AXI burst 目前支持 FIXED 和 INCR，其他 burst 类型返回 SLVERR。
//   - 写样本时若 enable=0，写事务仍正常响应，但不会送入 FIR。
//   - 输出 FIFO 满时如果 FIR 继续产生结果，overflow 置位。
// -----------------------------------------------------------------------------
module axi_fir #(
    parameter integer ADDR_WIDTH = 32,
    parameter integer DATA_WIDTH = 32,
    parameter integer FIFO_DEPTH = 256
) (
    input  wire                         aclk,
    input  wire                         aresetn,

    input  wire [ADDR_WIDTH-1:0]        s_axi_awaddr,
    input  wire [7:0]                   s_axi_awlen,
    input  wire [2:0]                   s_axi_awsize,
    input  wire [1:0]                   s_axi_awburst,
    input  wire                         s_axi_awvalid,
    output reg                          s_axi_awready,

    input  wire [DATA_WIDTH-1:0]        s_axi_wdata,
    input  wire [(DATA_WIDTH/8)-1:0]    s_axi_wstrb,
    input  wire                         s_axi_wlast,
    input  wire                         s_axi_wvalid,
    output reg                          s_axi_wready,

    output reg [1:0]                    s_axi_bresp,
    output reg                          s_axi_bvalid,
    input  wire                         s_axi_bready,

    input  wire [ADDR_WIDTH-1:0]        s_axi_araddr,
    input  wire [7:0]                   s_axi_arlen,
    input  wire [2:0]                   s_axi_arsize,
    input  wire [1:0]                   s_axi_arburst,
    input  wire                         s_axi_arvalid,
    output reg                          s_axi_arready,

    output reg [DATA_WIDTH-1:0]         s_axi_rdata,
    output reg [1:0]                    s_axi_rresp,
    output reg                          s_axi_rlast,
    output reg                          s_axi_rvalid,
    input  wire                         s_axi_rready,

    output wire                         irq
);

    localparam [1:0] AXI_RESP_OKAY   = 2'b00;
    localparam [1:0] AXI_RESP_SLVERR = 2'b10;

    localparam [1:0] AXI_BURST_FIXED = 2'b00;
    localparam [1:0] AXI_BURST_INCR  = 2'b01;

    localparam [11:0] REG_CTRL         = 12'h000;
    localparam [11:0] REG_STATUS       = 12'h004;
    localparam [11:0] REG_DATA_IN      = 12'h008;
    localparam [11:0] REG_DATA_OUT     = 12'h00C;
    localparam [11:0] REG_OUT_ACC_LOW  = 12'h010;
    localparam [11:0] REG_OUT_ACC_HIGH = 12'h014;
    localparam [11:0] REG_SHIFT        = 12'h018;
    localparam [11:0] REG_COEF_BASE    = 12'h100;
    localparam [11:0] REG_COEF_LAST    = 12'h240;
    localparam [11:0] REG_IN_BASE      = 12'h400;
    localparam [11:0] REG_IN_LAST      = 12'h7FC;
    localparam [11:0] REG_OUT_BASE     = 12'h800;
    localparam [11:0] REG_OUT_LAST     = 12'hBFC;

    localparam integer FIFO_AW = 8;

    // 控制寄存器。
    reg enable_reg;
    reg irq_en_reg;
    reg overflow_reg;
    reg irq_reg;

    // FIR 配置和数据接口。
    reg                         fir_cfg_we;
    reg [6:0]                   fir_cfg_addr;
    reg signed [15:0]           fir_cfg_data;
    reg                         fir_cfg_shift_we;
    reg [5:0]                   fir_cfg_shift;
    reg                         fir_sample_valid;
    reg signed [15:0]           fir_sample_data;
    wire                        fir_sample_ready;
    wire                        fir_out_valid;
    wire signed [15:0]          fir_out_data;
    wire signed [39:0]          fir_out_acc;

    reg signed [15:0]           last_out_data;
    reg signed [39:0]           last_out_acc;
    reg signed [15:0]           coef_shadow [0:80];

    // 输出 FIFO，用于支持 AXI burst 连续读结果。
    reg signed [15:0] out_fifo [0:FIFO_DEPTH-1];
    reg [FIFO_AW-1:0] fifo_wr_ptr;
    reg [FIFO_AW-1:0] fifo_rd_ptr;
    reg [FIFO_AW:0]   fifo_count;

    wire fifo_empty = (fifo_count == 0);
    wire fifo_full  = (fifo_count == FIFO_DEPTH[FIFO_AW:0]);

    // AXI 写事务状态。
    reg                        wr_active;
    reg [ADDR_WIDTH-1:0]       wr_addr;
    reg [7:0]                  wr_beats_left;
    reg [1:0]                  wr_burst;
    reg [1:0]                  wr_resp_accum;

    // AXI 读事务状态。
    reg                        rd_active;
    reg [ADDR_WIDTH-1:0]       rd_addr;
    reg [ADDR_WIDTH-1:0]       rd_next_addr;
    reg [7:0]                  rd_beats_left;
    reg [1:0]                  rd_burst;
    reg [1:0]                  rd_resp_accum;

    reg [1:0]                  wr_beat_resp;
    reg [1:0]                  rd_beat_resp;
    reg [31:0]                 rd_beat_data;
    reg [6:0]                  wr_coef_index;

    wire write_addr_hs = s_axi_awvalid && s_axi_awready;
    wire write_data_hs = s_axi_wvalid && s_axi_wready;
    wire write_resp_hs = s_axi_bvalid && s_axi_bready;
    wire read_addr_hs  = s_axi_arvalid && s_axi_arready;
    wire read_data_hs  = s_axi_rvalid && s_axi_rready;

    assign irq = irq_reg;

    fir_81tap u_fir_81tap (
        .clk          (aclk),
        .rst_n        (aresetn),
        .cfg_we       (fir_cfg_we),
        .cfg_addr     (fir_cfg_addr),
        .cfg_data     (fir_cfg_data),
        .cfg_shift_we (fir_cfg_shift_we),
        .cfg_shift    (fir_cfg_shift),
        .sample_valid (fir_sample_valid),
        .sample_ready (fir_sample_ready),
        .sample_data  (fir_sample_data),
        .out_valid    (fir_out_valid),
        .out_data     (fir_out_data),
        .out_acc      (fir_out_acc)
    );

    function [ADDR_WIDTH-1:0] next_axi_addr;
        input [ADDR_WIDTH-1:0] addr;
        input [1:0] burst;
        begin
            if (burst == AXI_BURST_INCR)
                next_axi_addr = addr + {{(ADDR_WIDTH-3){1'b0}}, 3'd4};
            else
                next_axi_addr = addr;
        end
    endfunction

    function in_range;
        input [11:0] addr;
        input [11:0] base_addr;
        input [11:0] last_addr;
        begin
            in_range = (addr >= base_addr) && (addr <= last_addr);
        end
    endfunction

    function [1:0] check_axi_req;
        input [2:0] size;
        input [1:0] burst;
        begin
            if (size != 3'd2)
                check_axi_req = AXI_RESP_SLVERR;
            else if ((burst != AXI_BURST_FIXED) && (burst != AXI_BURST_INCR))
                check_axi_req = AXI_RESP_SLVERR;
            else
                check_axi_req = AXI_RESP_OKAY;
        end
    endfunction

    task axi_read_reg;
        input [11:0] addr;
        output [31:0] data;
        output [1:0] resp;
        reg [6:0] coef_index;
        begin
            data = 32'd0;
            resp = AXI_RESP_OKAY;

            case (addr)
                REG_CTRL:
                    data = {29'd0, irq_en_reg, 1'b0, enable_reg};

                REG_STATUS:
                    data = {27'd0, irq_reg, overflow_reg, fifo_full, fifo_empty, !fifo_empty};

                REG_DATA_OUT:
                    data = {{16{last_out_data[15]}}, last_out_data};

                REG_OUT_ACC_LOW:
                    data = last_out_acc[31:0];

                REG_OUT_ACC_HIGH:
                    data = {{24{last_out_acc[39]}}, last_out_acc[39:32]};

                REG_SHIFT:
                    data = {26'd0, fir_cfg_shift};

                default: begin
                    if (in_range(addr, REG_COEF_BASE, REG_COEF_LAST) && (addr[1:0] == 2'b00)) begin
                        coef_index = (addr - REG_COEF_BASE) >> 2;
                        if (coef_index < 7'd81)
                            data = {{16{coef_shadow[coef_index][15]}}, coef_shadow[coef_index]};
                        else
                            resp = AXI_RESP_SLVERR;
                    end else if (in_range(addr, REG_OUT_BASE, REG_OUT_LAST)) begin
                        if (!fifo_empty)
                            data = {{16{out_fifo[fifo_rd_ptr][15]}}, out_fifo[fifo_rd_ptr]};
                        else
                            resp = AXI_RESP_SLVERR;
                    end else begin
                        resp = AXI_RESP_SLVERR;
                    end
                end
            endcase
        end
    endtask

    integer rst_i;

    always @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
            enable_reg <= 1'b0;
            irq_en_reg <= 1'b0;
            overflow_reg <= 1'b0;
            irq_reg <= 1'b0;

            fir_cfg_we <= 1'b0;
            fir_cfg_addr <= 7'd0;
            fir_cfg_data <= 16'sd0;
            fir_cfg_shift_we <= 1'b0;
            fir_cfg_shift <= 6'd0;
            fir_sample_valid <= 1'b0;
            fir_sample_data <= 16'sd0;
            last_out_data <= 16'sd0;
            last_out_acc <= 40'sd0;

            fifo_wr_ptr <= {FIFO_AW{1'b0}};
            fifo_rd_ptr <= {FIFO_AW{1'b0}};
            fifo_count <= {(FIFO_AW+1){1'b0}};

            for (rst_i = 0; rst_i < FIFO_DEPTH; rst_i = rst_i + 1)
                out_fifo[rst_i] <= 16'sd0;

            for (rst_i = 0; rst_i < 81; rst_i = rst_i + 1)
                coef_shadow[rst_i] <= 16'sd0;

            wr_active <= 1'b0;
            wr_addr <= {ADDR_WIDTH{1'b0}};
            wr_beats_left <= 8'd0;
            wr_burst <= AXI_BURST_FIXED;
            wr_resp_accum <= AXI_RESP_OKAY;
            s_axi_awready <= 1'b1;
            s_axi_wready <= 1'b0;
            s_axi_bresp <= AXI_RESP_OKAY;
            s_axi_bvalid <= 1'b0;

            rd_active <= 1'b0;
            rd_addr <= {ADDR_WIDTH{1'b0}};
            rd_next_addr <= {ADDR_WIDTH{1'b0}};
            rd_beats_left <= 8'd0;
            rd_burst <= AXI_BURST_FIXED;
            rd_resp_accum <= AXI_RESP_OKAY;
            wr_beat_resp <= AXI_RESP_OKAY;
            rd_beat_resp <= AXI_RESP_OKAY;
            rd_beat_data <= 32'd0;
            wr_coef_index <= 7'd0;
            s_axi_arready <= 1'b1;
            s_axi_rdata <= {DATA_WIDTH{1'b0}};
            s_axi_rresp <= AXI_RESP_OKAY;
            s_axi_rlast <= 1'b0;
            s_axi_rvalid <= 1'b0;
        end else begin
            fir_cfg_we <= 1'b0;
            fir_cfg_shift_we <= 1'b0;
            fir_sample_valid <= 1'b0;

            if (write_resp_hs)
                s_axi_bvalid <= 1'b0;

            if (!s_axi_bvalid && !wr_active)
                s_axi_awready <= 1'b1;

            if (wr_active && !s_axi_bvalid)
                s_axi_wready <= 1'b1;

            if (write_addr_hs) begin
                wr_active <= 1'b1;
                wr_addr <= s_axi_awaddr;
                wr_beats_left <= s_axi_awlen;
                wr_burst <= s_axi_awburst;
                wr_resp_accum <= check_axi_req(s_axi_awsize, s_axi_awburst);
                s_axi_awready <= 1'b0;
                s_axi_wready <= 1'b0;
            end

            if (write_data_hs) begin
                wr_beat_resp = AXI_RESP_OKAY;

                case (wr_addr[11:0])
                    REG_CTRL: begin
                        if (s_axi_wstrb[0]) begin
                            enable_reg <= s_axi_wdata[0];
                            if (s_axi_wdata[1]) begin
                                overflow_reg <= 1'b0;
                                irq_reg <= 1'b0;
                            end
                            irq_en_reg <= s_axi_wdata[2];
                        end
                    end

                    REG_DATA_IN: begin
                        if (enable_reg && fir_sample_ready) begin
                            fir_sample_valid <= 1'b1;
                            fir_sample_data <= s_axi_wdata[15:0];
                        end
                    end

                    REG_SHIFT: begin
                        fir_cfg_shift_we <= 1'b1;
                        fir_cfg_shift <= s_axi_wdata[5:0];
                    end

                    default: begin
                        if (in_range(wr_addr[11:0], REG_COEF_BASE, REG_COEF_LAST) && (wr_addr[1:0] == 2'b00)) begin
                            wr_coef_index = (wr_addr[11:0] - REG_COEF_BASE) >> 2;
                            if (wr_coef_index < 7'd81) begin
                                fir_cfg_we <= 1'b1;
                                fir_cfg_addr <= wr_coef_index;
                                fir_cfg_data <= s_axi_wdata[15:0];
                                coef_shadow[wr_coef_index] <= s_axi_wdata[15:0];
                            end else begin
                                wr_beat_resp = AXI_RESP_SLVERR;
                            end
                        end else if (in_range(wr_addr[11:0], REG_IN_BASE, REG_IN_LAST)) begin
                            if (enable_reg && fir_sample_ready) begin
                                fir_sample_valid <= 1'b1;
                                fir_sample_data <= s_axi_wdata[15:0];
                            end
                        end else begin
                            wr_beat_resp = AXI_RESP_SLVERR;
                        end
                    end
                endcase

                if (wr_beat_resp != AXI_RESP_OKAY)
                    wr_resp_accum <= wr_beat_resp;

                wr_addr <= next_axi_addr(wr_addr, wr_burst);

                if ((wr_beats_left == 8'd0) || s_axi_wlast) begin
                    wr_active <= 1'b0;
                    s_axi_wready <= 1'b0;
                    s_axi_bvalid <= 1'b1;
                    s_axi_bresp <= (wr_beat_resp != AXI_RESP_OKAY) ? wr_beat_resp : wr_resp_accum;
                end else begin
                    wr_beats_left <= wr_beats_left - 8'd1;
                end
            end

            if (read_data_hs) begin
                if (in_range(rd_addr[11:0], REG_OUT_BASE, REG_OUT_LAST) && !fifo_empty) begin
                    fifo_rd_ptr <= fifo_rd_ptr + {{(FIFO_AW-1){1'b0}}, 1'b1};
                    fifo_count <= fifo_count - {{FIFO_AW{1'b0}}, 1'b1};
                    if (fifo_count == {{FIFO_AW{1'b0}}, 1'b1})
                        irq_reg <= 1'b0;
                end

                if (s_axi_rlast) begin
                    s_axi_rvalid <= 1'b0;
                    s_axi_rlast <= 1'b0;
                    rd_active <= 1'b0;
                    s_axi_arready <= 1'b1;
                end else begin
                    rd_next_addr = next_axi_addr(rd_addr, rd_burst);
                    rd_addr <= rd_next_addr;
                    rd_beats_left <= rd_beats_left - 8'd1;
                    if (in_range(rd_next_addr[11:0], REG_OUT_BASE, REG_OUT_LAST)) begin
                        if (fifo_count > {{FIFO_AW{1'b0}}, 1'b1}) begin
                            s_axi_rdata <= {{16{out_fifo[fifo_rd_ptr + {{(FIFO_AW-1){1'b0}}, 1'b1}][15]}},
                                            out_fifo[fifo_rd_ptr + {{(FIFO_AW-1){1'b0}}, 1'b1}]};
                            s_axi_rresp <= AXI_RESP_OKAY;
                        end else begin
                            s_axi_rdata <= 32'd0;
                            s_axi_rresp <= AXI_RESP_SLVERR;
                        end
                    end else begin
                        axi_read_reg(rd_next_addr[11:0], rd_beat_data, rd_beat_resp);
                        s_axi_rdata <= rd_beat_data;
                        s_axi_rresp <= rd_beat_resp;
                    end
                    s_axi_rlast <= (rd_beats_left == 8'd1);
                end
            end

            if (read_addr_hs) begin
                rd_active <= 1'b1;
                rd_addr <= s_axi_araddr;
                rd_beats_left <= s_axi_arlen;
                rd_burst <= s_axi_arburst;
                rd_resp_accum <= check_axi_req(s_axi_arsize, s_axi_arburst);
                s_axi_arready <= 1'b0;
                axi_read_reg(s_axi_araddr[11:0], s_axi_rdata, s_axi_rresp);
                if (check_axi_req(s_axi_arsize, s_axi_arburst) != AXI_RESP_OKAY)
                    s_axi_rresp <= AXI_RESP_SLVERR;
                s_axi_rlast <= (s_axi_arlen == 8'd0);
                s_axi_rvalid <= 1'b1;
            end

            if (fir_out_valid) begin
                last_out_data <= fir_out_data;
                last_out_acc <= fir_out_acc;
                if (!fifo_full) begin
                    out_fifo[fifo_wr_ptr] <= fir_out_data;
                    fifo_wr_ptr <= fifo_wr_ptr + {{(FIFO_AW-1){1'b0}}, 1'b1};
                    fifo_count <= fifo_count + {{FIFO_AW{1'b0}}, 1'b1};
                    if (irq_en_reg)
                        irq_reg <= 1'b1;
                end else begin
                    overflow_reg <= 1'b1;
                    if (irq_en_reg)
                        irq_reg <= 1'b1;
                end
            end
        end
    end

endmodule

`default_nettype wire
