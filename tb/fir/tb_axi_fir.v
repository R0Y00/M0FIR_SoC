`timescale 1ns/1ps
`default_nettype none

`include "fir_meta.vh"

// -----------------------------------------------------------------------------
// axi_fir 自检 testbench
// -----------------------------------------------------------------------------
// 测试目标：
//   1. 验证 AXI4 写地址、写数据、写响应通道。
//   2. 验证 AXI4 读地址、读数据通道。
//   3. 验证 INCR burst 写系数。
//   4. 验证 INCR burst 写输入样本。
//   5. 验证 INCR burst 读输出样本。
//   6. 将 AXI 读出的 FIR 结果与 Python 黄金模型逐项比对。
// -----------------------------------------------------------------------------
module tb_axi_fir;

    localparam integer AXI_DATA_WIDTH = 32;
    localparam integer AXI_ADDR_WIDTH = 32;
    localparam integer CLK_PERIOD     = 20;

    localparam [31:0] REG_CTRL      = 32'h0000_0000;
    localparam [31:0] REG_STATUS    = 32'h0000_0004;
    localparam [31:0] REG_SHIFT     = 32'h0000_0018;
    localparam [31:0] REG_COEF_BASE = 32'h0000_0100;
    localparam [31:0] REG_IN_BASE   = 32'h0000_0400;
    localparam [31:0] REG_OUT_BASE  = 32'h0000_0800;

    localparam [1:0] AXI_RESP_OKAY = 2'b00;

    reg aclk;
    reg aresetn;

    reg [AXI_ADDR_WIDTH-1:0] s_axi_awaddr;
    reg [7:0]                s_axi_awlen;
    reg [2:0]                s_axi_awsize;
    reg [1:0]                s_axi_awburst;
    reg                      s_axi_awvalid;
    wire                     s_axi_awready;

    reg [AXI_DATA_WIDTH-1:0] s_axi_wdata;
    reg [3:0]                s_axi_wstrb;
    reg                      s_axi_wlast;
    reg                      s_axi_wvalid;
    wire                     s_axi_wready;

    wire [1:0]               s_axi_bresp;
    wire                     s_axi_bvalid;
    reg                      s_axi_bready;

    reg [AXI_ADDR_WIDTH-1:0] s_axi_araddr;
    reg [7:0]                s_axi_arlen;
    reg [2:0]                s_axi_arsize;
    reg [1:0]                s_axi_arburst;
    reg                      s_axi_arvalid;
    wire                     s_axi_arready;

    wire [AXI_DATA_WIDTH-1:0] s_axi_rdata;
    wire [1:0]                s_axi_rresp;
    wire                      s_axi_rlast;
    wire                      s_axi_rvalid;
    reg                       s_axi_rready;

    wire irq;

    reg signed [15:0] coeff_mem [0:`FIR_TAP_NUM-1];
    reg signed [15:0] sample_mem [0:`FIR_SAMPLE_NUM-1];
    reg signed [15:0] expected_out_mem [0:`FIR_SAMPLE_NUM-1];

    integer i;
    integer error_count;
    reg [31:0] read_data;
    reg [1:0] read_resp;

    axi_fir dut (
        .aclk          (aclk),
        .aresetn       (aresetn),
        .s_axi_awaddr  (s_axi_awaddr),
        .s_axi_awlen   (s_axi_awlen),
        .s_axi_awsize  (s_axi_awsize),
        .s_axi_awburst (s_axi_awburst),
        .s_axi_awvalid (s_axi_awvalid),
        .s_axi_awready (s_axi_awready),
        .s_axi_wdata   (s_axi_wdata),
        .s_axi_wstrb   (s_axi_wstrb),
        .s_axi_wlast   (s_axi_wlast),
        .s_axi_wvalid  (s_axi_wvalid),
        .s_axi_wready  (s_axi_wready),
        .s_axi_bresp   (s_axi_bresp),
        .s_axi_bvalid  (s_axi_bvalid),
        .s_axi_bready  (s_axi_bready),
        .s_axi_araddr  (s_axi_araddr),
        .s_axi_arlen   (s_axi_arlen),
        .s_axi_arsize  (s_axi_arsize),
        .s_axi_arburst (s_axi_arburst),
        .s_axi_arvalid (s_axi_arvalid),
        .s_axi_arready (s_axi_arready),
        .s_axi_rdata   (s_axi_rdata),
        .s_axi_rresp   (s_axi_rresp),
        .s_axi_rlast   (s_axi_rlast),
        .s_axi_rvalid  (s_axi_rvalid),
        .s_axi_rready  (s_axi_rready),
        .irq           (irq)
    );

    initial begin
        aclk = 1'b0;
        forever #(CLK_PERIOD/2) aclk = ~aclk;
    end

    task axi_write_addr;
        input [31:0] addr;
        input [7:0] len;
        begin
            @(posedge aclk);
            s_axi_awaddr  = addr;
            s_axi_awlen   = len;
            s_axi_awsize  = 3'd2;
            s_axi_awburst = 2'b01;
            s_axi_awvalid = 1'b1;
            while (!s_axi_awready)
                @(posedge aclk);
            @(posedge aclk);
            s_axi_awvalid = 1'b0;
        end
    endtask

    task axi_write_data;
        input [31:0] data;
        input last;
        begin
            s_axi_wdata  = data;
            s_axi_wstrb  = 4'hF;
            s_axi_wlast  = last;
            s_axi_wvalid = 1'b1;
            while (!s_axi_wready)
                @(posedge aclk);
            @(posedge aclk);
            s_axi_wvalid = 1'b0;
            s_axi_wlast  = 1'b0;
            s_axi_wdata  = 32'd0;
        end
    endtask

    task axi_wait_b;
        begin
            s_axi_bready = 1'b1;
            while (!s_axi_bvalid)
                @(posedge aclk);
            if (s_axi_bresp != AXI_RESP_OKAY) begin
                $display("AXI 写响应错误：BRESP=%0d", s_axi_bresp);
                error_count = error_count + 1;
            end
            @(posedge aclk);
            s_axi_bready = 1'b0;
        end
    endtask

    task axi_write_single;
        input [31:0] addr;
        input [31:0] data;
        begin
            axi_write_addr(addr, 8'd0);
            axi_write_data(data, 1'b1);
            axi_wait_b();
        end
    endtask

    task axi_read_single;
        input [31:0] addr;
        output [31:0] data;
        output [1:0] resp;
        begin
            @(posedge aclk);
            s_axi_araddr  = addr;
            s_axi_arlen   = 8'd0;
            s_axi_arsize  = 3'd2;
            s_axi_arburst = 2'b01;
            s_axi_arvalid = 1'b1;
            while (!s_axi_arready)
                @(posedge aclk);
            @(posedge aclk);
            s_axi_arvalid = 1'b0;

            s_axi_rready = 1'b0;
            while (!s_axi_rvalid) begin
                @(posedge aclk);
                #1;
            end
            #1;
            data = s_axi_rdata;
            resp = s_axi_rresp;
            if (!s_axi_rlast) begin
                $display("AXI 单拍读错误：RLAST 未拉高");
                error_count = error_count + 1;
            end
            s_axi_rready = 1'b1;
            @(posedge aclk);
            s_axi_rready = 1'b0;
        end
    endtask

    initial begin
        $dumpfile("build/fir/tb_axi_fir.vcd");
        $dumpvars(0, tb_axi_fir);

        $readmemh("build/fir/fir_coeffs.mem", coeff_mem);
        $readmemh("build/fir/fir_samples.mem", sample_mem);
        $readmemh("build/fir/fir_expected_out.mem", expected_out_mem);

        aresetn = 1'b0;
        s_axi_awaddr = 32'd0;
        s_axi_awlen = 8'd0;
        s_axi_awsize = 3'd2;
        s_axi_awburst = 2'b01;
        s_axi_awvalid = 1'b0;
        s_axi_wdata = 32'd0;
        s_axi_wstrb = 4'h0;
        s_axi_wlast = 1'b0;
        s_axi_wvalid = 1'b0;
        s_axi_bready = 1'b0;
        s_axi_araddr = 32'd0;
        s_axi_arlen = 8'd0;
        s_axi_arsize = 3'd2;
        s_axi_arburst = 2'b01;
        s_axi_arvalid = 1'b0;
        s_axi_rready = 1'b0;
        error_count = 0;

        repeat (8) @(posedge aclk);
        aresetn = 1'b1;
        repeat (4) @(posedge aclk);

        // 配置输出缩放并使能 FIR。
        axi_write_single(REG_SHIFT, `FIR_SHIFT);
        axi_write_single(REG_CTRL, 32'h0000_0005);

        // 使用一个 81-beat INCR burst 写入全部系数。
        axi_write_addr(REG_COEF_BASE, `FIR_TAP_NUM - 1);
        for (i = 0; i < `FIR_TAP_NUM; i = i + 1)
            axi_write_data({{16{coeff_mem[i][15]}}, coeff_mem[i]}, (i == `FIR_TAP_NUM-1));
        axi_wait_b();

        // 抽查几个系数读回，确认 AXI 寄存器写入路径有效。
        axi_read_single(REG_COEF_BASE + 0, read_data, read_resp);
        if ((read_resp != AXI_RESP_OKAY) || (read_data[15:0] !== coeff_mem[0])) begin
            $display("系数 0 读回错误：实际 0x%08h，期望 0x%04h", read_data, coeff_mem[0]);
            error_count = error_count + 1;
        end

        axi_read_single(REG_COEF_BASE + 80*4, read_data, read_resp);
        if ((read_resp != AXI_RESP_OKAY) || (read_data[15:0] !== coeff_mem[80])) begin
            $display("系数 80 读回错误：实际 0x%08h，期望 0x%04h", read_data, coeff_mem[80]);
            error_count = error_count + 1;
        end

        // 使用一个 160-beat INCR burst 连续写入输入样本。
        axi_write_addr(REG_IN_BASE, `FIR_SAMPLE_NUM - 1);
        for (i = 0; i < `FIR_SAMPLE_NUM; i = i + 1)
            axi_write_data({{16{sample_mem[i][15]}}, sample_mem[i]}, (i == `FIR_SAMPLE_NUM-1));
        axi_wait_b();

        // 等待 FIR 流水线和输出 FIFO 收齐所有结果。
        repeat (`FIR_SAMPLE_NUM + 32) @(posedge aclk);

        axi_read_single(REG_STATUS, read_data, read_resp);
        if (read_resp != AXI_RESP_OKAY) begin
            $display("状态寄存器读取失败");
            error_count = error_count + 1;
        end

        // 使用一个 160-beat INCR burst 连续读出输出 FIFO。
        @(posedge aclk);
        s_axi_araddr  = REG_OUT_BASE;
        s_axi_arlen   = `FIR_SAMPLE_NUM - 1;
        s_axi_arsize  = 3'd2;
        s_axi_arburst = 2'b01;
        s_axi_arvalid = 1'b1;
        while (!s_axi_arready)
            @(posedge aclk);
        @(posedge aclk);
        s_axi_arvalid = 1'b0;
        s_axi_rready = 1'b0;

        i = 0;
        while (i < `FIR_SAMPLE_NUM) begin
            while (!s_axi_rvalid) begin
                @(posedge aclk);
                #1;
            end

            if (s_axi_rresp != AXI_RESP_OKAY) begin
                $display("AXI 读响应错误[%0d]：RRESP=%0d", i, s_axi_rresp);
                error_count = error_count + 1;
            end

            if (s_axi_rdata[15:0] !== expected_out_mem[i]) begin
                $display("AXI FIR 输出错误[%0d]：实际 %0d，期望 %0d",
                         i, $signed(s_axi_rdata[15:0]), expected_out_mem[i]);
                error_count = error_count + 1;
            end

            if ((i == `FIR_SAMPLE_NUM-1) && !s_axi_rlast) begin
                $display("AXI burst 最后一拍未收到 RLAST");
                error_count = error_count + 1;
            end

            s_axi_rready = 1'b1;
            @(posedge aclk);
            #1;
            s_axi_rready = 1'b0;
            i = i + 1;
        end

        repeat (8) @(posedge aclk);

        if (error_count == 0) begin
            $display("AXI_FIR 测试通过：系数 burst、输入 burst、输出 burst 均正确");
            $finish;
        end else begin
            $display("AXI_FIR 测试失败：共 %0d 个错误", error_count);
            $fatal;
        end
    end

endmodule

`default_nettype wire
