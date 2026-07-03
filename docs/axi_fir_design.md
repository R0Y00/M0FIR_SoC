# AXI FIR 外设设计说明

## 设计目标

`axi_fir` 将 `fir_81tap` 运算核心封装为 32 bit AXI4 从设备，使 CPU 或 DMA 可以通过 AXI 总线配置系数、写入输入样本、读取滤波结果。

当前版本支持：

- AXI 写地址通道 AW
- AXI 写数据通道 W
- AXI 写响应通道 B
- AXI 读地址通道 AR
- AXI 读数据通道 R
- 单拍读写
- INCR burst 读写
- FIXED burst 基础支持
- 32 bit 数据总线
- 81 个 16 bit 系数寄存器
- 输入样本 burst 写窗口
- 输出结果 FIFO 和 burst 读窗口

当前实现一次只处理一个读事务或一个写事务，不做多 outstanding 乱序响应。这种结构更适合当前阶段验证，也方便后续接入自写 AXI interconnect。

## 文件位置

| 文件 | 说明 |
| --- | --- |
| `rtl/fir/axi_fir.v` | AXI4 FIR 外设 RTL |
| `rtl/fir/fir_81tap.v` | FIR 运算核心 |
| `tb/fir/tb_axi_fir.v` | AXI FIR 自检 testbench |
| `scripts/sim/run_axi_fir.ps1` | AXI FIR 一键仿真脚本 |
| `build/fir/tb_axi_fir.vcd` | AXI FIR 仿真波形 |

## 地址映射

| 偏移地址 | 名称 | 访问 | 说明 |
| --- | --- | --- | --- |
| `0x000` | `CTRL` | 读写 | bit0: enable；bit1: clear；bit2: irq_en |
| `0x004` | `STATUS` | 只读 | bit0: 输出 FIFO 非空；bit1: FIFO 空；bit2: FIFO 满；bit3: overflow；bit4: irq |
| `0x008` | `DATA_IN` | 写 | 单拍写输入样本，低 16 bit 有效 |
| `0x00C` | `DATA_OUT` | 读 | 读取最近一次 16 bit 输出样本，不弹出 FIFO |
| `0x010` | `OUT_ACC_LOW` | 读 | 最近一次 40 bit 累加结果低 32 bit |
| `0x014` | `OUT_ACC_HIGH` | 读 | 最近一次 40 bit 累加结果高 8 bit，符号扩展到 32 bit |
| `0x018` | `SHIFT` | 读写 | 输出算术右移位数 |
| `0x100..0x240` | `COEF[0]..COEF[80]` | 读写 | 81 个 16 bit 有符号系数，低 16 bit 有效 |
| `0x400..0x7FC` | 输入 burst 窗口 | 写 | 每个 32 bit beat 的低 16 bit 作为一个输入样本 |
| `0x800..0xBFC` | 输出 burst 窗口 | 读 | 每个 32 bit beat 读出一个 16 bit 滤波结果，并从 FIFO 弹出 |

## AXI 行为

### 写事务

1. AW 通道接收写起始地址、burst 长度、burst 类型。
2. W 通道逐 beat 接收写数据。
3. 地址在 INCR burst 下每 beat 自动加 4。
4. 所有 beat 接收完成后返回 B 响应。
5. 不支持的访问会返回 `SLVERR`。

为避免地址与数据同拍竞争，当前实现会在 AW 握手后的下一拍打开 `WREADY`，保证写数据使用已经锁存的 `wr_addr`。

### 读事务

1. AR 通道接收读起始地址、burst 长度、burst 类型。
2. R 通道逐 beat 返回数据。
3. 地址在 INCR burst 下每 beat 自动加 4。
4. 最后一拍拉高 `RLAST`。
5. 读输出 burst 窗口时，每成功消费一个 R beat，输出 FIFO 弹出一个样本。

## 数据流

写入输入 burst 窗口时：

```text
AXI WDATA[15:0] -> fir_81tap.sample_data
AXI W beat      -> fir_81tap.sample_valid 拉高 1 拍
```

FIR 输出有效时：

```text
fir_81tap.out_data -> 输出 FIFO
fir_81tap.out_acc  -> OUT_ACC_LOW / OUT_ACC_HIGH
```

读取输出 burst 窗口时：

```text
输出 FIFO -> AXI RDATA[15:0]
```

## 仿真方法

在项目根目录执行：

```powershell
powershell -ExecutionPolicy Bypass -File .\scripts\sim\run_axi_fir.ps1
```

脚本会：

1. 加载项目内 `oss-cad-suite` 环境。
2. 检查 `iverilog`、`vvp`、`python3` 是否来自项目内工具包。
3. 调用 Python 生成 FIR 测试向量。
4. 编译 `fir_81tap`、`axi_fir` 和 `tb_axi_fir`。
5. 运行 AXI 自检仿真。

通过信息：

```text
AXI_FIR 测试通过：系数 burst、输入 burst、输出 burst 均正确
AXI FIR 仿真完成。
```

## 当前验证覆盖

`tb_axi_fir.v` 已覆盖：

- 单拍写 `SHIFT`
- 单拍写 `CTRL`
- 81-beat INCR burst 写全部 FIR 系数
- 系数寄存器读回抽查
- 160-beat INCR burst 写输入样本
- 等待 FIR 流水线输出
- 160-beat INCR burst 读输出 FIFO
- AXI 读出结果与 Python 黄金结果逐项比对

## 后续计划

下一步可以继续设计：

- `axi_sram`
- `axi_interconnect`
- `ahb_to_axi_bridge`
- `axi_to_apb_bridge`
- DMA 控制器

其中 DMA 可直接对 `0x400..0x7FC` 输入窗口进行 burst 写，对 `0x800..0xBFC` 输出窗口进行 burst 读。
