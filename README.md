# USB2CAN — 基于 Rust Embassy 的 USB 转 CAN 适配器固件

一个使用 **Rust** + **[Embassy](https://embassy.dev/)** 异步框架实现的 USB-to-CAN 桥接固件，兼容 **candleLight** / **gs_usb** 协议，可直接被 Linux 内核的 `gs_usb` 驱动和 `candleLight_fw` 工具链识别使用。

## 设备实物 & 演示

| 设备照片 | 演示截图 |
|:---:|:---:|
| ![设备实物](images/设备.jpeg) | ![usb2can演示](images/usb2can演示.webp) |

## 功能特性

- 🔌 **USB FS (Full-Speed)** 设备，免驱兼容 Windows（WinUSB MS OS 2.0 描述符）
- 🐧 **Linux gs_usb 协议**，即插即用，与 `ip link` / `cangw` / `candump` 等工具无缝配合
- ⚡ **FDCAN (CAN-FD 控制器)** 支持，bitrate 可动态配置
- 🔄 **批量收发桥接**，利用内部 Channel 解耦 CAN RX / USB OUT 生产者与 USB IN 消费者，避免阻塞
- 📊 **总线状态监控**，实时上报 Error Active / Warning / Passive / Bus-Off 状态及 TX/RX 错误计数器
- 💡 **LED 状态指示**：CAN 运行时绿灯闪烁，未连接时蓝灯闪烁
- 🔧 支持 Normal / Loopback / Listen-Only / One-Shot 模式

## 当前硬件平台

| 项目 | 说明 |
|:---|:---|
| **主控芯片** | STM32G431C8T6 |
| **内核** | Cortex-M4, 170 MHz（HSI16 → PLL ×85 ÷2） |
| **Flash / RAM** | 64 KB / 32 KB（需 Release 构建以适配 Flash 空间） |
| **CAN 接口** | 1× FDCAN（FDCAN1, PB8/PB9） |
| **USB 接口** | 1× USB FS（PA11/PA12） |
| **状态 LED** | PA0（绿）, PA15（蓝） |

## 技术架构

```mermaid
graph TD
    A[USB Host<br/>Linux gs_usb / candlight] <-->|Bulk EP| B[USB Device Stack<br/>embassy-usb]
    B --> C[GsUsbHandler<br/>control 请求处理]
    B --> D[CAN Bridge<br/>数据桥接]
    C --> E[Shared Signal<br/>命令通道]
    E --> D
    D <--> F[FDCAN Controller<br/>embassy-stm32]
    F <--> G[CAN Bus]
    
    subgraph Producer/Consumer 模型
        D1[Producer: CAN RX + USB OUT] -->|Channel Batch| D2[Consumer: USB IN Writer]
    end
```

- **`src/gs_usb.rs`** — gs_usb 协议定义、USB control 请求 Handler、共享状态与中断绑定
- **`src/can_bridge.rs`** — CAN ↔ USB 数据桥接，生产者-消费者模式，批量写入
- **`src/main.rs`** — 入口，RCC 时钟配置，USB 设备初始化，LED 任务

## 构建 & 烧录

### 前置条件

- Rust 工具链：参考 `rust-toolchain.toml`
- `probe-rs`（烧录调试）：`cargo install probe-rs-tools`
- 或 `cargo-dfu`（USB DFU 烧录）：`cargo install cargo-dfu`

### 构建

```bash
# Release 构建（必须，适配 64KB Flash）
just build

# 查看二进制体积
just size
```

### 烧录

```bash
# probe-rs 烧录（SWD）
just run

# USB DFU 烧录（芯片需先进入 DFU 模式）
just dfu
```

### 在 Linux 上使用

插入设备后，内核会通过 `gs_usb` 驱动自动识别：

```bash
# 查看 CAN 接口
ip link show

# 启动 CAN 接口（500 kbps）
sudo ip link set can0 up type can bitrate 500000

# 收发测试
candump can0 &
cansend can0 123#DEADBEEF
```

## 后续改进方向

### 1. 迁移至 STM32C542

| 对比项 | STM32G431C8T6（当前） | STM32C542（目标） |
|:---|:---|:---|
| **CAN 接口** | 1× FDCAN | **2× FDCAN** |
| **USB 接口** | 1× USB FS | **1× USB FS** |
| **内核** | Cortex-M4 | Cortex-M33 |
| **Flash** | 64 KB | 更大容量 |
| **安全特性** | — | TrustZone, Secure boot |

STM32C542 原生支持**双 FDCAN + USB FS**，无需外部 PHY 即可实现多通道 CAN 适配器。

### 2. 多通道 CAN 支持

基于 STM32C542 的双 FDCAN 能力，在单 USB 设备上暴露两个 CAN 接口（`can0` / `can1`），通过 gs_usb 协议的 `icount` 字段声明通道数，实现一拖二 CAN 适配器。

### 3. 性能优化 — SlotPool 替换 Channel

当前使用 `Channel<UsbInBatch>` 进行批量数据传输，每个 Batch 需要完整拷贝。后续计划使用 **SlotPool**（槽位池）机制：

- 预分配固定大小的内存池，避免动态分配和拷贝开销
- 多生产者 / 单消费者以引用/槽位方式传递数据，**零拷贝**路径
- 更高效的内存复用，降低延迟，提高吞吐

### 4. 改进 CAN-FD 支持

当前已使用 FDCAN 控制器，但 gs_usb 协议层面仍按照传统 CAN 2.0 的 8 字节 DLC 和帧格式进行数据交换。后续改进方向：

- **CAN-FD 长帧支持**：扩展数据字段以支持 CAN-FD 最高 64 字节 payload
- **FD 帧标志**：在 gs_usb 帧格式中正确标记 FD 帧（FDF / BRS / ESI 标志位）
- **可变速率 (BRS)**：支持数据段切换到更高 bitrate 传输，充分利用 FDCAN 的高速能力
- **协议协商**：通过 `DEVICE_CONFIG` 或扩展请求与主机协商 FD 能力

## 协议兼容性

| 协议 | 支持情况 |
|:---|:---|
| Linux `gs_usb` 内核驱动 | ✅ 完全兼容 |
| candleLight 协议 | ✅ 完全兼容 |
| Windows (WinUSB) | ✅ MS OS 2.0 描述符 |
| macOS | 🟡 需用户态驱动 |

## 开源许可

本项目使用 **MIT OR Apache-2.0** 双许可协议，详见 [`LICENSE-MIT`](LICENSE-MIT) 和 [`LICENSE-APACHE`](LICENSE-APACHE)。
