# HI04S2_live — 纯六轴实时导航上位机（HiPNUC HI04S2 + 15 维 ESKF）

基于已验证的 MPU6050APP_live 工程完整移植。保留全部上位机功能、线程架构、数据记录、轨迹显示与导航算法，仅将传感器通信层替换为 HiPNUC HI83 协议。

- 参考源码：https://github.com/ShyCode-001/MPU6050APP/tree/dev
- 独立工程：`HI04S2_live/`，不修改原 MPU6050APP_live 工程
- 导航算法：与原工程 `src/core/nav_core.h` **逐字节一致**（已 `cmp` 核对）

## 1. 系统组成

```
HI04S2 (USB 串口, 921600 8N1)
   └─ SerialWorker (独立线程)
        └─ hi83::FrameAssembler  — 0x5A A5 帧同步 / CRC16 / HI83 解析
        └─ hi83::TsUnwrapper     — 传感器时间戳复位检测
        └─ FrameData (排队信号) ─┐
                                 ▼
        NavWorker (导航线程, 唯一算法入口 Navigator::push)
        15维 ESKF + SHOE + ZUPT + ZARU + Gravity Update + 固定Q
        ├─ Recorder (记录线程, 排队信号, 不阻塞导航)
        └─ GUI 拉取 (40–60 Hz 批量快照, 永不把快照率当轨迹率)
```

会话五状态机（IDLE→RECEIVING→RUNNING→PAUSED→INVALIDATED）与原工程一致：串口与 CSV 回放同路汇聚，`f.ts_us <= last_ts_` 判丢帧/乱序，时间戳回退判传感器复位并作废会话。

## 2. HI83 协议实现（src/communication/hi83_protocol.h）

协议定义来自 HiPNUC 官方 SDK 解码器（hipnuc_dec.c，Apache-2.0）逐字段比对，非猜测：

| 项 | 实现 |
|---|---|
| 帧结构 | `5A A5` + len(u16 LE) + crc16(u16 LE) + payload |
| CRC16 | poly 0x1021, init 0, MSB-first，覆盖帧头前 4 字节 + payload |
| 数据包 | **双包支持**：HI91（0x91，出厂默认输出，实测确认）+ HI83（0x83，首选，CHCenter 配置后自动切换）。同帧格式，assembler 按 tag 分派 |
| HI83 变长帧 | 长度由 bitmap 决定；总长守卫 `8 + Σfield_size ≤ len` 严格校验（位表已与官方 `idx += n` 逐项核对） |
| HI91 定长帧 | 76B（status u16/temp i8/air_pressure f32/system_time u32 ms/acc f32[3] g/gyr f32[3] deg/s/mag/rpy 跳过/quat f32[4] wxyz） |
| 容错 | CRC 失败/长度非法逐字节重同步；半包/粘包正确处理（11 组单测 + AddressSanitizer 覆盖） |
| 单位 | HI83 acc：m/s²（浮点直出）；HI91 acc：**g → m/s²（×9.80665）**；两者 gyr：deg/s → **rad/s（×0.0174532925199433）**；quat：wxyz |
| 时间戳 | HI83：u64 µs 直用；HI91：u32 **ms**（实测 dt 恒 5ms@200Hz 确认）→ TsUnwrap32 展开回绕并检测复位 → µs |
| 丢帧检测 | 无线侧序号，改用接收侧帧计数（seq 列）+ 时间戳单调性双重检测 |
| flags | HI83/HI91 均无固件故障位，串口帧填 0（原 FLAG_* 检查恒过，回放旧 CSV 仍生效） |
| 输出频率 | **实测 200 Hz**（出厂配置）；目标 500 Hz 需用 HiPNUC CHCenter 修改模块输出配置；时间戳驱动 dt，上位机自适应频率 |
| 坐标系 | **实测确认 z 轴向上**（静止 az=+0.999g），与原算法体轴一致，无需翻轴 |

HI04S2 输出的四元数仅用于显示、记录（fwq 列）与姿态对比，**不作为 ESKF 观测**。bitmap 不含 QUAT 时 fwq 列填 0（`has_fq=false`）。

## 3. 导航算法（未改动，禁止改动）

`src/core/nav_core.h` 与 MPU6050APP_live 完全一致（`cmp` 通过）：

- 15 维 ESKF（p v q bg ba）+ SHOE 静止检测 + ZUPT + ZARU + Gravity Update
- 固定 Q、P0/R/观测阈值/更新频率、传播公式全部原样
- 在线零偏估计保留
- `nav_core_ref.h` 冻结参考版同样逐字节一致
- 标定参数：出厂标定 scale=(1,1,1)、offset=(0,0,0)；QSettings 独立身份 `HI04S2_live/HI04S2_live`，**不加载 MPU6050 工程的任何标定参数**

## 4. 上位机功能（与原工程一致）

姿态板、3D 轨迹（等比例/旋转缩放/三视图/无效段断线）、底部曲线、串口栏（921600 默认）、CSV 记录（记录线程不阻塞导航）、CSV 回放、六面标定对话框、全量轨迹缓冲。

CSV 格式与原工程一致（seq/flags/ts/acc/gyr/状态位/fwq/导航结果），可直接互相回放对比。唯一差异：seq 为接收侧帧计数、flags 为 0（HI83 无固件故障位）。

## 5. 编译与测试

```bash
cd HI04S2_live
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j8
./build/test_protocol        # HI83+HI91 协议 11 组单测（CRC 向量/双包解码/半包/粘包/重同步/长度守卫/时间戳复位与回绕）
./build/HI04S2APP            # 上位机（Qt6 Widgets + SerialPort）
```

- `test_nav`：算法回归（与冻结参考逐位一致性），原样保留
- `replay`：CSV 回放 CLI，原样保留
- GUI 离屏冒烟：`QT_QPA_PLATFORM=offscreen ./build/HI04S2APP` 运行稳定

## 6. 验收状态

### 已完成（本机验证）
| 项 | 结果 |
|---|---|
| 全目标编译 | mpu_nav / replay / test_nav / test_protocol / HI04S2APP 全部通过 |
| 协议单测 | 11 组全部通过 + AddressSanitizer 无泄漏无越界（含官方 CRC 校验值 0x31C3、HI91/HI83 双包、bitmap 变体、u32 回绕/复位） |
| nav_core 一致性 | nav_core.h 与 nav_core_ref.h 均与原工程 `cmp` 逐字节一致 |
| GUI 冒烟 | offscreen / xcb 均运行稳定，无段错误 |
| QSettings 隔离 | 独立身份，默认标定 (1,1,1)/(0,0,0) |
| **真机串口验收** | HI04S2 实测（CP2102, 921600）：输出 HI91@**199.7 Hz**（549 帧 / 2.7s，CRC 错误 0）；\|acc\|=0.997 → **g 单位**；静止 az=+0.999 → **z 向上**，坐标轴无需翻转；时间戳 dt 恒 5ms → **ms 单位**；gyr 静止 ±0.26°/s |
| 首帧 bug 修复 | 首版仅解析 HI83 导致设备默认输出（HI91）被全部丢弃——已增加 HI91 路径，单位/时间戳按实测换算 |

### 待办（可选）
| 项 | 方法 |
|---|---|
| 500 Hz 输出 | 用 HiPNUC CHCenter 将模块输出频率调至 500 Hz（硬件支持与否以 CHCenter 为准）；上位机按时间戳自适应，无需改代码 |
| 切换 HI83 | 用 CHCenter 配置输出 HI83 包后，上位机自动走 HI83 路径（解析层已就绪） |

### 已知边界
- `sendCommand` 文本命令通道保留但 HI04S2 输出配置（频率/模式/协议选择）需用 HiPNUC CHCenter 工具预先配置，本工程不做 HI 协议指令下发。
- 本机为 VMware 虚拟机 + CH340 透传，历史上出现过 `ch341 probe failed error -32`（ttyUSB0 不生成）；遇打开失败 GUI 会提示错误而非崩溃（重入防护已内置）。

## 7. 版本与同步

- GitHub：https://github.com/ShyCode-001/MPU6050APP （分支 `hi04s2`）
- 上传内容：全部源码 + CMakeLists.txt + 本文档 + tools；**不上传** build/、原始实验 CSV、会话记录
- main 与 dev 分支保持不动
