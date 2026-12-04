# HI04S2_live — 纯六轴实时导航上位机（HiPNUC HI04S2 + 15 维 ESKF，V2 = 15D_ALL_AHRS_V2）

基于已验证的 MPU6050APP_live 工程完整移植。保留全部上位机功能、线程架构、数据记录、轨迹显示与导航算法，仅将传感器通信层替换为 HiPNUC HI83 协议。

- 参考源码：https://github.com/ShyCode-001/MPU6050APP/tree/dev
- 独立工程：`HI04S2_live/`，不修改原 MPU6050APP_live 工程
- 导航算法：V2 = `15D_ALL_AHRS_V2` = 原算法 + AHRS 连续姿态反馈（见第 3 节）；`nav_core_ref.h` 保留原始基线（与原工程逐字节一致），关闭 `enableAhrsFeedback` 时数值与原算法逐位一致

## 1. 系统组成

```
HI04S2 (USB 串口, 921600 8N1)
   └─ SerialWorker (独立线程)
        └─ hi83::FrameAssembler  — 0x5A A5 帧同步 / CRC16 / HI83 解析
        └─ hi83::TsUnwrapper     — 传感器时间戳复位检测
        └─ FrameData (排队信号) ─┐
                                 ▼
        NavWorker (导航线程, 唯一算法入口 Navigator::push)
        15维 ESKF + SHOE + ZUPT + ZARU + Gravity Update + 固定Q + AHRS姿态反馈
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

## 3. 导航算法（V2 = 15D_ALL_AHRS_V2）

`src/core/nav_core.h` 在原算法基础上增加 **AHRS 连续姿态反馈**（V2 唯一算法变更）：

- 基础：15 维 ESKF（p v q bg ba）+ SHOE 静止检测 + ZUPT + ZARU + Gravity Update + 在线零偏估计，固定 Q、P0/R/观测阈值/更新频率原样保留
- **AHRS 反馈**（`enableAhrsFeedback=true`，`ahrsGain=0.5`、`ahrsAccNormThreshold=0.15`、`ahrsAngleThresholdDeg=10`）：传播每帧用加计方向作连续重力方向观测，当 `| |f1|-g |<0.15` 且与预测重力夹角 <10° 时，以 `feedback = 2·gain·(accDir × gravityPred)` 修正传播角速度；纯传播内部修正，**不改 p/v、不加位置观测**
- **模型近似（如实记录）**：反馈项改变传播模型，现有 F/Q 不再是新模型的严格线性化，且与 Gravity Update 复用加计信息（存在协方差过度收敛风险）；V2 刻意保留原 P0/Q/R 做实验，误差状态雅可比完善留待后续
- `enableAhrsFeedback=false` 时传播与原算法**逐位一致**（test_nav 冻结基线覆盖）；`nav_core_ref.h` 为冻结原始基线
- 标定参数：出厂标定 scale=(1,1,1)、offset=(0,0,0)；QSettings 独立身份 `HI04S2_live/HI04S2_live`，**不加载 MPU6050 工程的任何标定参数**

## 4. 上位机功能（与原工程一致）

姿态板、3D 轨迹（等比例/旋转缩放/三视图/无效段断线）、底部曲线、串口栏（921600 默认）、CSV 记录（记录线程不阻塞导航）、CSV 回放、六面标定对话框（实时采集反馈/完成状态/防漏面校验）、全量轨迹缓冲。

CSV 格式与原工程兼容（seq/flags/ts/acc/gyr/状态位/fwq/导航结果），可直接互相回放对比。V2 差异：

- 新增 6 列：`ahrs_feedback_accepted,ahrs_feedback_x/y/z,ahrs_acc_norm_error,ahrs_gravity_angle_deg`
- **修复 P00~P1414 协方差对角线日志**（此前恒为 0，现记录真实值）
- 每行 `algo_version` 列（`15D_ALL_AHRS_V2` / 关闭反馈时 `15D_ALL_LIVE`）；会话头追加 `ahrs_gain/ahrs_acc_norm_threshold/ahrs_angle_threshold_deg`

## 5. 编译与测试

```bash
cd HI04S2_live
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j8
./build/test_protocol        # HI83+HI91 协议 11 组单测（CRC 向量/双包解码/半包/粘包/重同步/长度守卫/时间戳复位与回绕）
./build/HI04S2APP            # 上位机（Qt6 Widgets + SerialPort）
```

- `test_nav`：算法回归。冻结基线用例显式关闭 AHRS（与参考逐位一致），新增 V2 用例：确定性、前缀因果性、诊断一致性、开/关轨迹差异、协方差日志激活检查
- `replay`：CSV 回放 CLI，默认 AHRS 关（参考契约），`--ahrs` 开启 V2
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
| **500 Hz 真机导航** | CHCenter 重配后实测 501.2 Hz（dt 恒 2ms）两个会话（12.2s / 16.8s，`nav_session_20261204_*.csv`）；acc 为 m/s²、四元数有效，SHOE/ZUPT 正常触发 |
| **V2 AHRS 独立实验复现** | `nav_session_20261204_083636.csv` 从 t=3.368s 冻结零偏纯积分：原始 v_end=(0.04039,0.18301,−0.03437) 合 0.19054；AHRS v_end=(0.00846,0.01840,−0.03417) 合 0.03972，与方案表格逐位一致 |
| **V2 完整 ESKF 集成验证** | 同一 CSV 全程回放：关 AHRS 末态与 GUI 会话记录**逐位一致**（dv=dp=0）；开 AHRS 末速合 0.19054→**0.04052**（漂移 ↓79%），峰值速度 0.2405→0.1885 m/s，观测计数 237/48/48 不变，反馈接受 6647 帧 |
| **V2 回归测试** | test_protocol 11 组 ALL PASSED；test_nav PASS（冻结基线逐位一致 + V2 新用例全过）；编译 -Wall -Wextra 零警告；GUI xcb 启动正常 |

### 待办（可选）
| 项 | 方法 |
|---|---|
| 六面标定真机实测 | 用改进后的六面标定对话框对 HI04S2 实测（当前仍为出厂标定 1/0） |
| 定位精度评估 | 更长路径（矩形/往返）验证 SHOE+ZUPT 闭环误差，`tools/metrics.py` 出顶点/闭合指标 |
| 尾段失效复现分析 | 083636 会话尾段约 5.6s 导航失效（σ 超 posSigmaMax），结合新 P 诊断列复现确认 |
| HI83 显式切换验证 | CHCenter 配置 HI83 输出后实测双包自动分派 |
| F/Q 雅可比完善 | 将 AHRS 反馈纳入误差状态雅可比与过程噪声，消除第 3 节所述模型近似 |

### 已知边界
- `sendCommand` 文本命令通道保留但 HI04S2 输出配置（频率/模式/协议选择）需用 HiPNUC CHCenter 工具预先配置，本工程不做 HI 协议指令下发。
- 本机为 VMware 虚拟机 + CH340 透传，历史上出现过 `ch341 probe failed error -32`（ttyUSB0 不生成）；遇打开失败 GUI 会提示错误而非崩溃（重入防护已内置）。

## 7. 版本与同步

- GitHub：https://github.com/ShyCode-001/MPU6050APP （分支 `hi04s2`）
- 上传内容：全部源码 + CMakeLists.txt + 本文档 + tools；**不上传** build/、原始实验 CSV、会话记录
- main 与 dev 分支保持不动
