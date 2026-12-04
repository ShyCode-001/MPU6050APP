# HI04S2_live — 纯六轴实时导航上位机（HiPNUC HI04S2 + 15 维 ESKF，V3 = 15D_PREINT_PROG_V3）

基于已验证的 MPU6050APP_live 工程完整移植。保留全部上位机功能、线程架构、数据记录、轨迹显示与导航算法，仅将传感器通信层替换为 HiPNUC HI83 协议。

- 参考源码：https://github.com/ShyCode-001/MPU6050APP/tree/dev
- 独立工程：`HI04S2_live/`，不修改原 MPU6050APP_live 工程
- 导航算法：V3 = `15D_PREINT_PROG_V3` = 原算法 + IMU 预积分（50Hz 状态更新/位置输出）+ 渐进位置修正（见第 3 节）；`nav_core_ref.h` 保留原始 500Hz 基线（逐位可复现），`navigationUpdateHz<=0` 或关闭渐进修正可回到原始路径

## 1. 系统组成

```
HI04S2 (USB 串口, 921600 8N1)
   └─ SerialWorker (独立线程)
        └─ hi83::FrameAssembler  — 0x5A A5 帧同步 / CRC16 / HI83 解析
        └─ hi83::TsUnwrapper     — 传感器时间戳复位检测
        └─ FrameData (排队信号) ─┐
                                 ▼
        NavWorker (导航线程, 唯一算法入口 Navigator::push)
        15维 ESKF + SHOE + ZUPT + ZARU + Gravity Update + 固定Q + IMU预积分(50Hz) + 渐进位置修正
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

## 3. 导航算法（V3 = 15D_PREINT_PROG_V3）

`src/core/nav_core.h` 在原算法基础上增加 **IMU 预积分（50Hz 批处理）** 与 **渐进位置修正**（V3 两项变更；V2 的 AHRS 反馈代码保留但默认关闭）：

- 基础：15 维 ESKF（p v q bg ba）+ SHOE 静止检测 + ZUPT + ZARU + Gravity Update + 在线零偏估计，固定 Q、P0/R/观测阈值原样保留；SHOE 仍以 500Hz 原始数据逐帧检测
- **预积分批处理**（`navigationUpdateHz=50`）：名义状态（p_internal/v/R）仍逐帧 500Hz 传播（数学与原版一致），每帧计算实际 dt、累积离散转移 Φᵢ 与过程噪声 Qᵢ（`Φ_acc=ΦᵢΦ_acc`、`Q_acc=ΦᵢQ_accΦᵢᵀ+Qᵢ` 组合律，严格对应逐帧传播的乘积）；每约 20ms（`t-batchT0 ≥ 1/navHz−½·nominalDt`）在边界执行一次 P 更新，并按触发顺序应用期间排队的全部观测（ZUPT 0.01s 周期、ZARU/Gravity 0.05s 周期的触发信息在 500Hz 逐帧记录为 pending，边界处用当前状态计算残差后应用——不遗漏任何有效观测）。初始化帧本身是一个导航边界（与 legacy 语义一致）；数据末尾不足 20ms 的最后一批不 flush（会话结束丢弃）
- **渐进位置修正**：ESKF 内部完整状态修正与协方差更新不改（`p += dx(0)` 照旧）；对外输出与内部分离 `p_output = p_internal − p_pending`。观测产生的位置修正 dp 累积入 `p_pending`，每个 50Hz 输出步按 `alpha = 1−exp(−dt_out/τ)` 释放（`p_pending *= 1−alpha`），τ=`positionCorrectionTau`（0.2/0.5/1.0 可配）；仅渐进释放观测修正，正常运动位移不过滤；`p_output` 不反馈进传播；初始化/复位/重新标定清空；静止时继续释放
- **模型近似（如实记录）**：批处理将观测应用推迟到边界（≤20ms），P/增益路径与 legacy 逐帧交错应用存在差异——`navHz=500`（每帧 flush）与 legacy **逐位一致**（测试证明），navHz=50 时运动段瞬时偏差可达 ~0.25m（legacy 先打 ZUPT 大跳、batch 推迟），每个静止段被 ZUPT 拉回毫米级（flush 后静止边界偏差 2mm）；batch 观测残差用边界状态而非触发帧状态
- 参数：`enableProgressiveCorrection=true`、`positionCorrectionTau=0.5`、`navigationUpdateHz=50`；上位机工具栏提供 **τ 下拉框（0.2/0.5/1.0 s，即时生效**，经导航线程队列应用，会话头记录开始时所选值）；`enableAhrsFeedback=false`（V2 反馈仍可用）；标定：QSettings 独立身份 `HI04S2_live/HI04S2_live`

## 4. 上位机功能（与原工程一致）

姿态板、3D 轨迹（等比例/旋转缩放/三视图/无效段断线，显示 **p_output**）、底部曲线、串口栏（921600 默认）、CSV 记录（记录线程不阻塞导航，仍逐帧 500Hz 记录原始数据）、CSV 回放、六面标定对话框（实时采集反馈/完成状态/防漏面校验）、全量轨迹缓冲。

CSV 每帧仍记录 500Hz 原始 IMU；导航字段按最新可用值填写。相对原格式新增 21 列：

- `p_internal_x/y/z`（ESKF 内部位置）、`p_output_x/y/z`（渐进修正输出，与 GUI 轨迹一致；px,py,pz 列同样输出 p_output）、`p_pending_x/y/z`（未释放修正量）
- `dp_x/y/z`（本次导航边界观测产生的位置修正）、`released_dp_x/y/z`（本次输出步释放的修正）
- `imu_freq`（实际输入频率）、`nav_freq`/`output_freq`（实测导航/输出频率）、`preintegration_frames`/`preintegration_dt`（预积分批统计）
- `position_correction_tau`；每行 `algo_version`：`15D_PREINT_PROG_V3`（批处理模式）/ `15D_ALL_AHRS_V2`（legacy+AHRS）/ `15D_ALL_LIVE`（legacy 原始）
- 修复 P00~P1414 协方差对角线日志（V2 时完成）；观测触发帧 `*_trig=1` 且 acc/rej 均为 0 表示 pending（边界帧记录实际 acc/rej+nis+dp）

## 5. 编译与测试

```bash
cd HI04S2_live
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j8
./build/test_protocol        # HI83+HI91 协议 11 组单测（CRC 向量/双包解码/半包/粘包/重同步/长度守卫/时间戳复位与回绕）
./build/HI04S2APP            # 上位机（Qt6 Widgets + SerialPort）
```

- `test_nav`：算法回归。冻结基线用例（`navigationUpdateHz=0` 显式关闭批处理）与参考逐位一致；V2 AHRS 用例（legacy 语义）保留；V3 新用例：确定性、前缀因果性、**navHz=500 与 legacy 逐位等价**、`pOutput==p−pPending` 边界不变量、批帧数 8~11、flush 后静止边界偏差 <3cm、Z 跳变下降检查、τ∈{0.2,0.5,1.0} 扫描
- `replay`：CSV 回放 CLI；离线对比 harness（五配置×50Hz 采样指标）见 WORKLOG 2026-12-04 V3 节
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
| **V3 等价性证明** | `navigationUpdateHz=500`（每帧 flush）与 legacy 500Hz 路径**逐位一致**（max\|dp\|=0，test_nav 覆盖）；冻结基线（navHz=0）保持逐位一致 |
| **V3 双文件五配置回放** | `093437`（21.5s）与 `100658`（29.1s）30×15cm 矩形，50Hz 采样统一评价：Z 跳变 legacy 15.18/15.35cm → τ=0.5 **0.59/0.84cm（↓96.1%/↓94.5%，>90% 目标达成）**，τ=0.2 ↓91%/↓88%，τ=1.0 ↓98%/↓97%；XY 闭合误差 1.73→1.81cm、3.42→3.28cm（不破坏）；预积分批 navHz≈50.0、批帧 10~11；单帧耗时 ~14µs |
| **V3 回归测试** | test_protocol 11 组 ALL PASSED；test_nav PASS（含 V3 全部新用例）；-Wall -Wextra 零警告；GUI xcb 启动正常（p_output 轨迹） |

### 待办（可选）
| 项 | 方法 |
|---|---|
| 真实垂直移动测试 | 真机采集纯 Z 轴升降数据，确认渐进修正未抑制正常 Z 位移（离线已确认仅观测修正被渐进释放，运动位移直接通过） |
| 长路径精度评估 | 更长路径（矩形/往返）验证 SHOE+ZUPT 闭环误差 |
| 尾段失效复现分析 | 083636 会话尾段约 5.6s 导航失效（σ 超 posSigmaMax），结合 P 诊断列复现确认 |
| HI83 显式切换验证 | CHCenter 配置 HI83 输出后实测双包自动分派 |
| F/Q 雅可比完善 | AHRS 反馈（若启用）纳入误差状态雅可比与过程噪声；批处理观测时机的严格线性化 |

### 已知边界
- `sendCommand` 文本命令通道保留但 HI04S2 输出配置（频率/模式/协议选择）需用 HiPNUC CHCenter 工具预先配置，本工程不做 HI 协议指令下发。
- 本机为 VMware 虚拟机 + CH340 透传，历史上出现过 `ch341 probe failed error -32`（ttyUSB0 不生成）；遇打开失败 GUI 会提示错误而非崩溃（重入防护已内置）。

## 7. 版本与同步

- GitHub：https://github.com/ShyCode-001/MPU6050APP （分支 `hi04s2`）
- 上传内容：全部源码 + CMakeLists.txt + 本文档 + tools；**不上传** build/、原始实验 CSV、会话记录
- main 与 dev 分支保持不动
