# MPU6050APP_live — 独立纯六轴实时导航上位机

本目录是按 `MPU6050APP`（GitHub: ShyCode-001/MPU6050APP）任务书 `DEVELOPMENT.md` 新建的独立上位机工程。
参考包目录 `MPU6050APP/` 只读，本工程不修改、不链接旧上位机，不继承旧 `mpu6050_host` 配置（QSettings 独立标识 `MPU6050APP/MPU6050APP`）。

**唯一算法：`15D_ALL_LIVE` = 15 维 ESKF + SHOE + ZUPT + ZARU + Gravity Update + 固定基础过程噪声。**
没有 RTS、没有自适应 Q、没有历史轨迹回写、没有 SegmentCorrector、没有位置限幅/矩形约束。每帧输出当前时刻 p、v、q；观测引起的跳变如实显示；无效区间断线显示。

## 1. 源码结构与路径

```text
MPU6050APP_live/
  CMakeLists.txt                    # mpu_nav(纯C++库) / replay / test_protocol / test_nav / MPU6050APP(Qt6 GUI)
  src/
    core/nav_core.h                 # 算法核心：参考包 core/nav_core.h 的直接移植，数学逐行一致，
                                    #   仅增加逐观测日志(type/accepted/NIS/dp)与 const 访问器
    core/nav_core_ref.h             # 参考包原始副本，供逐位 diff
    communication/protocol.h        # 54B 解包、CRC16 Modbus(0xFFFF/0xA001)、小端、u32→u64 时间戳展开、
                                    #   回绕/真复位判别、同步字扫描、半包/粘包、逐字节重同步、flags 位定义
    communication/serial_worker.{h,cpp}  # 串口线程：921600 8N1，文本行/二进制流区分，逐帧 FrameData
    navigation/nav_worker.{h,cpp}   # 唯一导航入口：SerialWorker 与 ReplayWorker 汇聚到 NavWorker::onFrame
                                    #   → Navigator::push；初始化质量门控；会话状态机；全量轨迹缓冲
    calibration/calibration.{h,cpp} # a_cal = scale*a_raw + offset；六面标定 scale=2g/(pos-neg)、
                                    #   offset_core=-scale*off；冻结矩形回归系数须显式选择
    io/csv_io.{h,cpp}               # 纯 C++：原始 CSV 读取(只用 ts_us/seq/flags/ax..gz，可选固件q)、
                                    #   全字段会话 CSV 行定义与写出
    io/recorder.{h,cpp}             # 记录线程：排队接收行，不阻塞导航线程
    io/replay_worker.{h,cpp}        # 回放线程：真实时间(1ms节拍)或快速(400帧/批)两种模式
    ui/main_window.{h,cpp}          # 顶部串口/连接/开始/结束/重置/记录/回放/标定；控制器与线程装配
    ui/attitude_view.{h,cpp}        # 左侧姿态板：状态、p/v/lin/ba/bg、欧拉角、机体/世界轴三轴图、
                                    #   SHOE 评分条、σ、nav_valid、观测计数、初始化进度
    ui/trajectory_view.{h,cpp}      # 右侧 3D 轨迹(QOpenGLWidget)：等比例、旋转/缩放、XY/XZ/YZ 切换、
                                    #   m/cm 切换、无效段灰色虚线
    ui/plot_view.{h,cpp}            # 底部曲线：raw/cal 加计、角速度、线性加计、速度、位置、
                                    #   SHOE 评分+静止底色（最近 10 s 窗口）
    main.cpp                        # QApplication、元类型注册、--selftest 离屏自测入口
  tests/replay.cpp                  # CLI 回放（与参考 harness 同列，可与参考输出逐位 diff）
  tests/test_protocol.cpp           # CRC 校验值、半包/粘包、损坏重同步、版本拒绝、回绕/复位、seq 回绕
  tests/test_nav.cpp                # 基线核对、前缀因果性(5000帧)、重复样本拒绝、非有限样本失效、大间隔失效
  tools/metrics.py                  # 矩形几何评估（静止段顶点）
  tools/verify.py                   # 与冻结 Python 15D_ALL 输出对照（自参考包，需 numpy/pandas）
  reference/                        # imu_20261203_111126.csv(本地矩形原始数据, 9278帧/18.684s)、
                                    #   run.py(参考包副本)、results.npz、python_15D_ALL.csv(冻结基线)、
                                    #   cpp_replay.csv(C++回放输出)、selftest_record.csv(GUI全链路录制)
```

## 2. 算法要点（以 src/core/nav_core.h 为准，未改动参考数学）

- 名义状态 p,v,R,ba,bg；误差状态 15 维，局部右乘；R∈SO(3)；Hamilton wxyz；世界系右手 Z 向上。
- 每帧用最新偏差校正相邻测量：中点积分 `Rm=R Exp(wm dt/2)`，`Rn=R Exp(wm dt)`。
- Phi 二阶近似 + Simpson：`Qd=dt/6*(A+4·Ah A Ahᵀ+Phi A Phiᵀ)`；固定基础噪声 σa=0.075 m/s²，σg=0.006 rad/s，σba=2e-4，σbg=5e-4，dt0=2 ms；缺帧 gap 经验噪声保留。
- SHOE 因果窗口 [t−0.2,t]，quiet 阈值 15、跨度>0.19 s、确认 0.16 s。
- 观测顺序 ZUPT→ZARU→Gravity；ZUPT 节拍≥0.01 s 不门控，ZARU/Gravity 共用≥0.05 s 节拍且窗口全静止、NIS>7.815 拒绝；Joseph 形式更新。
- 初始化：前 1 s 均值 `am,bg0`，`ba0=am(1−g/‖am‖)`，最短旋转对齐 +Z；首个 t≥1 样本仅 priming。
- 应用层初始化质量门控（NavWorker，只用已收样本）：样本数≥300、陀螺均值<0.02 rad/s、陀螺标准差<0.02 rad/s、‖am‖=g±0.5 m/s²、加计各轴标准差<0.3 m/s²。阈值约为参考 CSV 实测统计的 5 倍余量（陀螺 std≤0.0026、加计 std≤0.053、|am|−g≤0.12），合格数据数值行为与参考回放完全一致。

## 3. 线程与数据路径

SerialWorker(串口线程) 或 ReplayWorker(回放线程) → 唯一 `NavWorker::onFrame`(导航线程, 按序队列, 不合并) → `Navigator::push` → 全量轨迹缓冲 + 逐帧 CSV 行(排队给记录线程) → GUI 50 Hz 定时器批量取未显示点并读取快照。40–60 Hz 刷新只是显示，不是算法降采样。状态机 `Idle/Initializing/Running/Invalid/Stopped`；连接串口不自动开始导航；「结束导航」断开输入连接（丢弃旧会话排队帧）并立即停止积分；失效原因包括 flags(dt_invalid/gyro_sat/acc_sat/acc_range/i2c_error)、MCU 时间戳复位、非有限样本、dt>maxDt(0.1 s)、初始化质量不合格；失效后保持最后位置、轨迹断开，需「重置」后重新初始化才建立新原点。轨迹永不回写。

## 4. 构建与运行

依赖：CMake≥3.16、C++17、Eigen3≥3.3、Qt6(Widgets/SerialPort/OpenGLWidgets)。Release 构建，无 fast-math。

```bash
cd MPU6050APP_live
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j8

# CLI 回放（矩形参考数据）
./build/replay reference/imu_20261203_111126.csv out.csv

# 冻结 Python 基线对照
python3 tools/verify.py reference/cpp_replay.csv

# 单元测试
./build/test_protocol
./build/test_nav reference/imu_20261203_111126.csv

# 矩形几何评估
python3 tools/metrics.py reference/cpp_replay.csv

# GUI（真机运行）
./build/MPU6050APP

# GUI 离屏全链路自测（回放→导航→快照显示），MPU_RECORD=1 同时验证记录管线
QT_QPA_PLATFORM=offscreen ./build/MPU6050APP --selftest reference/imu_20261203_111126.csv
MPU_DEBUG=1 MPU_RECORD=1 QT_QPA_PLATFORM=offscreen ./build/MPU6050APP --selftest reference/imu_20261203_111126.csv
```

## 5. 验收结果（实际数字，未修饰）

算法基线（`reference/imu_20261203_111126.csv`，9278 帧，18.684 s，标定=冻结矩形回归，显式选择）：

| 项目 | 结果 | 任务书基线 |
|---|---|---|
| 末帧 p | [0.01226222, −0.04534834, 0.13848622] m | 一致 ✓ |
| 观测接受 ZUPT/ZARU/Gravity | 451 / 86 / 87 | 451/86/87 ✓ |
| 观测拒绝 | 0 / 1 / 0 | 0/1/0 ✓ |
| 前缀因果性（前 5000 帧独立回放 vs 全量前 5000 帧） | max‖Δp‖+‖Δv‖ = 0（逐位相同） | 通过 ✓ |
| 冻结 Python 15D_ALL 对照（tools/verify.py，基线由参考包 run.py 在同一 CSV 重新生成） | 位置 2.44e-13 m，速度 2.19e-13 m/s，偏差 9.65e-14，σ 1.51e-15 | ≤1e-8 ✓ |
| GUI 全链路（--selftest 离屏，ReplayWorker→NavWorker→Navigator→快照） | 末帧 p 与 CLI 逐位相同；计数一致；GUI 录制 CSV 9278 行，p 列与 CLI max‖Δp‖=0 | 通过 ✓ |

矩形几何（tools/metrics.py，顶点=静止段均值，≥0.15 s 段）：AB=30.28 cm，BC=18.86 cm，CD=29.76 cm，DA(闭合)=3.97 cm；转角 B=82.6°、C=85.6°、D=77.7°；XY 闭合误差(A 末−A 始)=9.02 cm；Z 峰峰值=20.11 cm；最大单帧位置跳变=23.34 cm。
Z 峰峰值、最大跳变与任务书参考值（20.11/23.34）完全一致；边长/闭合与参考值（30.41/20.98/33.73/13.05、闭合 10.77）存在差异，原因是顶点提取方法不同（本工程用静止段均值；参考评估方法的顶点定义脚本未随包发布）。真实精度结论不变：该基线尚不具备可靠厘米级实时定位能力，误差如实保留。

## 6. 已验证 / 未验证

已验证：协议 CRC/半包/粘包/重同步/回绕/复位（test_protocol）；重复样本、非有限样本、大间隔失效、重置（test_nav）；矩形基线与前缀因果性；冻结 Python 对照；GUI 全链路显示与记录一致性（离屏）。

未验证（硬件未接通，如实标注）：
- 真实设备 921600/500 Hz 串口吞吐与 UI 实机刷新率（须实测）；
- STREAM/QUIET/MEASURE/RATE/ACC_RANGE/GYRO_RANGE/GET_RANGE 命令实际语法与量程回读（未实现自动发送，UI 仅提示默认 ±8g/±500°/s，须按当前固件核对）；
- 新传感器六面标定实操（UI 已实现采集/计算/持久化，未用真机验证）；
- 实际矩形/非矩形新数据精度。

## 7. 约定与边界

- 算法核心不依赖 Qt；GUI、串口、记录均在独立线程；`mpu_nav` 库纯 C++17。
- 输入 CSV 只读取原始列，不使用旧 p/v/姿态估计作观测；回放与串口走同一 `Navigator::push`。
- 冻结矩形回归系数（scale=[1.00592959,0.99850965,0.98512862]，offset=[−0.28288043,−0.04802748,0.03373420]）仅用于该参考 CSV 回放，须在标定下拉框显式选择；新设备必须实测六面标定。
- 固件姿态 q 仅记录对照，不覆盖 ESKF；角速度 rad/s、加速度 m/s²、时间 ts_us、内部秒。
- 记录 CSV 含逐观测触发/接受/拒绝/NIS/位置修正 dp、σ、SHOE、静止、nav_valid、失效原因、算法版本 `15D_ALL_LIVE`。
