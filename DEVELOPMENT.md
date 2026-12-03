# MPU6050APP — 独立纯六轴实时导航上位机开发任务书

## 1. 唯一目标与边界

在现有工作区下新建 `MPU6050APP/` 独立目录、独立 CMake 工程、独立可执行文件 `MPU6050APP` 和新的 PROJECT.md。旧工程只读，不修改、不链接、不复用旧导航模块或旧配置文件。若同名目录已存在，保留原目录，使用 `MPU6050APP_live/` 或新的独立路径。下位机不改动。允许核对当前固件协议及硬件配置，但禁止从旧 PROJECT.md 复制算法架构。

唯一算法：**15D_ALL_LIVE = 15维 ESKF + SHOE + ZUPT + ZARU + Gravity + 固定基础过程噪声**。每帧输出当前时刻 p、v、q，禁止未来输入、历史轨迹回写、RTS、SegmentCorrector、自适应 Q、人工清零、拉直、位置限幅、矩形约束。任何算法测试不得使用旧 CSV 的位置、速度、姿态估计作为观测。保留原始结果，即使不准确也如实显示。

参考包的 `core/nav_core.h` 是可运行 C++17/Eigen 实现，已经与原 Python `15D_ALL` 逐帧数值对照。优先直接移植这个核心，而非重新编写另一套 ESKF。`tools/replay.cpp` 是独立参考回放，不是 Qt GUI。Qt 和真机链路仍须开发。

## 2. 工程结构与依赖

```text
MPU6050APP/
  CMakeLists.txt
  PROJECT.md                     # 从新工程实际源码生成
  src/
    main.cpp
    core/nav_core.h              # 从参考包复制，保留数值行为
    communication/protocol.h    # 54B 解包、CRC、字节序、时间戳展开
    communication/serial_worker.{h,cpp}
    navigation/nav_worker.{h,cpp} # 唯一入口，调用 Navigator::push
    calibration/calibration.{h,cpp}
    io/csv_io.{h,cpp}            # 原始帧录制、按采样时间回放
    ui/main_window.{h,cpp}
    ui/attitude_view.{h,cpp}
    ui/trajectory_view.{h,cpp}
    ui/plot_view.{h,cpp}
  tests/replay.cpp
  tests/test_protocol.cpp
  tests/test_nav.cpp
  reference/                    # 原始 CSV、Python、冻结输出、verify.py
```

C++17、Eigen3、Qt6 Widgets/SerialPort/OpenGLWidgets、CMake。算法核心不得依赖 Qt。建议 `mpu_nav`（纯 C++ 库）、`MPU6050APP`（GUI）、`replay`（CLI）三个目标。QSettings 使用独立 app 名 MPU6050APP，不继承旧 mpu6050_host 设置。使用 double 计算，输入 wire float 转 double。默认发布构建优化，禁止 fast-math。

## 3. 真实数据路径与线程

SerialWorker（串口线程）或 CsvReplayWorker（文件回放）→ 唯一 NavWorker::onSample（导航线程）→ Navigator::push → 当前帧输出及全量 CSV → GUI 40–60Hz 快照。两个输入源互斥，使用同一 NavWorker；不能让回放使用另一算法。每帧计算/记录 500Hz，GUI 低频刷新不是算法降采样。队列按序，不能用“仅保留最新样本”跳过算法输入。导航线程保存全部已输出轨迹点；GUI 批量取未显示点，不能把 40Hz 快照当作完整轨迹。记录线程或缓冲写盘不得阻塞算法。设定会话 ID，重置后丢弃旧会话排队数据。

接口建议：`start(config)`, `onSample(sample)`, `stop()`, `reset()`, `latestSnapshot()`。连接串口不自动开启导航；点击开始导航才进入初始化，点击结束立即停止该会话的积分（不是只冻结 GUI）。状态 `Idle/Initializing/Running/Invalid/Stopped`。初始化未完成不输出有效位置，失效后标记并保持最后位置或断开轨迹，用户主动重新初始化才开启新原点。轨迹永不回写。

## 4. 通信、标定、初始化

当前文档协议为 921600、8N1、500Hz、54B 小端：0..1=49 4D；2=version 1；3=reserved；4..5=seq u16；6..9=ts_us u32；10..21=ax/ay/az float；22..33=gx/gy/gz float；34..49=qw/qx/qy/qz float；50..51=flags u16；52..53=CRC16 Modbus（覆盖前52B）。必须与固件实际协议核对；不要猜测命令 ACK。串口缓冲扫描同步字，长度足够后先验 CRC/version，再解包；失败前移一个字节继续找同步字，支持半包、粘包。CRC init=0xffff，poly=0xa001。区分文本 ACK 与二进制流。已知 flags bit0 dt invalid、bit1 gyro sat、bit2 acc range、bit3 no bias、bit4 acc sat、bit5 I2C error、bit6 calibrating，实际语义以当前固件为准。

MCU 时间戳展开为 u64，识别 u32 回绕与真正复位；seq u16 回绕不能误作复位。拒绝重复/倒退样本；普通缺帧用真实 dt，保留参考 gap 过程噪声；异常间隔、饱和、通信故障使当前导航区间失效，不能静默丢掉后继续正常积分。回归样本 flags=0，最大 dt 10ms。默认建议 ±8g/±500°/s，但须回读实际量程，确认固件支持 STREAM/QUIET/MEASURE/RATE/ACC_RANGE/GYRO_RANGE/GET_RANGE 的准确语法。不要修改固件。

加速度为 m/s²，角速度为 rad/s，内部时间 s，输入 ts_us。世界系右手 Z 向上。姿态为 Body→World，Hamilton wxyz。固件姿态仅可对照，不能覆盖 ESKF。加计六面标定：scale=2g/(positive-negative)，off=(positive+negative)/2，校正 `(a_raw-off)*scale`。核心采用 `a_cal=scale*a_raw+offset`，因此 offset=-scale*off。新设备使用实际六面标定；旧 CSV 使用冻结回归系数：scale=[1.00592959,0.99850965,0.98512862]，offset=[-0.28288043,-0.04802748,0.03373420]。不可把旧回归系数作为新传感器默认值。固件已扣陀螺零偏时，只估计剩余偏差，不重复减去同一偏差。

初始化前明确要求静止，使用首1秒(t<1)均值 `am,bg0`，`ba0=am*(1-g/||am||)`，最短旋转把 am 方向对齐世界 +Z，初始 p=v=0，航向参考由此旋转定义（不是绝对航向）；`bg=bg0`。第一个 t>=1 的采样仅 priming，可执行静止观测，不传播；之后正常积分。SHOE 用初始化数据预热，不能回写已发布数据。参考核心假设开始前已静止，正式应用须增加初始化质量检查（采样数、陀螺均值/标准差、加计波动、模长合理性），不合格不启动；检查必须只使用已收到样本，并保持参考 CSV 合格时数值一致。

## 5. 数学实现（以 nav_core.h 为准）

名义状态 p,v,R,ba,bg；误差状态 [dp,dv,dtheta,dba,dbg]，局部右乘。R∈SO(3)。每帧使用最新偏差校正相邻原始测量。令 f0=a_prev-ba、f1=a-ba、wm=(w_prev+w)/2-bg。Rm=R Exp(wm dt/2)，Rn=R Exp(wm dt)，aw=(R f0+Rn f1)/2−[0,0,g]；p←p+v dt+0.5 aw dt²，v←v+aw dt，R←Rn。缓存未扣除在线偏差的校准后加速度及角速度。

F 的非零3×3块（0,3)=I，(3,6)=−Rm skew((f0+f1)/2)，(3,9)=−Rm，(6,6)=−skew(wm)，(6,12)=−I。Phi=I+F dt+F²dt²/2，Ah=I+F dt/2+F²dt²/8。固定基础连续 PSD A：v 块 σa² dt0 I，theta 块 σg² dt0 I，ba/bg 块相应随机游走密度平方 I；位置块0。σa=.075 m/s²，σg=.006 rad/s，σba=.0002 m/s²/√s，σbg=.0005 rad/s/√s，dt0=.002s。若 gap=max(0,dt−dt0−.00001)>0，A_v+=gap²/dt I，A_theta+=.01 gap²/dt I（参考的经验性缺帧噪声）。Qd=dt/6*(A+4 Ah A Ahᵀ+Phi A Phiᵀ)，P=Phi P Phiᵀ+Qd，显式对称化。固定 Q 指固定基础噪声强度，不是固定 Qd 矩阵。参考采用二阶 Phi 近似及 Simpson 积分，不声称精确离散化。

P0 对角：[1e-6]*3+[.005²]*3+[.005²]*2+[.05²]+[.05²]*3+[.005²]*3，依次为 p/v/局部角误差/ba/bg。

SHOE：窗口 [t−0.2,t]（含边界），n 为实际样本数。mean a=μ，var=max(0,mean(||a||²)−||μ||²)。T=(var+(||μ||−g)²)/.075²+mean(||w−bg0||²)/.006²。仅当 T<15 且窗口实际跨度>0.19s 为 quiet；quiet 连续时间≥0.16s 判 Stationary；任一不满足立即 Moving，重新计时。不使用估计速度、未来样本或居中窗口，不人工膨胀 P。SHOE 不能严格分辨匀速与静止。

观测按 ZUPT → ZARU → Gravity，使用 MCU 相对时间节拍（参考容差1e-9s）：ZUPT 每隔≥0.01s，y=−v，H_v=I，Rz=.02²I，不使用 NIS 拒绝；ZARU/Gravity 共用≥0.05s节拍，且[t−.05,t]所有样本 Stationary，使用均值。ZARU y=mean(w)−bg，H_bg=I，Rz=.01²I。Gravity u=Rᵀ[0,0,g]，y=mean(a)−u−ba，H_theta=skew(u)，H_ba=I，Rz=.15²I（用 ZARU 更新后的状态计算）。辅助观测 NIS>7.815 拒绝；即使拒绝，已尝试的辅助节拍也推进。每种观测独立计数。

PH=P Hᵀ，S=H PH+Rz，K=PH S⁻¹（LDLT 求解），dx=K y。Joseph: P=(I−KH)P(I−KH)ᵀ+K Rz Kᵀ；p,v,ba,bg 按块加 dx，R←R Exp(dx_theta)，J=I，J_theta=I−0.5 skew(dx_theta)，P←J P Jᵀ。输出当前完整估计，禁止屏蔽 K 的位置块或人为限制位置修正。lin=R(a−ba)−[0,0,g]；sigma=sqrt(max(Ppp 对角))；健康检查、时间链、sigma 门限仅标记可信度，不篡改轨迹。实际产品应在日志里输出每种观测是否触发、是否接受、NIS 及观测引起的 dp，而不只是累计计数（参考核心目前只有累计计数）。

## 6. GUI 和数据记录

简洁两视图：左侧实时姿态板卡、机体/世界轴；右侧实时三维轨迹，可切 XY/XZ/YZ，坐标等比例，单位 m 或 cm，视角旋转缩放。顶部串口/量程/连接/开始/停止/重置/记录/回放；底部原始与校准加速度、角速度、线性加速度、速度、位置、SHOE 分数及静止状态曲线。状态栏显示当前 p/v/q、实际频率、丢帧、初始化进度、nav_valid、sigma 及固定算法标识 15D_ALL_LIVE。没有算法下拉、RTS 切换或旧轨迹。位置点由当前帧 p 直接追加；观测导致跳变也如实显示，不插值掩盖。无效区间用断线或不同标记表示，不声称有效定位。

CSV 每帧记录：ts_us/seq/flags/dt、原始六轴及固件q、校准六轴、p/v/q、ba/bg、lin、P对角、sigma、SHOE、静止、三观测触发/接受/拒绝/NIS、nav_valid、无效原因、算法版本。另存会话配置和标定参数；不依赖旧 p/v 列。输入 CSV 只读取 ts_us、seq、flags、ax..az、gx..gz（固件 q 可对照）。回放支持真实时间或快速计算，不改变 dt。参考数据专用标定配置须显式选用，不自动用在实时设备。

## 7. 开发与验收（先完成代码再报告）

1. 创建新目录，复制参考核心，建立 CMake 目标及 CLI。先构建、运行 `replay reference/imu_20261203_111126.csv out.csv`，再 `python tools/verify.py out.csv`。
2. 将 GUI 和真实串口/CSV 回放接到同一 `Navigator::push`。需要验证 GUI 实际显示字段是本算法 p，不仅验证 CLI。保存实时管线逐帧输出与冻结 Python 对照，位置/速度最大绝对误差目标≤1e-8 SI；初始化结束后的静止标志、观测计数一致。
3. 前缀因果性：仅输入前5000帧，输出必须与完整文件前5000帧相同；不会读取未来行，也不写回历史坐标。参考实现已通过该检查。
4. 单独验证协议 CRC、半包粘包、seq/时间戳回绕、丢帧、启动/停止/重置，以及初始化不合格、饱和失效、会话隔离；真实设备500Hz吞吐与 UI 刷新必须实测。硬件未接通时如实标记未验证，不冒充完成。
5. 用新的静止→短时移动→静止、矩形、非矩形数据检验实际精度，不调参到单一矩形。报告真实输出的最大跳变、各轴偏差、闭合误差；不把回放一致性当定位精度。

回归数据（9278帧、18.684s）目标：AB/BC/CD/DA≈30.41/20.98/33.73/13.05cm；边长 MAE≈3.02cm；转角 MAE≈17.60°；按顶点评价的XY闭合误差≈10.77cm；Z峰峰值20.11cm；最大单帧位置跳变23.34cm。最后一帧 p≈[0.01226222,-0.04534834,0.13848622] m（最后一帧位置不是顶点闭合误差）。C++ 实测接受次数 451/86/87，拒绝 0/1/0。该基线尚不具备可靠厘米级实时定位能力，必须保留真实误差。交付后更新新工程 PROJECT.md，提供真实源码路径、构建命令和实际输出。

## 8. 参考包已经完成与未完成的事项

已完成：独立算法核心、CSV CLI、冻结 Python 基线、实际 C++ 回放、数值核对脚本及前缀因果检查。C++ 使用 g++ -std=c++17 -O1 + Eigen3 编译运行，位置最大分量差 2.44e-13m，速度2.20e-13m/s，sigma1.6e-15m；初始化后静止掩码完全相同。CMake 配置需目标机安装 Eigen3；GUI、串口解析、真实标定 UI、物理静止质量门控及真机500Hz尚未在参考包实现/验证，属于本开发任务。参考 Python run.py 为历史对比脚本，包含其他实验分支及非因果分析；生产运行只能使用 C++ Navigator 的固定 Q 因果路径，不得把参考脚本整套作为应用运行时算法。
