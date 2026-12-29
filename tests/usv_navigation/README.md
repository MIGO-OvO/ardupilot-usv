# 差速无人船走航闭环试验

本目录用于比较同一条 27 m 直线上的两种 AUTO 控制策略。脚本只启动本地 Linux SITL，测试航点取自模拟器预设场地。源代码来自本仓库的 `0b33a7fa31`。三个 C++ 片段只插入独立构建副本，常规 Rover 和 Pixhawk 构建不会引用它们。此实验由 AI 辅助开发。

## 复现

使用已经能编译 Rover SITL 的 Linux 或 WSL 环境，载入装有 pymavlink 的 ArduPilot 虚拟环境。首次使用前按仓库要求初始化子模块。构建与运行分别指定尚不存在的目录，建议放在 Linux 文件系统。

```sh
python3 tests/usv_navigation/build.py ~/usv-lab-build -j 8
python3 tests/usv_navigation/run.py ~/usv-lab-build/ardurover-lab ~/usv-lab-runs --repeat 3 --jobs 8 --speedup 30 --instance 35
python3 tests/usv_navigation/score.py ~/usv-lab-runs --expected 108
```

只验证低速复合工况和航向保护时，可以使用以下命令。

```sh
python3 tests/usv_navigation/run.py ~/usv-lab-build/ardurover-lab ~/usv-pilot --cases slow_wind reset --jobs 2
python3 tests/usv_navigation/score.py ~/usv-pilot --expected 4
```

另做单参数对照时，保留原控制器，只将位置控制器的 `PSC_VEL_I` 从 0.1 改为 0。以下 12 个工况与主试验共用同一程序，结果单独存放。评分时逐对核实输入，检查参数文件只有这一行变化，同时确认外环积分、制导混合权重和推进配平为零。

```sh
python3 tests/usv_navigation/run.py ~/usv-lab-build/ardurover-lab ~/usv-only-i --repeat 3 --jobs 8 --speedup 30 --instance 35 --variants no_i --cases calm wind motor heel mixed mirror slow slow_wind noisy turn squall transient
python3 tests/usv_navigation/score.py ~/usv-only-i --baseline ~/usv-lab-runs --expected 36
```

每个实例使用独立工作目录和 UDP 回环端口。实例编号从 `--instance` 起连续分配，避免与其他 SITL 任务重叠。脚本正常解锁，检查解锁位掩码、任务速度、外环积分和电机通道。仿真器收到真实任务并进入 AUTO 后才加速。若测试环境过载，减少并行进程或降低加速倍数。启动失败保留目录和事件，整批返回失败。

## 比较方法

- `build.py` 从 Git 导出指定版本与锁定的子模块版本。它只在新目录中插入试验代码并用 Waf 编译 Linux SITL。工作区原有源码和子模块保持原样。
- `plant.inc` 接受最终输出的左右 PWM，推进船模并更新 IMU、定位和磁场。两组共用同一个程序。原版继续执行原有导航逻辑，试验版使用 `controller.inc` 的航向保护、低速视线制导、积分释放、前进差动配平和受阻检查。控制器只使用机载传感器、状态估计和控制器状态。原型采用相邻航向残差、重置事件、磁场幅值和相对方向筛查，未接入当地地磁模型或 EKF 创新联合判据。触发恢复时清除失效的转向和位置速度积分，平时按条件衰减二维速度积分。试验开关不提供扰动种类或真值。两组都保留解锁检查。现场参数只选取转向、位置、速度及差速混控等关键项，未复制现场跳过解锁检查的设置。
- `run.py` 中的 CASES 列出目标速度、向东风速、左右推力比例、横倾角和磁场故障编号。风从第 4 秒开始，两秒内升至设定值，叠加两项正弦阵风。三轮阵风相位依次为 0°、120°、240°。无风重复主要反映调度差异。每个进程只跑一个航段，跨航点状态管理还需单独验证。
- 强磁场和等强度方向突变均发生在第 20 秒，旋转水平磁场 165°。强磁场组同时将总场强设为 2292 mG。独立的 `reset` 工况在磁场正常时由 `yaw_injection.inc` 对各 EKF 通道直接注入一次 −167° 航向重置，用于评估估计器失效的后果。该工况不能证明真实磁干扰必然触发重置。
- `transient` 和 `jam` 在第 8 秒起强制左右桨分别输出 +3 和 −3 N，持续 10 或 13 秒。此时回中指令无法撤销模型中人为锁定的推力。右路完全失推另用 `loss` 测试。
- 船模为假设的 12 kg 刚体，两桨中心间距 0.36 m，偏航惯量 0.58 kg·m²，单桨上限 22 N，死区 16 µs，一阶响应 0.18 s。横倾影响重心力臂、浅侧推进效率及惯性姿态。模型未辨识实船水动力，也未模拟波浪拍击、翻覆、通气和电池限流。

## 结果文件

`truth.csv` 记录船模的北向和东向坐标、船首、转速、两路指令、实际模型推力与注入标志。任一路首次偏离中位超过 3 µs 时开始计时。纵向为北，横向为东。`nav.csv` 保留飞控估计、原导航转速请求、混合后的请求、配平、恢复和保护原因。原因 1 至 5 依次为航向重置、磁场异常、回正失败、受阻和速度估计丢失。对照组只记录航向与磁场异常，不执行试验保护。

`score.py` 核对同一对试验的程序散列、参数、工况与相位。统计区间从首次推进指令至最后一条导航记录，约 10 Hz。到点需要任务报告和船模距终点不超过 3 m。横偏均方根使用船模东向坐标，累计转角取偏航角速度绝对值的梯形积分，12 秒最大净转角另计。进入 HOLD 后另查两路持续回中及漂移。未到点的短轨迹不参与完整航线精度比较。`runs.csv` 保留逐次结果，`summary.csv` 对每组取中位数并单列到点和转入 HOLD 的次数。

原型限于普通单航段前进任务。未验证现场磁源、单天线低速精度、推力标定、障碍绕行、连续采样、重连和跨航点恢复。请勿把试验插入片段或测试参数直接用于实船。
