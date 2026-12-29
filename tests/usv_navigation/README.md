# 差速无人船走航闭环试验

本目录在 27 m 直线上比较同一份 Rover 固件的两种 AUTO 控制策略。脚本只启动本地 Linux SITL，测试航点取自模拟器预设场地。控制器位于 [Rover/usv_navigation.cpp](../../Rover/usv_navigation.cpp)。测试只在独立副本中加入船模、故障注入和记录代码。此功能与试验由 AI 辅助开发。

## 使用范围

`USV_NAV_MODE` 默认值为 `0`，沿用原导航。设为 `1` 后，辅助控制只在已解锁的差速动力船执行普通 AUTO 前进航点、含遥控加速在内的目标限速不超过 0.6 m/s 时介入。它要求可用于航向的罗盘。倒航、原地转向控制、避障干预和连续航点转弯区沿用原逻辑。手动、RTL、LOITER 和采样阶段不执行这套制导。编译开关为 `AP_ROVER_USV_NAV_ENABLED`。

辅助控制根据横偏、船首方向和可信的速度估计修正目标转速。低速时减弱对 GPS 航迹角的依赖。直航时将有限的转向积分转为随油门变化的差动配平，航段结束后清除，不写入电机参数。

约 12 或 36 秒内净转角达到 300°、同向占比至少 85%、航点方位稳定且进展不足时，才判为连续打转。距离航点须大于 5 m 和到点半径。每个航段最多回正一次，先清除转向和位置速度积分，目标前进速度设为零，最多持续 9 秒，转角预算为初始误差加 35°。已饱和、再次打转或超出预算时切入 HOLD。持续大指令但几乎无转向和位移也会触发保护。

辅助期间航向异常跳变超过 30°、罗盘不可用、磁场强度超出 185 至 875 mG 或方向相对航段基准偏差超过 50° 时会触发保护。正常跟踪对磁场越限保留 0.4 秒确认时间，初次介入和回正时立即处理。地面站显示 `USV: HOLD - ...` 及原因。HOLD 会停止主动走航，船仍可能漂移。应先检查磁源、左右推进和周边水域，排除故障后再由操作者恢复任务。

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

- `build.py` 从 Git 导出当前 `HEAD` 和锁定的子模块。测试前先提交待测代码。它只在新目录中加入试验代码并用 Waf 编译 Linux SITL。
- `plant.inc` 接受最终输出的左右 PWM，推进船模并更新 IMU、定位和磁场。`trace.inc` 记录飞控实际进入的分支。两组运行同一个程序，`base` 使用默认设置，`los` 只加一行 `USV_NAV_MODE 1`。脚本通过 MAVLink 读回参数。控制器看不到扰动种类或模型真值。两组都保留解锁检查。现场参数只选取转向、位置、速度及差速混控等关键项。
- `run.py` 中的 CASES 列出目标速度、向东风速、左右推力比例、横倾角和磁场故障编号。风从第 4 秒开始，两秒内升至设定值，叠加两项正弦阵风。三轮阵风相位依次为 0°、120°、240°。无风重复主要反映调度差异。每个进程只跑一个航段，跨航点状态管理还需单独验证。
- 强磁场和等强度方向突变均发生在第 20 秒，旋转水平磁场 165°。强磁场组同时将总场强设为 2292 mG。独立的 `reset` 工况在磁场正常时由 `yaw_injection.inc` 对各 EKF 通道直接注入一次 −167° 航向重置，用于评估估计器失效的后果。该工况不能证明真实磁干扰必然触发重置。
- `transient` 和 `jam` 在第 8 秒起强制左右桨分别输出 +3 和 −3 N，持续 10 或 13 秒。此时回中指令无法撤销模型中人为锁定的推力。右路完全失推另用 `loss` 测试。
- 船模为假设的 12 kg 刚体，两桨中心间距 0.36 m，偏航惯量 0.58 kg·m²，单桨上限 22 N，死区 16 µs，一阶响应 0.18 s。横倾影响重心力臂、浅侧推进效率及惯性姿态。模型未辨识实船水动力，也未模拟波浪拍击、翻覆、通气和电池限流。

## 结果文件

`truth.csv` 记录船模的北向和东向坐标、船首、转速、两路指令、实际模型推力与注入标志。任一路首次偏离中位超过 3 µs 时开始计时。纵向为北，横向为东。`nav.csv` 保留飞控估计、原导航转速请求、混合后的请求、配平、恢复和保护原因。`enabled` 表示是否满足辅助条件。原因 1 至 5 依次为航向重置、罗盘异常、回正失败、受阻和导航状态异常。

`score.py` 核对同一对试验的程序散列、参数、工况与相位。统计区间从首次推进指令至最后一条导航记录，约 10 Hz。到点需要任务报告和船模距终点不超过 3 m。横偏均方根使用船模东向坐标，累计转角取偏航角速度绝对值的梯形积分，12 秒最大净转角另计。进入 HOLD 后另查两路持续回中及漂移。未到点的短轨迹不参与完整航线精度比较。`runs.csv` 保留逐次结果，`summary.csv` 对每组取中位数并单列到点和转入 HOLD 的次数。

本组试验只覆盖普通单航段前进任务。现场磁源、低速定位精度、推力标定、障碍绕行和跨航点恢复仍需分别验证。试验参数不用于实船。
