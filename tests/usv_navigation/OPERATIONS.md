# 复现、参数与实船验收

本次候选固件面向 Pixhawk 6C，控制源码 `1a92febb230077a4a016094537af6ae8acfe5b64`。实验和说明单独提交。保留原飞控和参数备份。本次没有连接实船、刷写、解锁或接通推进器。[结果与适用边界](SURVEY.md)

## 1　先辨认版本与授权

[参数定义](../../Rover/Parameters.cpp) · [初始参数文件](survey.parm) · [状态结构](../../Rover/mode.h)

| 参数 | 初始值 | 使用方法 |
|---|---:|---|
| USV_NAV_MODE | 0 | 0 原导航，1 早期辅助，2 已有阻尼与自动恢复，3 本次试验功能 |
| USV_NAV_OPT | 10 | 仅模式 3 使用。位 0 权值 1 允许一次自主恢复，位 1 权值 2 开阻尼，位 2 权值 4 开临时学习，位 3 权值 8 开混合导引，位 4 权值 16 开标定前馈 |
| USV_NAV_LOOK | 1.6 m | 名义前视 0.5–3 m，跟踪时还按偏差、精度和航速调节 |
| USV_FF_LOW、USV_FF_HIGH | 0、0 | 低、高油门区间的差速比例，各 −0.30 至 +0.30。正值增加左侧请求。两点在油门 5% 和 25%，区间外保持端值 |

`survey.parm` 只含上述五个值，导入后保留原导航。台架和首轮受控水试在核准后选模式 3、选项 10。选项 0 仍有完整性检查、抗积分饱和和运动监控，回到原导航用模式 0。选项 11 是闭环自动恢复试验配置。选项 15 开学习，27 开静态前馈，两者包含重启位。单独试标定且禁止重启用 26。静态优先于学习。原模式 2 不受选项 10 的限制。

**AUTO paused 表示推进可能自行重启。** 模式 2 和允许重启的模式 3 存在这种行为。模式 1 可能直接回正。HOLD 给中立指令，不能定点，也不能阻止卡死的驱动继续出力。接近桨叶前解除武装、隔离推进动力并确认停转。不得在进行中的复航里试调参数。

## 2　诊断和水质数据

MAVLink 沿用 STATUSTEXT。按 `USV: ... AUTO paused`、`stable, resuming AUTO`、`route progress verified` 或 `HOLD - ...` 追踪过程。恢复推进和确认前进是两个不同事件。丢包后结合 HEARTBEAT 模式、任务序号和板载记录判断。没有增加新的命令、ACK 或组件 ID。

DataFlash `USVN` 常规约 10 Hz，保护转移另记录。字段如下。

| 字段 | 含义 |
|---|---|
| TimeUS、WP、M | 启动微秒、任务导航序号、辅助模式 |
| Q、Ph | 可信度 0 正常、1 降级、2 失效、3 观察。阶段 0 常规、1 中立等待、2 回正、3 前进验证 |
| Why | 0 无、1 航向重置、2 罗盘、3 自旋、4 转向无响应、5 导航或授权失效、6 无进展、7 横偏增长、8 控制不足、9 持续差动 |
| XT、V、R | 右偏 m、请求前速 m/s、请求偏航率 °/s。最终执行限制另看 STER、THR 和 RCOU |
| VI、RI、FF | 船右速度积分 m/s²、转速 PID 积分、归一化差速前馈。后两项为比例量 |
| SM、DY、Eff、W | 最大归一化磁创新量、泄漏航向残差 °、上个完整窗口进展效率、辅助混合权重 |

建议联查 MODE、MSG、ATT、IMU、MAG、XKF4、GPA、NTUN、STER、THR、RCOU、PM。`runs.csv` 的 reason 取探针所见的最大原因编号，不表示完整先后次序。最终退出原因看 USVN 和 events.json。

### 走航质量与采样位置

飞控负责轨迹、模式和运动质量证据。地面站上传航线、在线调速和显示告警。ROS/Web 保留任务记录、位置、时间和检测装置事务。沿用航点采样命令 42702、param1=1 和 V2_EXTENSION 31021，只有匹配身份的成功或 SKIP 才允许跳到下一点。延迟校正、浓度反算和离线入库留给桌面分析端。工作区依据为 `docs/current/80_sample_gps_binding.md`、`src/usv_ros/scripts/lib/gps_diagnostics.py` 和伴随仓的时空关联实现。

`quality/*.csv` 从仿真真值产生。按最近有限航段得到累积里程，每 0.5 m 一个空间格。有效且超过已发格号时输出 sample_bin，回驶不重复触发。越过未覆盖格不补发。覆盖率统计有过合格观测的唯一格数占比，valid_time_pct 统计合格时长。flags 按位相加，1 表示线误差超过 0.5 m，2 表示沿速误差超过 30%，4 表示转速超过 10°/s，8 表示保护中，16 表示可信度异常或复航验证，32 表示试验磁场、重置或锁推注入。阈值是本轮评价口径，32 只在已知的模拟故障中可用。空间格用于验证触发逻辑，没有向泵发指令。

[quality.py](quality.py) 是离线对接工具。将同一任务、样品和时钟下的位置质量流与检测平台窗口对齐，每批一个身份。输入是归一化中间表，不能把 BOOT 时间直接当作 ROS 的 received_at_ms。先用实际同步记录换算时间、保留失锁和时钟跳变，无法建立关系的批次不作关联。

- 轨迹表列为 `mission_id,sample_id,clock_id,received_at_ms,leg,along_m,flags,valid`。时间严格递增。
- 窗口表列为 `mission_id,sample_id,clock_id,start_ms,end_ms`。进样时刻为窗口中点减去实测 τ₁ 和 τ₂。两侧位置有效、同航段且时间间距合格时线性插值，质量位取并集。
- 超界、间隔过大、换段、无效定位和异常标记保留原因。输出有效数除以窗口数才是本批有效采样率。本轮没有同步的实测化学窗口和流体延迟，未据覆盖率推算实船有效采样率。

~~~sh
python3 tests/usv_navigation/quality.py track-quality.csv windows.csv joined.csv \
  --tau1-ms "$TAU1" --tau2-ms "$TAU2" --max-gap-ms "$GAP"
~~~

## 3　重新计算与运行

本次用 WSL Linux、Python 3.12.3、NumPy 2.4.4、pymavlink 2.4.49、Matplotlib 3.10.8。需完整的 ArduPilot 编译依赖和 Git 子模块，包括嵌套的 CrashCatcher。先激活虚拟环境，从飞控仓库根运行。本地证据目录记作 D，原始两份 BIN 在其上级目录。以下命令分别使用空的新目录，`mktemp` 在 Linux 文件系统分配空间。

~~~sh
T=tests/usv_navigation
D=/mnt/d/usv_ws/log/ardurover/nav3
R=$(mktemp -d)
(cd "$D" && sha256sum -c raw-SHA256SUMS)
unzip -q "$D/SITL-1a92febb23-traces.zip" -d "$R"
tar xzf "$D/SITL-1a92febb23-DataFlash.tar.gz" -C "$R"
(cd "$R" && sha256sum -c --quiet files.sha256 && sha256sum -c binaries.sha256)
python3 -B "$T/field.py" "$R/results/field" "$D"/../*.bin
python3 -B "$T/suite.py" "$R" "$R/results" --rescore
(cd "$T" && python3 -B -m unittest -v test_study)
~~~

`--rescore` 只读记录并生成结果，不执行归档程序。`field.py` 使用本项目 BIN 中的消息格式，输出相对运动和诊断量，未导出经纬度。旧重构从 `log/ardurover/analysis-20261225` 运行 `python replay.py`。旧脚本依赖该目录的同期表格。现场数据和二进制归档不进入 Git。

从源码重跑时，`build.py` 导出当前已提交的 HEAD 及锁定模块，`--field` 固定现场版本，`--previous` 固定上版。三个版本都只在临时副本植入试验代码。额外的测试和文档提交会改变构建身份，逐字节一致性核验使用归档散列。首次运行给 3 个独立副本和日志预留空间。确保本机没有其他 SITL 占用相同实例端口。

~~~sh
T=tests/usv_navigation
B=$(mktemp -d)
python3 -B "$T/build.py" "$B/recorded" --field -j 8
python3 -B "$T/build.py" "$B/previous" --previous -j 8
python3 -B "$T/build.py" "$B/latest" -j 8
ln -s "$B/recorded/ardurover-lab" "$B/original-bin"
ln -s "$B/previous/ardurover-lab" "$B/previous-bin"
ln -s "$B/latest/ardurover-lab" "$B/dev-bin"
python3 -B "$T/suite.py" "$B" "$B/results" --jobs 8
~~~

主试验 35 倍加速，接管 15 倍，取消 10 倍。每批复用实例 3 起的连续区间，批间串行。启动或校验失败时程序报错并保留现场，先单独检查 sitl.log、events.json、运行散列和主机资源。不要将未生成真值的尝试计入完成率。

生产构建用未插入试验代码的干净副本。复现本次目标固件时在单独副本检出 `1a92febb23`，初始化锁定子模块，ARM GCC 10-2020q4。保留主仓当前分支和现场数据。

~~~sh
./waf configure --board sitl
./waf rover -j 8
python3 tests/check_usv_sitl_event_routing.py --binary "$PWD/build/sitl/bin/ardurover"
python3 tests/check_usv_sitl_sampling.py --binary "$PWD/build/sitl/bin/ardurover" --scenario all
./waf configure --board Pixhawk6C
./waf rover -j 8
~~~

输出 `build/Pixhawk6C/bin/ardurover.apj`。本次交付 `Pixhawk6C-Rover-1a92febb23.apj`，board_id 56，git_identity 1a92febb，解压镜像 1471108 B，与同次构建的 .bin 一致。Waf Flash 统计见报告。APJ 的 SHA-256 为 `c1e1d1ff59c0cbdacee2bbb5ec2c4d3181e8be4534f09ab127e6c743895478c0`。哈希用于完整性核对。未替换工作区已有固件。

## 4　推进标定和下水顺序

1. **断电核对。** 记录飞控板型、固件身份、参数全量、供电和接插件、配重与吃水、桨旋向和电调型号。核查 73/74 实际左右对应、正反向、回中和断链停推。确认硬件急停独立有效。不要恢复历史的跳检设置。
2. **排查磁场。** 先隔离推进动力，记录已知方位的多航向静态场、EKF 创新、航向和外部参考。对比船外、装船、各负载和泵阀分组上电。记录主罗盘 ID、方向、偏置和电流。移开磁源、改线或重新校准后复测。若中立场仍类似 2292 mG、航向出现无陀螺支持的跳变或解锁检查不通过，停止水试准备并查明原因。
3. **受控台架。** 在带防护和隔离开关的固定测力架上，按硬件额定工况分别测左右正反向。记录电压、负载、温度、电流、指令、PWM、转速和稳态推力。相同电压和配置单独成表，回中、起推、低速段和高端逐级升降，重复至少三次，检查滞回和停推。零点附近加密。不得在开放水面故意锁桨或切断单侧动力。
4. **只读辨识。** 表头 `side,command,force_N`。side 取 left/right，command 是混控后、推力整形前的带符号归一化指令。force_N 正向为正，按测力分辨率和空载噪声给门限。未知整形和反向映射时不能直接拿 PWM 当 command。每侧应含中立点和两个方向各至少两级，每级至少三次。下式输出四条分段线性表、起推区间和前进两点系数。缺少覆盖或无有效推力返回 null，方向错误或不单调要求复测。

~~~sh
python3 tests/usv_navigation/calibration.py measured.csv --threshold-N "$NOISE_N" > curves.json
~~~

两侧力臂相等时在实测范围求 F左(u+d)=F右(u−d)，输出 d/u，不外推，比例限 ±0.30。力臂不同需先按力矩折算。工具不写参数。确认共同死区、MOT_THST_EXPO、MOT_THST_ASYM 和端点后重新测曲线。仅用合成数据做过程序回归，现场系数待测。

5. **板上时序。** 断开推进动力，核查解锁保护、任务变更和人工切换。分别在功能关闭和开启、写卡和遥测满负载时采 PM、内存余量、调度超时、内部错误和控制间隔。若出现异常重启、控制间隔越界、明显写卡丢包或资源不足，不下水。SITL 启动浮点异常仍需独立追踪。
6. **分阶段水试。** 选择经过清场、可回收、有人监护且具备人工接管条件的水域。先检查人工方向和停推，再用相同载荷、独立定位参考、往返同线比较模式 0 和模式 3 选项 10。按实际最低稳定推力安排 0.1、0.2、0.3、0.5 m/s，每档双向至少三次。分开检验横偏、变速、正常掉头、网格覆盖和低速漂移。记录风流、泵状态、能耗、原始 BIN 和地面站事件。定位分辨力不足时不验收厘米级误差。
7. **决定是否开放复航。** 实船无独立障碍净空证明，默认保持重启位关闭。只有应急停推、控制权交接、漂移边界、复航周边净空和推进状态另经确认，才单列受控试验。人员靠近、异常自转、持续无进展、航向不可信或越过预定安全边界时立即中止并接管。不得用等待检测超时替代现场处置。
8. **采样验收。** 用已知进样脉冲测定不同流量下 τ₁、τ₂，保留泵启动、稳定和冲洗区间。按同一身份和时间基准核对入口、平台和定位，分别报告可用格数、有效窗口数、丢失原因和延迟误差。

## 5　回退与归档

退出 AUTO，解除武装并按现场规程隔离推进。在参数备份中核对导航和混控设置。参数回退将 USV_NAV_MODE 设为 0 并读回，其他安全参数保持核准值。恢复旧代码使用独立干净副本检出 `933413f2682262e625e0431adcf9b92b05bc9f66` 重新构建，或使用已验证的原机备份。刷写后核对板型、版本、参数和中立行为。不要强制改写共享分支。

工程提交 `6f28f6368c` 增加模式 3、保护和记录。`1a92febb23` 调整前视、定位散布下的转速混合和临时学习条件。后续验证脚本、说明与参数样例不进入生产控制环。实验数据留在 `log/ardurover/nav3`，`iteration1` 仅供追溯开发与调参，不作为最终固件来源。
