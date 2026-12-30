# 白线赛道离线回归

在仓库根目录运行，需要 Python 3.10 以上、NumPy、OpenCV 和能在命令行使用的 GCC。Windows 可用 MinGW-w64。此工具只在临时目录编译，不连接串口、不访问小车。源文件用 `.in` 后缀，避免 ADS 将仿真程序编入 TC264。

```powershell
python -B tools/route_test/check.py --require-pass
python -B tools/route_test/check.py --baseline --sweep quick
python -B tools/route_test/check.py --sweep photos --out "$env:TEMP/route-photos.csv"
python -B tools/route_test/check.py --start square --trace --out "$env:TEMP/square.csv"
python -B tools/route_test/check.py --start hex --sweep synthetic
python -B tools/route_test/check.py --capture "$env:TEMP/route-sim.tc01"
```

- 默认 `full` 使用小车上电时的初始化状态。从照片右下方白线的短起始直段出发，车头沿白线指向右侧长直道下方的折角。仿真使用 0 号点到 1 号点的朝向。
- `straight` 从右侧长直道下端 3 号点朝 4 号点出发。其余分段从上一段白线面向目标点出发。 `centre` 距 31 号点 17 cm，`top`、`hex`、`square` 分别距 32、33、41 号点 36 cm。这些都是模型中的名义距离。分段试验通过仅限 PC 的 `ROUTE_TESTING` 注入初始进度，不表示实车可任意选点起跑。
- `--baseline` 编译时关闭 `LINE_FOLLOW_ROUTE_ENABLE` 和分段进度注入。可用 `--repo` 指定另一份固件源码。
- `--capture` 打开固件实际的 TC01 打包代码，截取发送给串口的字节，用 `track_view.Stream` 逐包验证 CRC、解析结果、扩展字段覆盖率，成功后另存到指定的新文件。无需串口硬件。仿真包并非实测记录。
- `--require-pass` 在任一仿真未通过时返回退出码 1。扫描默认输出所有结果，便于分析失败位置。

## 判定依据

从提供的白线照片建立平面估计，保留同一岔口的不同到访顺序。几何依据见 `geometry.h.in`。默认 `mask` 为融合图，其余 7 张掩膜用单视图替换部分区域，其他路段共用相同几何。以小方框边长约 25 cm 估算比例。仿真复用工程中的相机投影参数，地面采样网格间距 2 mm。网格间距不代表实测精度。

`ok=1` 要求依次通过从起点到 45 号点的各个检查区，六边形及正方形各绕一周，且以 `STOP_FINISH` 在短端区持续静止指令至少 20 帧。仅从方框开始时不检查六边形。检查区半径在 33 号点前为 14 cm，其后为 11.5 cm。终点区位于名义 x 28.4–39.56 cm，距短端纵向中心线不超过 6.04 cm。所有检查区随赛道统一缩放。按顶点顺序独立统计圈数，重复绕圈、左拐返回上游、故障停车均不算通过。检查区只能验证行进顺序和大致位置，不能证明轮胎始终贴在线上。

- `next_gate` 是仿真还未到达的检查点，`state`、`visit` 是固件判断的阶段与访问编号。 `turned_back` 表示绕方框后退回上游，`tip_error_m` 是仿真车体参考点到短端的距离。
- `--trace` 输出逐帧数据。位置单位 m，航向角单位度。 `cmd_v`、`cmd_w` 为上次发布的设定值，超时后必须以 `status`、`reason` 和实际下发的 `left_target`、`right_target` 为准。轮速单位为每 10 ms 的计数。 `age_ms` 是路线阶段年龄。标志含义见 [上位机说明](../track_view.md)。
- 运行真实的 `line_follow_task.c`、`line_detect.c`、`ipm.c`、`pure_pursuit.c` 和 `chassis.c`。摄像头、STM、底层 I/O 和电机响应由 PC 模拟。固件只收到图像、轮速和时序，不读取仿真位置或检查点。相机 50 Hz、控制 100 Hz、STM 100 MHz，包含 32 位回绕。电机用一阶响应近似，未模拟实车电池、摩擦变化、曝光、无线传输时延或处理器耗时。

## 扰动与故障

`--sweep quick` 在同一掩膜下组合 3 种响应与初始横偏 −1、0、+1 cm，共 9 次。 `photos` 轮换 8 个掩膜共 72 次。 `wide` 再加入 0.85 至 1.15、步长 0.05 的 7 个赛道比例共 504 次。 `synthetic` 组合 20、24、28、32 mm 四种理想线宽共 36 次。这些是同一场地的参数试验，请勿将通过率解释成实车胜率。

```powershell
python -B tools/route_test/check.py --scale 0.9 --odom 1.05 --yaw 6
python -B tools/route_test/check.py --start square --no-tip
python -B tools/route_test/check.py --dark 70 --duration 2
python -B tools/route_test/check.py --freeze 70 --trace --out "$env:TEMP/timeout.csv"
python -B tools/route_test/check.py --stall 70
```

`--response` 值 0/1/2 分别对应转向增益 1/0.85/0.70 和 40/80/120 ms 响应时间常数。默认 1。 `--odom` 为左右轮计数倍率，`--turn` 额外调整差速部分。 `--height`、`--lateral` 分别缩放全部地面投影和横向投影。 `--pitch`、`--x` 为投影行列偏移量，单位像素。 `--dark` 送入全黑图像，`--freeze` 停止送帧，`--duration` 默认持续至本次结束。 `--stall` 为指定帧的控制时钟注入一次 110 ms 间隔。 `--no-tip` 删掉出口短线。故障试验需核对停止原因、轮速及是否发生误完成。

## 回放实测录像

```powershell
python -B tools/route_test/check.py --start square --replay "E:/TC264_runs/20261229_114226/run.tc01" --begin 2220 --end 2730 --out "$env:TEMP/square-replay.csv"
```

读取原图及同帧两个轮速。按 STM 时间换算控制周期，缺失的 10 ms 轮速样本沿用该图像记录的轮速。该模式没有外部位置真值，坐标填 0，`next_gate=-1`。旧录像中的车身运动不会响应新固件给出的指令，因此只能比较特定帧看到的出口、目标点和控制决策，无法据此确认实际完赛。

