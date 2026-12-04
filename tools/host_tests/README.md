# 循迹任务联调

## 调用链

`line_follow_task_poll()` 在 CPU0 主循环读摄像头 1 的完整帧，依次调用 `line_detect()`、`junction_detect()`，然后只把白线中心点、路口中心和出口点通过现有 IPM 转成地面坐标。路口处沿入口白线到路口中心，再接所选出口点，不再使用路口另一侧未经选路的普通中心点。

`pure_pursuit_update()` 在车体地面坐标系选前视目标，按 `κ = 2y / (x² + y²)`、`ω = vκ` 得到 `v`（m/s）和 `ω`（rad/s，左为正）。前视不足和角速度达上限时降线速度，尽量保持曲率不变。路口选路顺序为 **直行 > 左转 > 右转**，仅选本帧识别且 IPM 有效的出口；锁定出口暂时不可用会停，不换向。连续 3 张无路口且有可追踪白线的新帧后解锁。此判定仅依赖视觉，不等同于用里程计确认已驶出路口。

CPU0 的 `CCU60_CH0` 每 10 ms 调用 `line_follow_task_control_tick()`；有效指令交给 `chassis_ctrl(v, ω, dt)`，`dt` 由 STM 测得。无有效指令、摄像头初始化失败或帧龄达到 100 ms 时，关闭 PWM 并清速度环状态，不执行主动 PID 制动。未释放的完整帧不会被下一帧覆盖；处理慢时允许跳帧。

## 上板

默认 `LINE_FOLLOW_ENABLE=0`，保留原串口摄像头调试模式。在 `code/line_follow_task.h` 改为 `1`（或在 ADS 的编译器预定义宏添加 `LINE_FOLLOW_ENABLE=1`），重新构建。启用后不会阻塞发送逐飞助手整帧图像。

先架空车轮验证：向前指令使双轮均朝车辆前进方向，正 `ω` 使右轮快于左轮；遮住镜头或移开白线应关闭 PWM。现有电机方向和编码器极性没有改动，需实车验证。确认后再低速落地验证左、直、右和 T 形路口。初调参数在 `code/line_follow_task.c`：前视 0.30 m、巡航 0.20 m/s、路口 0.12 m/s、角速度上限 2.0 rad/s，都是待实测的起始值，不是已标定的实车性能。

## 主机测试

在 Windows 的项目根目录执行 `powershell -NoProfile -ExecutionPolicy Bypass -File tools/host_tests/run.ps1`，需 PATH 中有 GCC。测试用真实的白线检测和 IPM，将合成图像处理到速度指令；摄像头、时钟和底盘接口使用替身，不验证 TC264 的 GPIO/DMA 时序或实际行驶。测试源用 `.c.in` 后缀，避免 ADS 将主机测试编进固件。

公式参考：Coulter，[Implementation of the Pure Pursuit Path Tracking Algorithm](https://www.ri.cmu.edu/publications/implementation-of-the-pure-pursuit-path-tracking-algorithm/)；速度调节思路参考 [Regulated Pure Pursuit for Robot Path Tracking](https://arxiv.org/abs/2305.20026)。