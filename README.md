# TC264 视觉循迹小车

基于 AURIX TC264 和逐飞 DualCam 开源库。当前循迹模式使用摄像头 1 和左右轮差速底盘。

## 控制框架

```mermaid
flowchart TD
    Camera["摄像头 1 · DMA 采集"]
    Vsync["VSYNC 中断 · 记录帧边界和完成时刻"]

    subgraph Vision["CPU0 主循环 · 每张有效新帧"]
        Snapshot["复制图像快照 · 跨 VSYNC 边界则丢弃"]
        Detect["白线中心检测 → 路口检测"]
        Ipm["IPM · 像素坐标转地面坐标"]
        Pursuit["Pure Pursuit · 计算目标车速和角速度"]
        Snapshot --> Detect --> Ipm --> Pursuit
    end

    Setpoint["最新指令 · 目标车速、角速度、状态、帧时间"]

    subgraph Control["CCU60_CH0 定时中断 · 每 10 ms"]
        Check{"指令有效且帧未超时？"}
        Chassis["差速底盘解算 · 左右轮目标速度"]
        Pid["左右轮速度 PID"]
        Stop["两路 PWM 置零 · 重置速度环"]
        Check -->|是| Chassis --> Pid
        Check -->|否| Stop
    end

    Motor["左右电机"]
    Encoder["左右轮编码器"]

    Camera -->|图像缓冲区| Snapshot
    Camera --> Vsync -->|帧边界| Snapshot
    Pursuit --> Setpoint --> Check
    Pid -->|PWM| Motor
    Stop --> Motor
    Motor --> Encoder -->|速度反馈| Pid
```

定时中断使用最新的整组指令。Pure Pursuit 返回停车，或指令对应的帧龄达到 100 ms 时，底盘将两路 PWM 置零并重置速度环。

## 运行模式

[`LINE_FOLLOW_ENABLE`](code/line_follow_task.h) 默认为 `1`，运行单摄循迹。**切到 `0` 仍会驱动电机**，此时 [定时中断](user/isr.c) 会给两轮下发固定的测试目标。调试前先架空车轮。

- [CPU0 启动与主循环](user/cpu0_main.c)
- [循迹任务与 10 ms 底盘控制](code/line_follow_task.c)
- [VSYNC 和 CCU60_CH0 中断](user/isr.c)

## 防止锯齿段串线和回弯冲出

[历史记录](sessions/track_152706/frames.csv) 中，第 416 帧仅有一个中心点，距离 61.4 cm，仍给出 0.43 m/s。第 417 帧停车，第 418 帧又凭两个远点恢复满速。这些是不同版本的离线计算结果，没有同步的实测轮速，不能按秒与手机视频对齐。

| 环节 | 当前设置 | 作用 |
| --- | --- | --- |
| [白线入口](code/line_detect.c) | 188×120 图像从第 119 行向上搜至第 79 行，每 5 行一次 | 近处优先跟上一帧的白线。远处线段仍可用于预判，但不能单独启动车辆。 |
| [入口确认](code/line_follow_task.c) | 普通线至少 3 点，相邻帧入口横移不超过 30 像素 | 丢线或跳线即停车。丢失一帧只保留选线参考，连续两帧不可信就清除参考。起步和重获均需两帧确认。 |
| [转向](code/pure_pursuit.c) | 远前视 30 cm、近前视 18 cm | 远点预判入弯。近点横向偏差从 2 cm 增至 6 cm 时逐渐增加近点权重，同向转弯保留更大的远点曲率。 |
| [车速](code/line_follow_task.c) | 直道上限 0.42 m/s，路口 0.30 m/s，起步首拍上限 0.20 m/s | 按近、远两处较大曲率限制横向加速度至 0.50 m/s²，角速度上限 2 rad/s。提速上限 1.2 m/s²，减速和停车指令立即生效。 |

## 复测

项目根目录下用 PowerShell 和 GCC 运行 `./tools/test_line_follow.ps1`。脚本在临时目录构建主机测试，覆盖远点、丢线恢复、平行线干扰、路口、转向和 100 ms 超时。另用项目的 IPM 生成五种黑底白线图，分别模拟左右方向、四种胶带宽度（20 至 32 mm）和三组转向增益及响应延迟。输出为到达目标的次数、途中有停车的次数和车体中心到预定折线的最大距离。仿真采用理想图像和简化运动模型，未模拟电机闭环或曝光变化。

实车先架空车轮，确认移走近处白线时两轮目标归零，再单独测试锯齿入口、回弯和方形回环。保留 [VOFA](user/cpu0_main.c) 的 I0–I3（左目标、左实测、右目标、右实测）、I4（状态）、I5–I6（像素点和地面点数）、I9（停车原因）、I10（连续无可靠入口帧数）和 I12（帧龄，ms）。

- I9 为 1 或 3 时，先看近处白线是否被遮挡、过暗或突然换到另一列。I9 为 11 表示正在确认入口，停车期间优先保留首次故障原因。
- I9 为 6 或 7 时检查相机和控制周期。若目标差速已明显增加而实测差速持续偏小，再检查电机低速响应和有效轮距。
