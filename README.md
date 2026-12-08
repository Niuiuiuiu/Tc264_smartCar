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

[`LINE_FOLLOW_ENABLE`](code/line_follow_task.h) 默认为 `0`，运行串口图传。改为 `1` 并重新构建，启用单摄循迹。

- [CPU0 启动与主循环](user/cpu0_main.c)
- [循迹任务与 10 ms 底盘控制](code/line_follow_task.c)
- [VSYNC 和 CCU60_CH0 中断](user/isr.c)
