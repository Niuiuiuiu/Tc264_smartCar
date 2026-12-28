# TC264 循迹图传

在 code/line_follow_task.h 中同时启用 LINE_FOLLOW_ENABLE 和 LINE_FOLLOW_IMAGE_TX_ENABLE，重新编译烧录。只关闭后者可恢复 VOFA。图传仍会驱动电机。

关闭占用串口的程序。电脑安装依赖用 `python -m pip install numpy opencv-python pyserial`。在工程根目录执行 `python tools/track_view.py COM22 --baud 460800`，再给小车上电。串口号按设备管理器调整。若一直等待 TC01，检查烧录版本、模块配对、波特率及 P33.8 的 RTS 接线。

默认在`E:\TC264_runs` 下按时间新建文件夹，可用 --out 指定父目录。回放用 `python tools/track_view.py "录像文件路径/run.tc01" --fps 25`。按设定帧率播放，不还原实际时间间隔。

- 黄点为识别点，红十字为投影到画面内的前视目标。停车或目标在画面外时不画十字。
- 空格暂停或继续，A/D 前后逐帧，P/N 跳到上次或下次收到的停车事件，L 回到实时画面。暂停仍记录，Q 或 Esc 退出。
- run.tc01 保存通过校验的二值图与诊断。data.csv 前 17 列沿用 VOFA 顺序，附帧号、相机边沿计数、STM 时刻、目标列行和电脑接收时间。目标无效为 255、255。
- Missing 表示收到的处理帧号缺口，Camera skips 按每帧两次边沿估算额外跳帧，Bad 为坏包计数。无线拥塞可能漏掉短暂事件。相机完全停帧时不会生成新图，RX 降为 0 时画面仅代表最后收到的帧。

## 短期路径记忆

橙色是本帧白线点，青色圆圈是运动补偿后的历史路径，红色十字是实际下发的目标投影。画面外的点不绘制。LIVE 表示使用当前路径，MEMORY 表示短时沿历史路径行驶，STOP 表示已停车。Memory 后显示剩余点数和可信帧年龄，停车后不再沿预测路径行驶。

CSV 末尾新增 using_memory、path_cause、memory_points、memory_ms。path_cause 依次为 0 正常、1 丢线、2 短路径、3 目标突近、4 急弯反向、5 等待确认、6 历史不可用。停车原因仍看 I9。旧录像没有这些字段，按无记忆数据显示，不能从旧包恢复历史点。

在 line_follow_task.h 中将 LINE_FOLLOW_PATH_MEMORY_ENABLE 设为 0 可关闭路径记忆进行对照。每次更换固件后单独启动一次录像，记录开关状态。比较同一弯道上是否沿原线通过，有无串线、误停车及人工干预。
