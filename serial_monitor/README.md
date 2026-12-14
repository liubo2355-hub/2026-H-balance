# 平衡系统串口监测工具

当前正式固件的配套工具：Python 本地串口采集服务 + 浏览器界面，仅监听 127.0.0.1，提供只读监测，不发送电机控制命令，不是另一套固件。

## 启动

需要 Python 3.10+：

```powershell
python -m pip install -r serial_monitor/requirements.txt
python serial_monitor/server.py
```

以上在仓库根目录执行。也可双击本目录 `启动监测.cmd`。默认打开 http://127.0.0.1:8765；不要直接双击静态 HTML。端口冲突可使用 `python serial_monitor/server.py --port 8766`。

关闭 VOFA 等占用串口的软件，选择调试 UART 的 COM 口、115200 baud、8N1。网页关闭后采集服务仍运行，停止服务可在终端按 Ctrl+C。

## 数据与当前固件的对应关系

当前 `user_driver/uart.c` 输出普通 56 通道遥测，兼容旧 52 通道帧。控制循环名义 50 Hz，普通日志约 10 Hz；两者不同，不要根据日志点数推断控制更新数。

- 位置控制目标看 ctrl_target，实测看 ball_pos。
- Task 3 评分误差看 tracking_error，以未超前、未加位置偏置的 ±80 mm/4 s 正弦为参考。
- ff_out 为外环加速度前馈项，pre_out 为内环角速度前馈的等效角度。
- ctrl_dt、ctrl_max 与 data_age 用于排查调度及视觉延迟。
- tracking_samples、tracking_violations 是固件计数；网页抽样不修改这些计数。最大误差及超差比例应连同启动阶段一起解释。

当前固件**不发送逐帧 D3 诊断记录**。本工具的 diagnostic.py、D3 导入和导出功能仅保留兼容旧采样数据；页面显示零诊断帧不代表串口故障。当前 Task 3 内环前馈固定为 0.2，不存在此前历史说明里的 Angle FF 菜单。

## 采集、保存与抽样

会话在 recordings/ 内保存 CSV、原始 TXT 与来源元数据，窗口关闭不会删除旧记录。网页导出 CSV、TXT、曲线 PNG；显示暂停只冻结画面，服务仍采集。服务与浏览器最多缓存最近 20000 帧，完整有效记录保留在磁盘。

支持分包、粘包、CR/LF 或分号分帧，非法字段数、非有限值、过长行丢弃。原始 TXT 保存有效数字帧和通过校验的旧 D3 帧，不含无法解析的杂音。异常断线会报错，已写记录保留。

显示与导出可选原始、200 ms、500 ms 或 1 s 抽样，按时间段保留已有采样点，不插值；原始磁盘记录仍完整。抽样可能漏掉尖峰，误差评估不能只看平滑后的曲线。

## 历史导入与统计

可导入数字 CSV 日志、TXT/LOG 及旧诊断 CSV，最大 20 MB。演示模式生成合成数据并标注来源，不能当作实机成绩。

统计排除未启动、无有效 PID、超时及 Task 3 非运行态，重复的 Task 3 更新计数不重复计入。控制器计数增量不涵盖本会话第一帧之前的历史。日志约 10 Hz，日志点均未超差也不能证明每次控制更新都达标。

横轴按 MCU t_ms 并处理 32 位回绕，重启后接为新段；跨重启的整段统计需要分段解释。MCU 与相机时钟未同步，不能把两个时间戳直接相减当曝光延迟。

## 验证

仓库根目录执行：

```powershell
python -m unittest discover -s serial_monitor/tests -p "test_*.py"
node serial_monitor/tests/sampling_test.cjs
```

覆盖解析、旧格式兼容、统计、导出重导入及采样逻辑。真实串口采集仍需连接硬件验证。
