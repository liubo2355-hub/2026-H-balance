# 2026 H 题平衡控制系统

基于 TI MSPM0G3507 的滚珠管道平衡控制工程，包含任务控制、K230 数据接收、编码器反馈、串口监测和硬件工程。

制作者及版权所有：good1example（hzt）、hya、cyx。保留原作者版权声明。

## 当前正式版本

主分支保留一套正式固件源码：`main.c` + `user_driver/` + `vl53l0x/`，基于最新提交 `2db38a3`。Task 3 使用已回退的原角度反馈执行路径，实验 Angle FF 未启用。旧 QA 快照及临时报告已移出主分支，可通过标签 `archive/before-cleanup-2026-12-14` 回溯。

此次没有修改控制参数或控制逻辑。已通过固件编译及普通模式、Task 1、Task 2、Task 3 现有状态机测试；属于可复验的源码基线，尚不能称为实机最优版本。见 [验证记录](docs/CURRENT_VERSION.md)。

## 目录

| 位置 | 用途 |
| --- | --- |
| `main.c` | 启动、中断和控制调度 |
| `user_driver/` | PID、任务、电机、编码器、菜单、K230 通信 |
| `vl53l0x/` | 测距驱动 |
| `empty.syscfg` | 外设、引脚和时钟配置源文件 |
| `.project`、`.cproject`、`.ccsproject` | CCS 工程入口（balance_control） |
| `targetConfigs/` | 调试目标配置 |
| [hardware/](hardware/README.md) | 最新考核板 EDA 原工程 |
| [docs/](docs/) | 算法、任务及历史调参说明 |
| [serial_monitor/](serial_monitor/README.md) | 串口监测上位机 |
| `tests/` | 固件回归测试，含历史实验测试 |
| `tools/` | 构建及配置提取脚本 |
| 根目录报告脚本及素材 | 报告、公式与流程图辅助资料，不参与固件编译 |

## 构建

在 CCS 中导入本目录已有工程。`empty.syscfg` 声明 SDK **2.11.00.07**，SysConfig **1.27.0**；`.cproject` 产品列表仍为 SDK **2.10.0.04**，导入时须核对 SDK 解析结果。此次未修改工程工具链声明。

命令行构建使用 TI Arm Clang **4.0.4.LTS**。`tools/build_hex.py` 顶部配置了本机 CCS、SDK 绝对路径，换电脑需要调整：

```powershell
python tools/build_hex.py
```

生成 `Debug/balance_control.hex`，日志在 `Debug/build.log`，生成文件不提交 Git。存在既有编译警告，本次未烧录开发板。

任务操作见 [Task 1](docs/task1.md)、[Task 2](docs/task2.md)、[Task 3](docs/task3.md)。串口监测见其目录说明。本仓库提供 MCU 侧 K230 通信接口，未收录 K230 摄像头端独立视觉程序。

## 回归测试

安装 `python -m pip install unicorn pyelftools`，确认脚本中的 TI 编译器路径，先构建创建 Debug 目录，再运行：

```powershell
python tests/run_balance_profile_test.py
python tests/run_task1_test.py
python tests/run_task2_test.py
python tests/run_task3_test.py
python -m unittest discover -s serial_monitor/tests -p "test_*.py"
node serial_monitor/tests/sampling_test.cjs
```

测试包括 ARM 指令仿真与上位机软件验证，不能代替实机标定及运行验收。原 TI 模板说明保存在 docs/TI_TEMPLATE_README.md。
