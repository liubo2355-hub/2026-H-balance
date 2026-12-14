# 当前版本与整理记录

整理日期：2026-12-14。源码基线：`2db38a3`（注释修改版本）。

保留当前 main.c、user_driver 和 vl53l0x 的正式实现，没有合并旧快照。Task 3 未启用 Angle FF；task3_angle.h 及实验测试保留参考，不能据其存在判断固件启用了前馈，当前状态以 task3.md 顶部说明为准。

清理前版本由标签 `archive/before-cleanup-2026-12-14` 保留。旧 qa_*、template_qa_* 中的快照、采样数据、截图和临时报告不再出现在主分支。没有重写 Git 历史，历史文档指向这些目录的路径需切到该标签查看。

## 本次验证

- SysConfig 生成及命令行固件构建成功，生成 balance_control.hex。
- 普通模式 profile、Task 1、Task 2、Task 3 现有 ARM 仿真测试全部通过。
- 上位机 13 项 Python 测试及 Node 采样测试通过。
- 编译保留既有警告：task1.h 未使用变量、init.c GPIO 枚举转换、VL53L0X 平台类型提示及无符号绝对值警告，不属于零警告构建。
- syscfg 与 cproject 的 SDK 声明不一致，README 已列出；本次命令行构建采用 SDK 2.11.00.07。
- 未连接硬件或烧录，未验证实机效果最优和硬件与固件引脚一致性。

hardware/ 收录用户提供的最新考核板工程，校验值见其 README。
