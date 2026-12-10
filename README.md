# 社区运动计时板多道触发的有效成绩与不停计时

用于民用服务终端的数字硬件工程。`protocol.md` 记录板侧接口及合成输入记录。`samples` 下的数据为本地构造的设备刺激片段，可改写以组成其他时序。

工具环境为 Linux，Icarus Verilog 11.0、Yosys 0.23 和 POSIX shell。Verilog 采用 IEEE 1364-2005。

从项目根目录运行 `sh run.sh replay normal` 或 `sh run.sh replay boundary`，可查看输入记录及 `build/input.vcd`。`sh run.sh synth-fixture` 合成只读刺激 ROM，并运行锁存器及结构检查。两个入口仅覆盖现有合成刺激数据与回放，不涉及产品控制功能。

`sh run.sh pins normal` 和 `sh run.sh pins boundary` 单独驱动模拟外部引脚，输出时序日志和 `build/pins.vcd`。这个入口没有连接产品 RTL，可独立观察外设时钟、信号及边界刺激。

`sh run.sh environment normal` 或 `sh run.sh environment boundary` 可单独观察设备运行约定中的外部刺激。该入口输出 `build/environment.vcd`。

硬件源文件准备好后，使用 `sh run.sh synth <顶层模块名> <Verilog 源文件列表>` 检查层级、组合锁存器及实际综合网表，构建输出位于 build 目录。RTL 逻辑与测试平台可以独立组织。
