# CarCheck

STM32F407VET6 双轮差速车，默认 **OV5640、宽白色 PVC、停车上电**。屏幕和五向键可以独立完成点动、相机标定、速度标定、发车和保存。电脑端可以用 [LoopTrial 0.3.0](https://github.com/yuheng-null/LoopTrial/releases/tag/v0.3.0) 调参，读取最近一轮行驶记录和停车画面。

**上电前先核对排线。** 本工程对应的底板 H1.1 是 GND，H1.2 是 3V3。[微雪参考小板 P1](https://files.waveshare.com/upload/2/27/OV5640-Camera-Board-Schematic_%281%29.pdf#page=1) 的 1 脚是 3.3V，2 脚是 GND。传感器型号相同的小板也可能有不同接法。断电查两端丝印和通断，确认电源、地和信号逐一对应，不要直接按脚号或排线颜色插。

本版通过了两套工具链构建、主机测试、ARM 指令仿真、串口软件联调和模拟赛道测试。**尚未上车验证**。相机视角、方向、编码器分辨率、轮速环、电源和轮胎余量以实物为准。

## 已有本机构建时

在工程根目录用 PowerShell 操作。默认检查完全离线。使用 ST-LINK 时先确认芯片丝印、板型、8 MHz 外部晶振和 SWD 接线，车轮架空，隔离电机动力。确认没有其他程序占用调试器。

```powershell
$py = ".\.venv\Scripts\python.exe"
& $py tools/flash.py --sensor 5640
& $py tools/flash.py --probes
# 把下行 SN 换成刚核对的那支 ST-LINK 的序列号
& $py tools/flash.py --sensor 5640 --program --serial SN
```

首选文件为 `dist/CarCheck_OV5640.bin`，写入地址 `0x08000000`。同目录的 `.hex` 已带地址。上述脚本检查源码与固件指纹、器件系列、容量、UID 一致性，先读两次旧 Flash，保存到 `local/backups/`，再写入、校验应用、核对未涉及的扇区并请求复位。仅备份用 `--backup --serial SN`。不要做全片擦除。**LoopTrial 下载页的 Blue Pill BIN 与 ELF 是 F103 演示固件，不能给本车使用。**

| 首次操作 | 车上动作 | 通过条件 |
| --- | --- | --- |
| 2 LIFT | 架空，长按左或右完成点动，松开。只在对应车轮向前时按中键确认。两边分别做 | 屏幕显示 `L+ R+`。每次复位都重做 |
| 3 ALIGN | 放在直道中央，确认画面车头朝上，近处在下。能看见两侧边界时短按中键 | `WIDTH OK`，偏差接近 0，`GOOD` 稳定 |
| 6 ROLL | 平地静止，按中键放开电机，手推直行 1 米，停稳再按中键 | 显示实测 counts/m，目标约 250 mm/s。不可硬推无法回驱的减速箱 |
| 5 SAVE | 长按中键约 1 秒再松开 | `SAVED` 才代表已存入 Flash |
| 1 DRIVE | 去掉随车线缆，清空前方，按住中键约 0.6 秒再松开 | 倒计时 1 秒，任意键取消或停车。过终点后人工停车，保持供电 |

[离线现场卡](docs/现场卡.html) 下载后可直接用浏览器打开，支持勾选、换算速度、查询停车码和 A4 打印。[完整调车手册](docs/调车.md) 包含轮向排错、24 项设置、场外计时和提速顺序。[引脚与通信](docs/硬件与协议.md) 说明硬件假设、CC1 和参数保护。[验证记录](docs/验证.md) 列出用例、模拟边界和复现命令。

## 在电脑上和 Codex 一起调

把 COM7 换成确认过的端口。默认 USART1 为 115200 8N1。串口不等于 SWD。`tools/pit.py` 默认使用本工程的 `lab/`，工作台、命令行和其他 Agent 进程应共用相同的绝对路径。

```powershell
$env:LOOPTRIAL_HOME = Join-Path $PWD "lab"
& $py tools/pit.py status COM7
& $py tools/pit.py image COM7
& $py tools/pit.py studio
# 完成一轮后保持小车供电，重新接好串口，在另一终端运行
& $py tools/pit.py collect COM7 --note "A 方向，低速基线"
```

取回的波形和原始记录在 `lab/runs/`，诊断、停车图与 C 算法复算结果在 `lab/pit/`。上一次行驶数据只在板端 RAM 里，**断电、复位或下一次正式起跑前先取回**。停车后打开 `4 LINK` 才能经 USART1 改九项临时参数。没有远程发车和写 Flash 命令。

## 从公开仓库构建

核心算法、仿真和调车工具可直接获取。板级库、原始比赛资料、用户数据、生成的 Keil 工程和链接固件留在本地。固件构建需要合法持有匹配的 `考核模板.zip`，示例将原包放在本地的 `local/` 下，导入器先核对 SHA-256。模板变更时应重新核对时钟、引脚、缓冲区和驱动接口。

建议使用 Windows x64 和 Python 3.12。构建与烧录脚本只需 Python 3.11 以上的标准库，仿真锁定的 NumPy 要求 Python 3.12 或更高版本。主机测试需要原生 GCC。固件使用 Arm GNU Toolchain 或 Keil µVision 5、Arm Compiler 5.06 update 7、STM32F4xx_DFP 1.0.8。两条路径复用同一套 C 文件和 SPL。使用 Keil 请把项目放在短的纯英文路径下。实测旧版 µVision 在部分 Windows 语言设置下遇到中文工程路径会返回状态 15，未生成构建日志。将工具放上 PATH，或使用脚本能识别的本机安装目录。

```powershell
python -m venv .venv
$py = ".\.venv\Scripts\python.exe"
& $py tools/check.py --host-only
& $py -m pip install -r requirements-test.txt
& $py -m pip install https://github.com/yuheng-null/LoopTrial/releases/download/v0.3.0/looptrial-0.3.0-py3-none-any.whl
& $py tools/board.py ".\local\考核模板.zip"
& $py tools/build.py --sensor 5640
& $py tools/keil.py --sensor 5640
& $py tools/check.py --full --workers 6
```

- `tools/board.py` 导入板级库并生成 `Project/CarCheck.uvprojx`。已有 `bsp/` 时不带 ZIP 参数可重生工程。生成器会覆盖工程文件，持久改动写进生成器。
- `tools/build.py` 生成 `dist/` 下的 GNU BIN、HEX、ELF 和摘要。`tools/keil.py` 单独重建 Keil 目标，输出在 `Project/Objects_5640/`，不会更新 `dist/`。有多个 Keil 时可设置 `UV4` 环境变量指向 `UV4.exe`。
- 不带 `--sensor` 时构建脚本也会生成独立 OV7670 兼容目标。实际使用 OV5640 时只选 `CarCheck_OV5640`。没有自动传感器切换。
- 新增或删除 `core/`、`firmware/` 中的 C 文件后，运行 `tools/board.py` 刷新 Keil 源文件清单。更换编译器后先在架空状态重测。

## 控制链路

`core/lane.c` 使用 25 条水平扫描线和灰度直方图，在宽白色路面上找两条边界，估计近、中、远处的中线。遇到十字时根据入口和对侧的成对边缘保持直行。`core/drive.c` 在 5 ms 定时中断中管理转向与状态，每 10 ms 计算两轮速度 PI，保留小数目标，限制起步斜率和饱和。`core/panel.c` 处理车上操作。`firmware/` 负责外设、屏幕、异常处理和串口。`core/telemetry.c` 保存记录与画面。现场换算法时可先用 `tools/replay.py` 在停车帧上回放，再跑闭环仿真。

本仓库未附加通用再许可条款。板级依赖和第三方工具沿用各自的授权。未经允许不要上传模板、原始图纸、队友仓库、备份或现场数据。
