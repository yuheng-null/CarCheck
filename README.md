# CarCheck

STM32F407VET6 双轮差速车，默认 **OV5640、宽白色 PVC、停车上电**。同一套 C 视觉与控制代码可在 F407、主机闭环仿真和浏览器 WebAssembly 中运行。板端用标准外设库，支持 GNU 命令行和 Keil 双目标。无须每轮调参都重新编译。

| 现在要做什么 | 入口 |
| --- | --- |
| 没接硬件，想先看车跑起来 | [下载离线模拟器](https://github.com/yuheng-null/CarCheck/releases/download/v0.2.0/CarCheck-Simulator.html)，直接用浏览器打开。点“跑完本圈”，可切换方向、绘制赛道、改参数、模拟断联、回看最贴边的画面 |
| 连接 BD-BT26，让电脑监督试跑 | [蓝牙调车步骤和接线](docs/蓝牙调车.md) · [LoopTrial 0.4.0](https://github.com/yuheng-null/LoopTrial/releases/tag/v0.4.0)。手机端串口助手先退出 |
| 独立上车或走有线 | [现场卡](docs/现场卡.html) · [手动调车](docs/调车.md) · [串口协议](docs/硬件与协议.md) |
| 查验软件实测范围 | [复现步骤和结果](docs/验证.md) · [发布附件](https://github.com/yuheng-null/CarCheck/releases/tag/v0.2.0) |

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

## 用蓝牙监督训练

首次使用先按[接线和操作手册](docs/蓝牙调车.md)断电对线。H3 的 6、5、4、3 分别接 BD-BT26 的 VIN、GND、RX、TX。按编号接四根跳线，勿整排直插。已刷对应固件、工程内有匹配的 `local/carcheck.key` 时可逐步运行以下命令。`short` 首次会提示验轮、直推一米、直道和镜像检查。用 `setup` 可只做标定。

```powershell
$py = ".\.venv\Scripts\python.exe"
& $py tools/coach.py check --scan
& $py tools/coach.py short --seconds 2
# 确认起步、停车、差速和跑道余量后，先固定低速练习两圈
& $py tools/coach.py train --direction A --start 250 --cap 250 --laps 2
# 同方向两圈合格后，允许在直道小步提速
& $py tools/coach.py train --direction A --start 250 --cap 430 --laps 11
& $py tools/coach.py review
```

每轮都有时限，必须现场按键发车。前台脚本负责心跳和逐档批准。另一终端可用 `live` 查看或 `stop` 请求停车，车端另有约 1.25 秒心跳超时。人在现场看轮胎和十字，软件无法独立判定压线。现场确认所选圈合格后才能按手册接受候选，保存仍需车上按键。断电前先取回记录。

## 有线调试和复盘

把 COM7 换成确认过的端口。默认 USART1 为 115200 8N1。串口不等于 SWD。`tools/pit.py` 默认使用本工程的 `lab/`，工作台、命令行和其他 Agent 进程应共用相同的绝对路径。

```powershell
$env:LOOPTRIAL_HOME = Join-Path $PWD "lab"
& $py tools/pit.py status COM7
& $py tools/pit.py image COM7
& $py tools/pit.py studio
# 完成一轮后保持小车供电，重新接好串口，在另一终端运行
& $py tools/pit.py collect COM7 --note "A 方向，低速基线"
```

取回的波形和原始记录在 `lab/runs/`，诊断、停车图与 C 算法复算结果在 `lab/pit/`。最近一段波形只在板端 RAM 里，**断电、复位或下一次正式起跑前先取回**。停车后打开 `4 LINK` 才能经 USART1 改九项临时参数。没有远程发车和写 Flash 命令。

## 从公开仓库构建

核心算法、仿真和调车工具可直接获取。板级库、原始比赛资料、用户数据、生成的 Keil 工程和链接固件留在本地。固件构建需要合法持有匹配的 `考核模板.zip`，示例将原包放在本地的 `local/` 下，导入器先核对 SHA-256。模板变更时应重新核对时钟、引脚、缓冲区和驱动接口。

建议使用 Windows x64 和 Python 3.12。构建与烧录脚本只需 Python 3.11 以上的标准库，仿真锁定的 NumPy 要求 Python 3.12 或更高版本。主机测试需要原生 GCC。固件使用 Arm GNU Toolchain 或 Keil µVision 5、Arm Compiler 5.06 update 7、STM32F4xx_DFP 1.0.8。两条路径复用同一套 C 文件和 SPL。使用 Keil 请把项目放在短的纯英文路径下。实测旧版 µVision 在部分 Windows 语言设置下遇到中文工程路径会返回状态 15，未生成构建日志。将工具放上 PATH，或使用脚本能识别的本机安装目录。

```powershell
python -m venv .venv
$py = ".\.venv\Scripts\python.exe"
& $py tools/check.py --host-only
& $py -m pip install -r requirements-test.txt
& $py -m pip install https://github.com/yuheng-null/LoopTrial/releases/download/v0.4.0/looptrial-0.4.0-py3-none-any.whl
& $py tools/board.py ".\local\考核模板.zip"
& $py tools/build.py --sensor 5640
& $py tools/keil.py --sensor 5640
& $py tools/check.py --full --workers 6
```

- 首次导入会生成随机密钥 `local/carcheck.key` 和用于编译的 `bsp/MY/cc_pair.h`。两份文件和固件必须配套，只在队内保管，勿上传或公开已编译固件。从 0.1 升级请重新传入 ZIP，以更新相机启动诊断。
- `tools/board.py` 导入板级库并生成 `Project/CarCheck.uvprojx`。已有 `bsp/` 时不带 ZIP 参数可重生工程。生成器会覆盖工程文件，持久改动写进生成器。
- `tools/build.py` 生成 `dist/` 下的 GNU BIN、HEX、ELF 和摘要。`tools/keil.py` 单独重建 Keil 目标，输出在 `Project/Objects_5640/`，不会更新 `dist/`。有多个 Keil 时可设置 `UV4` 环境变量指向 `UV4.exe`。
- 不带 `--sensor` 时构建脚本也会生成独立 OV7670 兼容目标。实际使用 OV5640 时只选 `CarCheck_OV5640`。没有自动传感器切换。
- 新增或删除 `core/`、`firmware/` 中的 C 文件后，运行 `tools/board.py` 刷新 Keil 源文件清单。更换编译器后先在架空状态重测。

## 赛道画板与复盘

[离线模拟器](https://github.com/yuheng-null/CarCheck/releases/download/v0.2.0/CarCheck-Simulator.html) 是一个独立 HTML 文件，不连接车辆。用 Edge 或 Chrome 打开即可。

1. 先点“跑完本圈”。连续模式从第一次离开十字后计时，每圈再通过两次十字。连续跑两圈才可能提速，换速圈单独标出。切到“单圈”可试固定速度和不含十字的路线。
2. 点“最小余量”回看最靠近边缘的时刻。局部图标出测距点和相应边界，右边是当时 C 算法接收的模拟画面与边缘点。该距离只在模型里可见。
3. 在“参数”里改变赛道宽度、蓝牙往返时间、每米计数、图像延迟或电机响应。点“绘制赛道”可拖动控制点、设起点、输入实测周长缩放，也能从空白开始。关页前导出中心线 CSV，下次可重新载入。实测周长请沿中心线测量。
4. 有训练记录后，点“对照训练记录”，选择本机 `lab/training/编号/result.json`。程序只选已完成的两圈合格候选。确认模型行驶方向和赛道尺寸，再跑单圈。上方会显示记录均值、模拟圈时与差值。详见[参数与计时口径](docs/蓝牙调车.md#把训练记录带回模拟器)。

命令行复算需要当前工程可信构建的 `dist/CarCheck-Simulator.html` 和 Node.js。以下命令只读本地记录，输出 JSON。换方向加 `--reverse`，使用自绘赛道加 `--track course.csv --width 0.45`，宽度单位为米。

```powershell
node tools/compare.cjs "lab/training/编号/result.json"
```

## 重建离线模拟器

安装上面的 Python 依赖和 LoopTrial wheel 后，使用 Zig 0.14.1 与 Node.js。无需板包、摄像头或配对密钥。`sim/index.html` 是构建模板，要打开的是生成的单文件。

```powershell
& $py tools/simulator.py --cc zig
node tests/simulator.cjs dist/CarCheck-Simulator.html build/virtual.json
& $py tools/check.py --host-only --training --link --workers 4
```

手绘的中心线来自场地照片估算，宽 45 cm、长约 24.36 m。真车参数和场地可能不同。可以从模拟器导出中心线，再按现场测量修改两列米制坐标并重新载入。浏览器版通过 LoopTrial 复用 [雷霆之车](https://github.com/18439114865a-beep/leitingzhiche/tree/a7237f925f43aabab47ce10a30241184779a3b5d) 的 MIT 授权差速模型和噪声函数，原许可附在离线页面内。摄像头投影、赛道、车端算法和训练流程见[验证记录](docs/验证.md)。

## 控制链路

`core/lane.c` 使用 25 条水平扫描线和灰度直方图，在宽白色路面上找两条边界，估计近、中、远处的中线。遇到十字时根据入口和对侧的成对边缘保持直行。`core/drive.c` 在 5 ms 定时中断中管理转向与状态，每 10 ms 计算两轮速度 PI，保留小数目标，限制起步斜率和饱和。`core/panel.c` 处理车上操作。`firmware/` 负责外设、屏幕、异常处理和串口。`core/telemetry.c` 保存记录与画面。现场换算法时可先用 `tools/replay.py` 在停车帧上回放，再跑闭环仿真。

本仓库未附加通用再许可条款。板级依赖和第三方工具沿用各自的授权。未经允许不要上传模板、原始图纸、队友仓库、备份或现场数据。
