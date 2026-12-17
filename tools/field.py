"""Trackside text menu. All operations go through the supervised CLI."""
import os
from pathlib import Path
import sys

import coach

MENU = """
CarCheck    OV5640  /  BD-BT26  /  西海岸 PVC
  1  停车检查与取图       2  只验轮和标定       3  首跑两秒
  4  低速两圈             5  逐档提速           6  本机实时摘要
  7  请求停车             8  复盘最近试跑       9  确认并等待车上保存
  C  取回最后一段         D  切换方向标签       0  退出
"""
OPERATIONS = {"1":"check --scan", "2":"setup", "3":"short --seconds 2",
              "4":"train --start 250 --cap 250 --laps 2",
              "5":"train --start 250 --cap 430 --laps 11",
              "6":"live", "7":"stop", "8":"review", "C":"collect"}


def explain(report):
    print(f'记录 {report["id"]}   方向 {report["direction"]}   {report["stop"]}')
    link=report["link"]
    print(f'通信往返 P95 {link["p95_ms"]} ms，峰值 {link["peak_ms"]} ms')
    if report["laps"]:
        print(" 圈     目标速度     圈时     P95    判断")
        for row in report["laps"]:
            print(f'{row["lap"]:3}   {row["target_mm_s"]:4} mm/s  {row["seconds"]:7.2f}s'
                  f'  {row["p95_px"]:2} px  {row["decision"]}')
    r=report["result"]
    if r["saved"]:
        print('本次候选已在车上保存。')
    elif r["check_laps"]:
        a,b=r["check_laps"]
        print(f'候选 {r["candidate_mm_s"]} mm/s，均值 {r["mean_s"]:.2f} s。'
              f'请复核第 {a}、{b} 圈轮胎和十字。')
    else:
        print("本次没有可采用的两圈记录。")
    if report["archive_error"]:
        print("行驶记录下载未完成，请保持供电。",report["archive_error"])


def perform(choice,direction):
    def execute(*args):
        return coach.run(coach.arguments(list(args)))
    if choice=="9":
        report=execute("review")
        explain(report)
        if not report["result"]["check_laps"] or report["result"]["saved"]:
            return
        confirm=input("已目视确认两圈均未越线、十字直行且没有抄近路，才输入上面完整编号。回车取消\n> ").strip()
        if confirm!=report["id"]:
            print("已取消，没有改写参数。")
            return
        result=execute("accept",confirm,"--clear-run")
        if result["saved"]:
            print("板端报告保存成功。请复核单圈。")
        return
    if choice not in OPERATIONS:
        print("请按菜单选择。")
        return
    args=OPERATIONS[choice].split()
    action=args[0]
    if action in ("short","train"):
        args.extend(["--direction",direction])
    result=execute(*args)
    if action=="check":
        setup=result["setup"]
        print(f'{setup["sensor"]}，每米 {setup["panel"]["counts_per_m"]} 计数，'
              f'帧率 {setup["diagnostics"]["fps"]}，偏差 {setup["sample"]["error"]} px，'
              f'质量 {setup["sample"]["quality"]}%')
        print("往返耗时 ms",result["link"]["roundtrips_ms"])
        print("通信检查通过。" if result["link"]["ready"] else "通信偏慢，停止试跑准备。")
        print("停车画面",Path(result["scan"]["folder"])/"scan.png")
    elif action=="setup":
        print("已完成标定，每米计数",result["panel"]["counts_per_m"],"。尚未保存。")
    elif action in ("short","train"):
        explain(execute("review",result["id"]))
    elif action=="review":
        explain(result)
    elif action=="live":
        if result["status"]=="idle":
            print("本机尚无监督记录。先选 1 做停车检查，再按现场卡做准备。")
            return
        label={"active":"监督进程在运行","closed":"流程已结束","interrupted":"流程中断，请立即现场确认停车"}
        print("记录",result["id"],label[result["status"]])
        s=result["state"]
        if s is None:
            print("尚无行驶摘要。请看主窗口的现场提示。")
            return
        if not result["fresh"]:
            print("仅供回看，不能用这条记录判断车辆当前状态。")
        age=result["age_s"]
        print(f'最近记录距今 {age:.1f} 秒' if age>=0 else "电脑时间有变化，请核对时钟。")
        print(f'{s["mode_name"]} · {s["road_name"]} · 过十字 {s["gates"]} 次 · 已完成 {s["laps"]} 圈')
        print(f'偏差 {s["error"]} px · 质量 {s["quality"]}% · 停车原因 {coach.STOP.get(s["stop_name"],s["stop_name"])}')
    elif action=="stop":
        print("已请求停车，请立即现场核实。",result.get("stop_name",""))
    elif action=="collect":
        print("记录已取回，编号",result["id"])


def main():
    os.environ.setdefault("LOOPTRIAL_HOME",str(coach.ROOT/"lab"))
    os.environ.setdefault("LOOPTRIAL_CAR_KEY",str(coach.ROOT/"local/carcheck.key"))
    direction="A"
    print("现场有人看护，发车前清空场地。按车上任意键停车，严禁追车抓轮。")
    print("先断电核对 H1 和 H3。模块使用四根跳线，勿直插。详见 docs/现场卡.html。")
    while True:
        print(MENU)
        try:
            choice=input(f"方向标签 {direction}，摆车决定实际朝向。请选择 > ").strip().upper()
            if choice=="0":
                return 0
            if choice=="D":
                direction="B" if direction=="A" else "A"
                continue
            perform(choice,direction)
        except (KeyboardInterrupt,EOFError):
            print("\n已中断。若车辆在动，请立即确认停车。")
            return 130
        except coach.Timeout:
            print("当前已有训练进程。用 6 查看或 7 请求停车。")
        except coach.ERRORS as exc:
            print("未完成。",exc)


if __name__=="__main__":
    sys.exit(main())
