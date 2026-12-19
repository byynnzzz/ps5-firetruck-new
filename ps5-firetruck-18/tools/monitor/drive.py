"""消防車｜水泵、履帶與自動尋火監看。使用 ESP32 的 USB 序列埠，不寫入板子。"""

import argparse
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("port", help="ESP32 序列埠，例如 COM5 或 /dev/cu.usbserial-0001")
args = parser.parse_args()
print("USB 接入前請斷開 ESP32 外部 VIN 供電。開啟序列埠可能重啟控制器。")
records = Path(__file__).resolve().parent / "records"
records.mkdir(exist_ok=True)
import csv
import datetime
import os
import re
import time

import serial

port = args.port
s = serial.Serial(
    None, 115200, timeout=0.5, exclusive=(True if os.name == "posix" else None)
)
s.dtr = s.rts = False
s.port = port
print("3 V 試車 ｜ 唯讀監看，Ctrl+C 結束。履帶架空，出水口對著容器。")
print("左右是 PIC 指令，火警是觸發訊號。電壓、實際轉動和水流需現場確認。")
print("一般火警解除後會延續噴水約 3 秒。自動尋火另有噴水和複查流程。")
print("自動尋火紀錄存於", records / "自動尋火紀錄.csv")


def stamp():
    return datetime.datetime.now().strftime("%H:%M:%S")


# AF 使用獨立一行，避免超過 ESP32 的接收長度。S 的 fs 是前進停車鎖，
# 只有 AF 的 fs 是火焰強度。分開記錄也能保留原始試車 CSV 的欄位。
auto_states = (
    "未啟動", "起點前掃", "起點迴轉", "起點後掃", "螺旋轉彎",
    "停車掃描", "前進一格", "對準火源", "接近火源", "局部複掃",
    "噴水", "複查火源", "搜尋完成", "未找到", "失敗",
    "轉向起點", "直線返航", "恢復朝向", "返航完成", "後牆校正",
    "轉向側牆", "側牆校正", "轉回後牆", "後牆複測", "前往搜尋中心",
    "返航對後牆", "修正 X", "返航轉側牆", "修正 Y", "返航轉正", "已中止",
)
auto_keys = "as lg st bg fs fa sp px py hd hm sv tl tr dry e0 e1".split()
mode_names = {1: "自動乾跑", 0: "自動實車"}


def read_auto(line):
    match = re.search(r"(?:^|\s)(AF|HOME)\s+(.+)$", line)
    if not match:
        return None
    kind, fields = match.groups()
    values = {k: int(x) for k, x in re.findall(r"\b(\w+)=(-?\d{1,6})(?=\s|$)", fields)}
    required = ("as", "lg", "st", "bg", "fs", "fa", "sp") if kind == "AF" else ("e0", "e1")
    if not all(k in values for k in required):
        return None
    return kind, values


def auto_label(kind, values):
    if kind == "HOME":
        return "返航誤差"
    state = values["as"]
    if 0 <= state < len(auto_states):
        return auto_states[state]
    return f"未知狀態 {state}"


def auto_message(kind, values, label):
    mode = mode_names.get(values.get("dry"), "自動模式未回報")
    text = f"[{mode}] {label}"
    if kind == "HOME":
        def error(value):
            return f"{value} cm" if value >= 0 else "無有效量測"
        text += f"　修正前 {error(values['e0'])}　修正後 {error(values['e1'])}"
    else:
        text += (
            f"　段 {values['lg']}  站 {values['st']}  背景 {values['bg']}"
            f"  強度 {values['fs']}  角度 {values['fa']}°  噴水次數 {values['sp']}"
        )
        if all(k in values for k in ("px", "py", "hd")):
            text += f"  推算 ({values['px']}, {values['py']}) cm  朝向 {values['hd']}°"
        if "hm" in values:
            text += f"  返航距離 {values['hm']} cm"
    if all(k in values for k in ("sv", "tl", "tr")):
        text += f"  估速 {values['sv']/10:.1f} cm/s  左右轉 90° {values['tl']}/{values['tr']} ms"
    return text


keys = "pad ul arm g l r fl fi stop d bad ag".split()
try:
    s.open()
    with (
        open(records / "3V試車監看.log", "a", buffering=1) as out,
        open(
            records / "3V試車紀錄.csv",
            "a",
            encoding="utf-8-sig",
            newline="",
            buffering=1,
        ) as f,
        open(
            records / "自動尋火紀錄.csv",
            "a",
            encoding="utf-8-sig",
            newline="",
            buffering=1,
        ) as auto_file,
    ):

        def emit(t):
            t = stamp() + "  " + t
            print(t)
            print(t, file=out)

        auto_writer = csv.writer(auto_file)
        if not auto_file.tell():
            auto_writer.writerow(["時間", "訊息", "階段", *auto_keys])
        current_dry = None
        w = csv.writer(f)
        if not f.tell():
            w.writerow(
                [
                    "時間",
                    "手把連線",
                    "解鎖",
                    "允許行駛",
                    "檔位",
                    "左指令",
                    "右指令",
                    "火焰感測值",
                    "火警",
                    "倒車阻擋",
                    "距離碼",
                    "通訊錯誤",
                    "雲台角度指令",
                ]
            )
        emit("已開啟 " + port + "，等待 PIC。")
        last = time.monotonic()
        info = 0
        while True:
            raw = s.readline()
            info += len(raw)
            line = raw.decode(errors="replace").strip()
            event = read_auto(line)
            if event:
                kind, values = event
                if kind == "AF":
                    current_dry = values.get("dry")
                elif current_dry is not None:
                    values.setdefault("dry", current_dry)
                label = auto_label(kind, values)
                auto_writer.writerow([
                    datetime.datetime.now().isoformat(timespec="milliseconds"), kind, label,
                    *(values.get(k, "") for k in auto_keys),
                ])
                emit(auto_message(kind, values, label))
            elif "PIC: S " in line:
                v = {
                    k: int(z)
                    for k, z in re.findall(r"(\w+)=(-?\d+)", line.split("PIC: S ")[-1])
                }
                if (
                    all(k in v for k in keys)
                    and 1 <= v["g"] <= 3
                    and max(abs(v["l"]), abs(v["r"])) <= 100
                ):
                    last = time.monotonic()
                    info = 0
                    w.writerow(
                        [datetime.datetime.now().isoformat(timespec="seconds")]
                        + [v[k] for k in keys]
                    )
                    status = (
                        "等 PS 鍵"
                        if not v["pad"]
                        else "已鎖定"
                        if not v["ul"]
                        else "搖桿回中"
                        if not v["arm"]
                        else "已解鎖"
                    )
                    pump = {0: "關閉", 1: "手動", 2: "自動"}.get(v.get("pm"), "未回報")
                    emit(
                        f"{status}  檔 {v['g']}  左 {v['l']:+4}  右 {v['r']:+4}  火焰 {v['fl']:4}  火警 {v['fi']}  水泵{pump}  倒車阻擋 {v['stop']}  測距 {v['d']}  錯誤 {v['bad']}  雲台 {v['ag']}°"
                    )
                else:
                    emit("PIC 資料不完整，暫停試車。")
            elif "PIC console ready" in line or "rst:0x" in line:
                current_dry = None
                emit("控制器啟動，請保持搖桿回中。")
            elif "NFC: 解鎖" in line or "NFC: 上鎖" in line:
                emit("刷卡狀態已變更，等待 PIC 確認。")
            elif (
                "x=" in line
                and "rx=" in line
                and "f1=" in line
                and re.search(r"x= *-?\d+ y= *-?\d+", line)
            ):
                x, y = re.search(r"x= *(-?\d+) y= *(-?\d+)", line).groups()
                if int(x) or int(y):
                    emit("手把左搖桿 X=" + x + " Y=" + y)
            if time.monotonic() - last > 6:
                emit("6 秒無完整 PIC 回報，收到 " + str(info) + " bytes。請放開搖桿。")
                last = time.monotonic()
                info = 0
except KeyboardInterrupt:
    print("已停止監看。")
except serial.SerialException as e:
    print("串列埠已斷開或占用。", e)
finally:
    s.close()
