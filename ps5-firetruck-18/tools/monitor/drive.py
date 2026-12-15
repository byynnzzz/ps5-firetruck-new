"""消防車｜3V水泵與履帶監看。使用 ESP32 的 USB 序列埠，不寫入板子。"""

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
print("火警消失後，程式仍會維持約 3 秒的水泵輸出。")


def stamp():
    return datetime.datetime.now().strftime("%H:%M:%S")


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
    ):

        def emit(t):
            t = stamp() + "  " + t
            print(t)
            print(t, file=out)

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
            if "PIC: S " in line:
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
                    emit(
                        f"{status}  檔 {v['g']}  左 {v['l']:+4}  右 {v['r']:+4}  火焰 {v['fl']:4}  火警 {v['fi']}  倒車阻擋 {v['stop']}  測距 {v['d']}  錯誤 {v['bad']}  雲台 {v['ag']}°"
                    )
                else:
                    emit("PIC 資料不完整，暫停試車。")
            elif "PIC console ready" in line or "rst:0x" in line:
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
