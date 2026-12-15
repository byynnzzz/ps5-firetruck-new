"""消防車｜手把斷線檢查。使用 ESP32 的 USB 序列埠，不寫入板子。"""

import argparse
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("port", help="ESP32 序列埠，例如 COM5 或 /dev/cu.usbserial-0001")
args = parser.parse_args()
print("USB 接入前請斷開 ESP32 外部 VIN 供電。開啟序列埠可能重啟控制器。")
records = Path(__file__).resolve().parent / "records"
records.mkdir(exist_ok=True)
import datetime
import os
import re
import time
from pathlib import Path

import serial


def decode(line):
    if "brownout" in line.lower():
        return "ESP32 偵測到欠壓"
    if "rst:0x" in line:
        return "ESP32 啟動紀錄 " + line[line.index("rst:0x") :][:85]
    if "Guru Meditation" in line or "abort()" in line:
        return "ESP32 異常 " + line[:100]
    if "PIC console ready" in line:
        return "PIC 開機訊息"
    if "firetruck: init" in line:
        return "ESP32 程式啟動"
    for name in ("手把已連線", "手把就緒", "手把已斷線"):
        if name in line:
            return "ESP32 藍牙｜" + name
    if "NFC:" in line and "卡號" not in line:
        return line[line.index("NFC:") :][:90]
    if "PIC: S " in line:
        fields = dict(re.findall(r"(\w+)=(-?\d+)", line.split("PIC: S ")[-1]))
        if "pad" not in fields or "ul" not in fields:
            return "PIC 狀態不完整"
        return (
            "PIC｜手把 "
            + fields["pad"]
            + "  解鎖 "
            + fields["ul"]
            + "  通訊錯誤累計 "
            + fields.get("bad", "?")
        )
    if "rx=" in line and "f1=" in line and "x=" in line:
        return "收到手把資料"


print(
    "唯讀監看。先斷開 ESP32 外部 VIN 正極，才能插 USB。履帶架空、搖桿回中。Ctrl+C 離開。"
)
print("開啟序列埠時可能重啟 ESP32，請等開機完成再試。PIC 欄位 1 為是，0 為否。")
s = serial.Serial(
    None, 115200, timeout=0.5, exclusive=(True if os.name == "posix" else None)
)
s.dtr = s.rts = False
s.port = args.port
try:
    s.open()
    with open(records / "手把斷線檢查.log", "a", buffering=1) as f:

        def emit(msg):
            line = (
                datetime.datetime.now().isoformat(timespec="milliseconds") + "  " + msg
            )
            print(line)
            print(line, file=f)

        emit("開始監看")
        pic = last = time.monotonic()
        pad = 0
        while True:
            msg = decode(s.readline().decode(errors="replace").strip())
            now = time.monotonic()
            if msg == "收到手把資料":
                if now - pad < 1:
                    msg = None
                else:
                    pad = now
            if msg and msg.startswith("PIC｜"):
                pic = now
            if msg:
                emit(msg)
            if now - last > 6:
                if now - pic > 6:
                    emit("六秒未收到完整 PIC 狀態。請保持搖桿回中。")
                last = now
except KeyboardInterrupt:
    print("監看結束")
except serial.SerialException as ex:
    print("無法讀取序列埠，可能未連接或有其他監看程式開啟。", ex)
finally:
    s.close()
