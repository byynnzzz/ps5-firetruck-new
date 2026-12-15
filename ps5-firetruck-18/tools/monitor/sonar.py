"""消防車｜超音波測距。使用 ESP32 的 USB 序列埠，不寫入板子。"""

import argparse

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("port", help="ESP32 序列埠，例如 COM5 或 /dev/cu.usbserial-0001")
args = parser.parse_args()
print("USB 接入前請斷開 ESP32 外部 VIN 供電。開啟序列埠可能重啟控制器。")
import datetime
import os
import re
import time

import serial

print("HY-SRF05  ｜  距離監看    每約 2 秒顯示一次    Ctrl+C 結束")
print("將平整硬紙板正對兩顆圓頭，前後移動。量距不需要連手把。")
s = serial.Serial(
    None, 115200, timeout=0.5, exclusive=(True if os.name == "posix" else None)
)
s.dtr = s.rts = False
s.port = args.port
try:
    s.open()
    last = time.monotonic()
    while True:
        line = s.readline().decode(errors="ignore").strip()
        if line.startswith("PIC: S "):
            vals = dict(re.findall(r"(\w+)=(-?\d+)", line))
            if "d" in vals:
                d = int(vals["d"])
                msg = {0: "未收到回波起始訊號", 999: "回波逾時或超出範圍"}.get(
                    d, f"{d:3} cm"
                )
                st = (
                    datetime.datetime.now().strftime("%H:%M:%S")
                    + "    "
                    + msg
                    + "    "
                    + dict(enumerate(["靜音", "慢", "中", "快", "連續"])).get(
                        int(vals.get("rad", 0)), "未知"
                    )
                    + "    "
                    + ("已解鎖" if vals.get("ul") == "1" else "已上鎖")
                )
                print(st)
                last = time.monotonic()
                if os.getenv("SONAR_TEST_LOG"):
                    with open(os.environ["SONAR_TEST_LOG"], "a") as f:
                        print(st, file=f)
        if time.monotonic() - last > 8:
            print("等待 PIC 回傳距離，請確認 PIC 已供電及 UART 接線。")
            last = time.monotonic()
except KeyboardInterrupt:
    print("監看結束。")
except serial.SerialException as error:
    print("序列埠已斷開或被占用。", error)
finally:
    s.close()
