"""測試 drive.py 的 S / AF / HOME 封包，使用模擬串列埠。"""
import csv
import io
import runpy
import shutil
import sys
import tempfile
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

folder = Path(__file__).resolve().parent
source = Path(sys.argv[1]) if len(sys.argv) > 1 else folder / 'monitor/drive.py'


class Serial:
    def __init__(self, *args, **kwargs):
        self.lines = iter((
            "PIC console ready",
            "PIC: S ul=1 pad=1 arm=1 g=2 l=47 r=-24 fi=0 fl=1000 fs=1 stop=0 d=11 bad=0 ag=92 pm=0",
            "AF as=12 lg=2 st=1 bg=1002 fs=1 fa=90",  # 缺 sp
            "HOME e0=8",  # 缺 e1
            "AF as=8 lg=1 st=3 bg=1000 fs=209 fa=84 sp=0 px=-7 py=10 hd=315 hm=18 sv=245 tl=816 tr=812 dry=1",
            "PIC: AF as=16 lg=4 st=10 bg=998 fs=14 fa=86 sp=2 dry=1",
            "HOME e0=8 e1=2 sv=250 tl=810 tr=830",
            "AF as=30 lg=0 st=0 bg=986 fs=15 fa=90 sp=0 dry=0",
            "rst:0x1",
            "HOME e0=-1 e1=-1",
        ))

    def readline(self):
        try:
            return (next(self.lines) + "\r\n").encode()
        except StopIteration:
            raise KeyboardInterrupt

    def open(self):
        assert not self.dtr and not self.rts

    def close(self):
        pass


with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp, 'drive.py')
    shutil.copyfile(source, path)
    console = io.StringIO()
    with patch.dict(sys.modules, {"serial": SimpleNamespace(Serial=Serial)}), patch.object(
        sys, "argv", [str(path), "mock"]
    ), redirect_stdout(console):
        for _ in range(2):
            runpy.run_path(str(path), run_name="__main__")

    def records(name):
        with Path(tmp, "records", name).open(encoding="utf-8-sig", newline="") as f:
            return list(csv.DictReader(f))

    old = records("3V試車紀錄.csv")
    assert len(old) == 2 and len(old[0]) == 13
    assert old[0]["火焰感測值"] == "1000" and old[1]["右指令"] == "-24"
    rows = records("自動尋火紀錄.csv")
    assert len(rows) == 10 and len(rows[0]) == 20
    assert rows[0]["階段"] == "接近火源" and rows[0]["fs"] == "209" and rows[0]["px"] == "-7"
    assert rows[0]["dry"] == "1" and rows[0]["tr"] == "812" and rows[0]["sv"] == "245"
    assert rows[1]["階段"] == "直線返航" and rows[1]["px"] == ""
    assert rows[2]["訊息"] == "HOME" and rows[2]["e1"] == "2" and rows[2]["dry"] == "1"
    assert rows[3]["階段"] == "已中止" and rows[3]["dry"] == "0"
    assert rows[4]["dry"] == "" and rows[4]["e1"] == "-1"
    assert "無有效量測" in console.getvalue() and "24.5 cm/s" in console.getvalue()
    print("PASS S/AF/HOME, UTF-8 CSV append, signed coordinates, dry flag, malformed lines, reset")
