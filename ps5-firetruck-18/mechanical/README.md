# 車體與 3D 列印

[下載六盤 3MF](plates-3mf.zip) · [底板 OpenSCAD](plate.scad) · [履帶輪組產生器](generate_track_kit.py)

這是平直履帶底盤的設計資料。原型也可使用購入的 70168，已買整組齒輪箱可略過其試印零件。列印版與市售零件的配合、公差及耐用度仍須試裝。

| 盤 | 零件 | 重複次數 |
|---|---|---:|
| 01 | G1 兩種尺寸各 2 顆、G2 冠齒輪、孔徑規與兩節試配履帶 | 1 |
| 02 | 70168 類型齒輪箱外殼 3 件 | 1 |
| 03 | 其餘 7 顆傳動齒輪與箱內軸件 | 1 |
| 04 | 後驅動輪 2、前惰輪 2、支撐輪 8 | 1 |
| 05 | 單側 52 節履帶 | 2 |
| 06 | 250 × 140 × 4 mm 萬用底板 | 1 |

全套共 7 盤次。單位為毫米，切片保持 100%，依機台確認可用範圍。兩側各四個支撐輪，設計中心距 210 mm，沿車長每 42 mm 一個輪位。G1 兩款均為 8 齒、孔徑 2 mm，外徑 5.50 或 5.70 mm，試配後裝同款一對。另備兩顆 FA-130、軸、銷、螺絲與固定件。履帶產生器使用 numpy、trimesh 和 manifold3d，輸出為個別 STL。

### 模型來源

- 齒輪箱改編自 TechFK 的 [Tamiya Gearbox](https://www.thingiverse.com/thing:3326081)，原作者採 [Creative Commons Attribution](TechFK-LICENSE.txt)。此處選取零件、轉檔並分盤排列。
- G1 改編自 mieczotronix 的 [8t spur gear for 2mm shaft 130 DC motor](https://www.thingiverse.com/thing:4752625)，依 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) 轉為 3MF 並重新排版。
- 履帶與萬用板為專題自訂尺寸。70100、70098 為設計參照，列印件未經原廠認證。
