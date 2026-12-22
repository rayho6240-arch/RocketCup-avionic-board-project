# MCU + TOP 合板自動擺放實驗（FM + SA）

把 `Second_layer_MCU` 與 `top_layer` 兩塊 68×68 板併成**一塊** 68×68。原始板全程唯讀，所有輸出都在這個資料夾。

| 步驟 | 腳本 | 執行環境 | 產出 |
|---|---|---|---|
| 1 併元件 | `01_build_merged.py` | KiCad python | `MCU_TOP_unplaced.kicad_pcb`（TOP 位號 +100，見 `top_refmap.json`；清掉舊走線/銅區；移除連結用 JST） |
| 2 抽模型 | `02_extract_model.py` | KiCad python | `model.json`（每元件 8 種狀態的焊盤偏移 + courtyard） |
| 3 FM + SA | `03_place_fm_sa.py` | 一般 python3 | `placement.json` |
| 4 看圖 | `04_render_svg.py` | 一般 python3 | `placement.svg` |
| 5 寫回 | `05_apply_to_kicad.py` | KiCad python | `MCU_TOP_placed.kicad_pcb` |

KiCad python：`/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3`

```bash
python3 03_place_fm_sa.py --moves 2500000 --runs 8 --seed 11   # 8 核約 4 分鐘
```

## 目前狀態
- 只做到**擺放**；尚未繞線（約 320 條飛線）、內層平面 / 銅區 / 天線 keepout 都還沒重建。
- KiCad DRC：courtyard 重疊 0、板邊 / 孔洞違規 0（僅剩絲印外觀警告）。
- 磁力計 MMC5983 與蜂鳴器間距 ≥ 24.9 mm、與 SD / 按鍵 ≥ 10 mm。
- HPWL 與人工佈局比較僅供參考（人工是兩塊板分開量，且含連結用連接器的繞路）。
