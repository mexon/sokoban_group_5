# Vision-Based Sokoban 建置內容與工作說明

本文件整理目前在 `hackathon/` 中實際完成與建置的系統模組、程式改良、介面格式與執行流程，供組內對接、實機測試與期末報告使用。

---

## 一、系統目標與負責範圍

本系統對應 **3×4 格（`cols=4, rows=5` 個交叉點）** 的無標記黑線場地，主要負責兩大核心任務：

1. **電腦視覺系統（`hackathon/field/`）**：偵測場地格線座標、任意顏色瓶蓋／圓柱位置，以及貼有 AprilTag 的機器人位置與朝向，並輸出統一格式的 JSON 狀態檔。
2. **路徑規劃與 Pocketbot 控制（`hackathon/pocketbot/`）**：根據視覺輸出的場地狀態與目標位置自動解出可行路徑，轉換為小車可執行的動作指令與紅外線（IR）同步訊號，編譯並燒錄進 Pocketbot。

---

## 二、目前已建置的內容與改良重點

### 1. 視覺系統（`hackathon/field/`）

所有視覺腳本已依執行順序重新命名，並將視覺化檢查圖與狀態檔統一輸出至 `field/output/`：

| 檔案 | 功能與建置重點 |
|---|---|
| `step1_field_setup.py` | **步驟 1 — 場地校正**：預設改為**手動點擊場地四個角落**（左上 → 右上 → 右下 → 左下）直接計算影像到俯視圖的單應性矩陣 $H$；點完四點即時將 5×4 格線反投影回原圖預覽對齊結果，支援大圖視窗自動縮放、`--corners` 直接帶入座標、`--auto` 自動偵測備案，以及選用 `calib/camera.npz` 鏡頭去變形。輸出 `field.npz`、`output/step1_detected.jpg`、`output/step1_topdown.jpg`。 |
| `grid_auto_detect.py` | **自動格線偵測模組**：提供 `--auto` 模式自動偵測紙張與黑線交叉點（獨立執行時輸出 `output/auto_detected.jpg`、`output/auto_topdown.jpg`）。 |
| `step2_cap_detect.py` | **步驟 2 — 瓶蓋／圓柱偵測**：透過與空場地俯視基準圖 `ref` 相減偵測物件。新增 `--pick`（手動點四角）與 `--realign`（自動對齊）跨機位模式，搭配 `crop_margin=25` 裁切紙張外圍膠帶與桌面雜訊，並將 `MAX_ASPECT` 調整為 `1.8` 以同時支援瓶蓋與斜拍圓柱。輸出 `output/step2_caps.jpg`、`output/step2_mask.jpg`。 |
| `step3_robot_track.py` | **步驟 3 — 機器人追蹤**：偵測機器人頂部的 AprilTag（`tag36h11`），計算格子座標 `(gx, gy)` 與車頭朝向 `heading`（支援輸入 `CELL_MM` 與標籤高度做視差修正）。 |
| `run_vision.py` | **主整合程式**：串接鏡頭去變形 → 機器人追蹤 → 瓶蓋偵測（避開機器人區域），即時／單張輸出 `output/vision_result.jpg` 與 **`output/state.json`**（內含 `cols`、`rows`、`robots`、`caps`）。 |
| `calib/step1_capture.py` / `calib/step2_calibrate.py` | **鏡頭校正（選用）**：拍攝棋盤格並計算相機內參 `K` 與畸變係數 `dist` 存為 `calib/camera.npz`。若現場鏡頭無明顯廣角畸變可跳過，程式會自動忽略。 |

### 2. 路徑規劃與 Pocketbot 韌體（`hackathon/pocketbot/`）

| 檔案 | 功能與建置重點 |
|---|---|
| `solve_plan.py` | **A\* 路徑規劃器（Solver）**：針對 `cols=4, rows=5` 場地計算 1～3 台 Pocketbot 的最短可行步驟。內建與車上韌體一致的**邊界 180° 禁轉檢查**（迴轉時右手邊必須有黑線可數）、**非目標角落死局剪枝**，並在多車切換動作時自動插入 `sigK` / `waitK` 紅外線同步指令。支援 `--state` 讀取 `state.json` 並以 `--out` 輸出 `plan.json`。 |
| `make_plan.py` | **路徑轉換與模擬**：新增 `--cols` / `--rows`（預設 `4, 5`）與 `--plan plan.json` 直接讀取模式，模擬檢查無撞車、無出界、無禁轉後寫入 `src/programs/plan.h`，並可搭配 `--flash` 直接編譯燒錄。 |
| `setup_firmware.py` / `src/` | **韌體整合**：已取得 `midnightmake/pocket-bot-downloads` 廠商 `firmware/src`，並將 `sokoban.c`、`sokoban.h`、`plan.h` 整合進 `src/programs/`，將開機選單程式 1 替換為 Sokoban 模式。 |
| `build.py` | **編譯與燒錄**：呼叫 `avr-gcc`、`avr-objcopy` 與 `avrdude` 產生 `pocket-bot.hex` 並透過 ISP 燒錄進 ATmega328P。 |
| `read_spinlog.py` | **EEPROM 除錯工具**：讀回小車記錄的線感測器原始讀值並繪圖，供實車調參使用。 |

---

## 三、全系統 JSON 串接與標準執行流程

1. **場地校正（固定相機後執行一次）**：
   ```bash
   python hackathon/field/step1_field_setup.py --cam 0
   ```
2. **視覺偵測並產出 `state.json`**：
   ```bash
   python hackathon/field/run_vision.py 照片.jpg
   # 輸出：hackathon/field/output/state.json
   ```
3. **自動路徑規劃並產出 `plan.json`**：
   ```bash
   cd hackathon/pocketbot
   python solve_plan.py --state ../field/output/state.json --goals "1,0 2,0" --out plan.json
   ```
4. **模擬檢查並燒錄進各台 Pocketbot**：
   ```bash
   python make_plan.py --plan plan.json --id 1 --flash
   python make_plan.py --plan plan.json --id 2 --flash
   ```
5. **上場執行**：先以程式 0 完成黑線校正（一次即可），再放回各自起點朝向並啟動程式 1。

---

## 四、已完成的驗證項目

- **跨機位視覺定位**：以實際場地空圖 `map/empty.jpeg` 建立基準（`5×4` 交點，平均重投影誤差 `0.5%` 格），再以不同拍攝角度的 `map/map_info.jpeg` 執行 `step2_cap_detect.py --realign`，成功精準定位兩物件於 `(0, 2)` 與 `(3, 2)`。
- **路徑規劃與模擬交叉驗證**：已測試 1～3 台車、邊緣 180° 禁轉限制、高密度 6 物件盤面、JSON 讀取與死局判定，皆通過 `make_plan.py` 模擬驗證。
- **JSON 全流程串接**：已實測 `run_vision.py` → `state.json` → `solve_plan.py` → `plan.json` → `make_plan.py` 產出 `src/programs/plan.h`。

---

## 五、待實機測試與跨組確認項目

1. **安裝 AVR 編譯與燒錄工具**：Windows 使用 `winget` 安裝 `ZakKemble.avr-gcc` 與 `AVRDudes.AVRDUDE`；macOS 使用 Homebrew 安裝 `avr-gcc` 與 `avrdude`。
2. **實車參數調校（5 樓實驗室）**：實測並微調 `src/programs/sokoban.c` 中的 `TURN90_MS`、`TURN180_MS`、`PUSH_EXTRA_MS`、`BACKOFF_MS` 與多車 IR `sigK` / `waitK` 同步穩定度。
3. **跨組介面確認**：與德國組確認 Demo 相機固定畫面、目標座標輸入方式，以及 Petoi 使用的 AprilTag ID 與離地高度。
