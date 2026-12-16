# X-wing 視覺俯衝專案 — 交接文件

> 寫給下一屆接手的人。整理日期 2026/12/16。
> 分支：`claude/funny-gates-j8j7f7`（對 `main` 多 44 個 commit，138 個檔案，+38346 / −17 行）。
> 讀的順序建議：**第 1 節 → 第 2 節 → 第 6 節（怎麼用）→ 第 5 節（踩過的坑）**，第 3、4 節當查詢用。

---

## 目錄

1. [這個專案在做什麼](#1-這個專案在做什麼)
2. [從 main 到這個分支：整體改了什麼](#2-從-main-到這個分支整體改了什麼)
3. [逐日變更紀錄（commit 時間線）](#3-逐日變更紀錄commit-時間線)
4. [每一次測試：目的、結果、遇到的問題](#4-每一次測試目的結果遇到的問題)
5. [踩過的坑總整理（下次一定要注意）](#5-踩過的坑總整理下次一定要注意)
6. [下一屆怎麼用](#6-下一屆怎麼用)
7. [還沒解決的問題與建議下一步](#7-還沒解決的問題與建議下一步)
8. [附錄：重要參數、log 欄位、檔案地圖](#8-附錄重要參數log-欄位檔案地圖)

---

## 1. 這個專案在做什麼

**目標**：固定翼 X-wing 無人機（ArduPlane 4.5.4）巡航中用合作實驗室的雲台相機 + YOLO 找到地上**行駛中的車**，自己轉向、推頭俯衝，用影像誤差控制俯衝方向，到安全高度拉平。

**硬體架構**

```
飛控 (ArduPlane 4.5.4) ←USB /dev/ttyACM0→ Orin NX (我們, ROS + MAVROS + xwing_vision_flight.py)
                                              ↑ UART (CP2102 USB 轉 UART)
                              對方實驗室的 Orin NX + 雲台相機 + YOLO
                              (田屋大雲台 / 田屋小雲台 / 台鴞 三種都測過)
```

- 對方用 UART 送「雲台角度 + 偵測框中心 + 其他資訊」給我們；我們送「模式鍵」給對方（`1` = 追蹤、`2` = 鎖定在 −30°）。
- 我們把「雲台角度 + 偵測框」換算成**目標在地上的位置**，再餵給原本就有的俯衝導引狀態機。

**任務流程（狀態機）**

```
AUTO 巡航 240 m / 30 m/s
  → 到 WP3 飛手撥 GUIDED
  → SEARCH     朝目標轉向、維持高度
  → PRE_DIVE   看車的俯角 ≥ 30° 時推頭到 −30°，送雲台鍵 '2'（鎖定 −30°）
  → DIVE       影像 PID 控制 pitch（上下）和方向舵（左右）
  → PULLOUT    高度 ≤ 120 m（12/14 前是 140 m）或空速 ≥ 60 m/s 時拉平
  → DONE       送雲台鍵 '1'（回追蹤）
PRE_DIVE / DIVE 中目標丟失 > 1.5 s → ABORT 拉起
```

**兩種飛法**

| 指令 | 誰控制飛機 | 雲台偵測 | CSV `control` 欄 |
|---|---|---|---|
| `--virtual-control` | 虛擬目標（程式算出的假想車軌跡） | 只記錄、不參與控制 | `virtual` |
| 不加（正式模式） | **雲台偵測到的真車** | 參與控制 | `vision` |

前面幾次實飛都用 `--virtual-control`（先確認飛機控制沒問題、同時收集偵測資料），**12/15 才第一次用正式視覺模式飛**。

---

## 2. 從 main 到這個分支：整體改了什麼

### 2.1 main 原本有什麼

`main` 只有一個 commit（`bfc8502 Initial commit`，2026/10/21），16 個檔案，是學長留下的原始程式：

`run_vision_flight.py`、`vision.py`、`dive_guidance.py`（俯衝狀態機）、`attitude_bridge.py`（送姿態命令給飛控）、`gimbal.py`、`gimbal_pid_compensation.py`、`siyi_sdk.py` / `siyi_message.py`（SIYI 雲台）、`cameras.py`、`config.py`、`virtual_source.py`（虛擬目標）、`crc16_python.py`、`utils.py`、`video_writer.py`、`attitude_time_history.py`、`prepare.txt`。

原本的設計是**我們自己接 SIYI 雲台、自己跑影像**。這屆改成**合作實驗室提供雲台 + 偵測，用 UART 傳結果過來**，所以另外寫了一套 `xwing_vision`。

### 2.2 設計原則（很重要，改程式前先看）

1. **導引邏輯不動，只換目標輸入來源。**
   `dive_guidance.py` 完全沒改。新寫的 `VisionSource`（在 `vision_guidance.py`）把偵測結果填進原本虛擬目標用的同一組欄位（`tgt_n/e`、`tgt_valid`、`predive_dist_m`、`bbox_u/v`），狀態機感覺不到差別。
   → 這樣虛擬模式飛過驗證的控制器，換成視覺模式時不用重新驗證一次。
2. **xwing_vision 是從 B 專案 `xwing_virtual`（repo `hsu_realflight_true`）衍生來的**，航線、參數、log 格式盡量跟 B 同步，方便兩邊互相比對。
3. **推頭觸發用「看車的俯角 ≥ 30°」**（11/11 起），因為真實視覺量不到精確距離，但量得到角度。為了不改狀態機，程式把角度換算成「等效距離」：
   `等效距離 = 415.69 × tan30° / tan(看車俯角)`（415.69 m = 240 m / tan30°，也就是俯角剛好 30° 時的水平距離）。
4. **原始檔案只動了一個**：`attitude_bridge.py`（+46 / −17，12/09 修拉平滿舵，見 3.3 節）。
   ⚠ `xwing_vision_README.md` 第 146 行寫「原檔都沒有改」是**舊的、錯的**，以本文件為準。

### 2.3 新增的檔案（依用途分類）

**飛行程式（裝在 Orin NX 上）**

| 檔案 | 做什麼 |
|---|---|
| `xwing_vision_flight.py` | **主程式**。ROS 節點，跑狀態機、收雲台、送飛控命令、寫 log |
| `xwing_vision_config.py` | **參數都在這**（高度、角度、起點、雲台偏差…）|
| `xwing_vision_common.py` | 跟 B 專案共用的參數 / 函式 |
| `vision_guidance.py` | `VisionSource`：雲台角度 + 偵測框 → 目標地面位置、俯角、影像誤差 |
| `xwing_uart_vision.py` | UART 接收端（解析對方封包、送模式鍵）|
| `uart_mipi_receiver.py` | 對方提供的共用接收端（V6 新格式），也可以單獨跑來測雲台 |
| `xwing_vision_mission_S2N_20261110.waypoints` / `_20261119.waypoints` | 飛控航線（南往北；11/19 版為現用）|

**測試 / 模擬（不用飛機、不用雲台）**

| 檔案 | 做什麼 |
|---|---|
| `test_vision_guidance.py` | 自動測試，**現在 99 項，最後印 PASS**（README 寫 86 項是舊的）|
| `xwing_vision_sim.py` | 整個任務閉迴路模擬（用實飛同一套狀態機 + VisionSource）|
| `vision_sim_camera.py` | 模擬真車 + 對方雲台相機 + 辨識 |
| `xwing_uart_sender_sim.py` | 模擬對方 Orin NX 的 UART 發送端（雲台還沒到時測接收端）|
| `gimbal_calib.py` | 地面校正雲台俯角 / 方位偏差（算 `GIMBAL_PITCH_OFFSET_DEG` / `GIMBAL_YAW_OFFSET_DEG`）|

**畫圖 / 分析（`xwing_plot/`，筆電或 Orin 都能跑）**

| 檔案 | 做什麼 |
|---|---|
| `xwing_plot_report.py` | **主報告**：每趟 Fig 1~15 + Fig V1~V5 + summary.txt → `report.pdf` |
| `xwing_plot_vision.py` | 視覺專用圖 Fig V1~V5（偵測率、地圖、航向、雲台…）|
| `xwing_plot_target_gps.py` | Fig 14：偵測目標 / 虛擬目標 vs **真車 GPS** |
| `plot_common.py` | 共用讀檔、繪圖工具 |
| `test_plot_report.py` | 用模擬資料測畫圖程式 |
| `uart_diag.py` | 解讀雲台 UART 診斷檔（斷線原因）|
| `gimbal_timeline.py` | 整份 log 裡雲台什麼時候有資料、飛機在地上還是天上 |
| `detect_to_pullout.py` / `detect_map.py` | 「最早偵測到車 → 拉平結束」航跡圖（側視 / 俯視 / 2D）|
| `cut_log.py` / `split_csv.py` | 把大 log 切小方便傳檔 |
| `bin_extract.py` / `car_gps_extract.py` | 從飛控 / 車子 .BIN 抽出需要的部分（很小的 .json.gz）|
| `PLOT_GUIDE.md` / `PLOT_QUICK.txt` / `PLOT_STEPS.txt` | 畫圖說明（每張圖怎麼看）|

**文件**

| 檔案 | 內容 |
|---|---|
| `xwing_vision_README.md` | 程式架構與設計說明（部分內容過時，見 2.2）|
| `FLIGHT_DAY_QUICK.txt` | 飛測當天流程小抄 |
| `COMMANDS_QUICK.txt` | **指令小抄**（地面測試 + 實飛 + 落地後 + 畫圖），2026/12/13 版 |
| `test_records/` | 每次測試一個資料夾：log + `測試紀錄.md` + 分析程式與圖 |
| `HANDOVER.md` | 本文件 |

---

## 3. 逐日變更紀錄（commit 時間線）

### 3.1 建立階段（11/04 ~ 11/12）

| 日期 | commit | 改了什麼 / 為什麼 |
|---|---|---|
| 11/04 | `31bb218` | 建立 `xwing_vision`：以 B 專案 `hsu_realflight_true` 的情境為基礎，做全視覺俯衝 |
| 11/05 | `a6e5c9d` | **改回原本的導引邏輯，只換目標輸入來源**（第一版改太多，風險高，決定不動狀態機）|
| 11/09 | `978ece7` | 換成對方的共用接收端 V6（新格式 0~5 / 10，多了 yaw 欄位；舊 v6/v7/v8 仍相容）|
| 11/10 | `7e05220` | 雲台 yaw 是對地參考且保持置中 → 相機方位**用飛控航向**（`GIMBAL_YAW_MODE='none'`），log 另存比較欄位 |
| 11/11 | `6c36f43` | **推頭觸發改成看車俯角 ≥ 30°**（原本用距離）|
| 11/12 | `cd70836` | 虛擬軌跡跟 B 專案 11/10 南往北航線同步 |
| 11/12 | `069c81a` | 新增畫圖工具 `xwing_plot` 和飛測當天小抄 |
| 11/12 | `eb13089` | 地面時偵測結果也保持有效（方便地面測試）；新增 `gimbal_calib.py` |
| 11/12 | `9d65144` | 拉平完成（DONE）後雲台切回追蹤（送 `'1'`）|

### 3.2 地面連線測試與飛測修正（11/16 ~ 11/19）

| 日期 | commit | 改了什麼 / 為什麼 |
|---|---|---|
| 11/16 | `2fc9a7f` | 雲台沒有角度時明確標 `no_angle`（原本誤報成 `ray_up`）— 起因是田屋大雲台控制板壞了，角度全 NaN |
| 11/16 | `00e0165` `1dd7862` `4249458` `6c8023b` | 三顆雲台的連線測試紀錄；確認雲台 yaw 軸不會轉 → 維持 `'none'` |
| 11/17 | `0c7ce69` `c62c61c` | 第 2 次連線測試紀錄；kernel log 快照更清楚、驅動計數器修正 |
| 11/18 | `2444bce` | 11/18 田屋小雲台實飛紀錄 |
| 11/18 | `34f4138` | **MAVROS 資料停止時警告**（看門狗，log 多 `fc_age_s` 欄）|
| 11/18 | `ce102a4` | 飛控資料中斷時存 kernel USB/tty 和 MAVROS 行程狀態（`fclost` 快照）|
| 11/18 | `ffc25e9` | 11/18 台鴞實飛：飛控重開機、MAVROS 沒重連的分析紀錄 |
| 11/19 | `6099fbf` | 虛擬起點移到 (23.728023, 120.379874)，航線一起平移（新航線檔 `_20261119`）|

### 3.3 拉平滿舵修正與分析工具（12/09 ~ 12/14）

| 日期 | commit | 改了什麼 / 為什麼 |
|---|---|---|
| 12/09 | `e08b283` | **修拉平時方向舵打滿**（12/09 實飛甩頭，見 4.8）。唯一動到原檔 `attitude_bridge.py` 的修改：<br>① legacy bank 路徑方向舵送中立（不再把航向塞進方向舵欄位）<br>② `GUIDED_P` 讀不到時重試 20 秒（等 MAVROS 參數載完）<br>③ 退回 legacy 時寫進 `events.txt`，console 大字警告 |
| 12/09 | `8b072de` `bafdcca` `57a8eea` `24f4997` `22aa587` | 12/09 分析：偵測率、最早偵測→拉平航跡（新增 `detect_to_pullout.py`、`detect_map.py`）、各階段 YOLO 偵測率、「如果用視覺控制」閉迴路模擬 |
| 12/12 | `5731a2c` | 虛擬起點移到 WP4 南 40 m，讓車子整個俯衝都還在動 |
| 12/13 | `0955362` | 新增 `--force-legacy`（地面故意重現 12/09 legacy 情況，驗證方向舵已修好）|
| 12/13 | `789b472` | 新增 `COMMANDS_QUICK.txt` |
| 12/14 | `2ebe24b` `a46672a` `1366087` `6945fd0` `aff9f2c` | 用車子 GPS 驗證雲台偵測準不準、IBVS vs 虛擬目標命令比較、影像延遲 vs 雲台角度偏差的影響 |
| 12/14 | `858b3a3` | **拉平高度 140 m → 120 m** |
| 12/14 | `0956e95` | 控制器命令大小與方向逐層驗證（合成鏈 + 11/18、12/09 實飛資料）|
| 12/14 | `f65b047` `d88a945` `9f311e7` | 真實視覺 KPI 成功率 Monte Carlo（1000 趟）、叫車時間評估 |
| 12/14 | `68c9340` | 飛測導引：真實視覺模式叫車時間 = **WP3 前約 220 m（切 GUIDED 前約 8 s）**|

### 3.4 第一次真實視覺實飛與畫圖修正（12/15）

| 日期 | commit | 改了什麼 / 為什麼 |
|---|---|---|
| 12/15 | `4e1f6a3` | 12/15 田屋大雲台第一次真實視覺實飛 4 趟：分析紀錄、KPI、雲台鎖定時左右偏差的發現 |
| 12/15 | `dc3f64a` | 畫圖：正式視覺模式（`control=vision`）時 Fig V1~V4 **不畫虛擬目標**（改畫偵測目標 / 真車）|
| 12/15 | `4214e10` | 畫圖：主報告 Fig 1~15、Fig 14 在正式視覺模式也不畫虛擬目標；`--virtual-control` 的圖跟以前**逐像素相同** |

---

## 4. 每一次測試：目的、結果、遇到的問題

> 每次的完整紀錄在 `test_records/<日期資料夾>/測試紀錄.md`，總表在 `test_records/README.md`。

### 4.1 11/16 田屋大雲台 — 實驗室 UART 連線

- **結果**：資料傳輸正常，格式 v8。
- **問題**：雲台控制板故障中，pitch / roll **全部 NaN**，程式把它誤判成「射線朝上」（`ray_up`）。
- **處理**：新增 `no_angle` 原因碼，沒角度時清楚標示（`2fc9a7f`）。

### 4.2 11/16 田屋小雲台 — 連線 + 模式鍵 + 偵測換算（817 s，撥 GUIDED 4 次）

- **結果**：格式 v10，延遲約 83 ms，角度正常，鎖定 −30.1° ✓。
- **發現**：yaw 是**相對機頭**（≈ 0），雲台 yaw 軸不會轉 → 相機方位 = 機頭方位，維持 `GIMBAL_YAW_MODE='none'`。

### 4.3 11/16 台鴞 — 連線 + 模式鍵 + 偵測換算（185 s）

- **結果**：格式 v8，角度正常，鎖定 −29.9°。
- **問題**：
  - ⚠ 影像延遲約 **264 ms**（田屋的 3 倍）。
  - ⚠ SEARCH 時雲台**自己切到鎖定** 2 次（各 3.5 s）。
  - 地面空速讀到約 10 m/s（空速計沒校正）。

### 4.4 11/17 田屋小雲台（第 2 次）— 飛測前再確認

- **結果**：**完全沒問題** ✅。延遲 87 ms，yaw 沒轉，追蹤垂直置中，空速計校正後地面約 1.7 m/s。

### 4.5 11/17 台鴞（第 2 次）— 飛測前再確認

- **問題**：前 241 s **對方沒送資料**（之後正常、0 中斷）；延遲仍約 259 ms。
- **處理**：加強診斷（kernel log 快照、驅動計數器），之後能分辨是我們這邊還是對方沒送。

### 4.6 11/18 田屋小雲台 — 實飛（`--virtual-control`，3 趟完整俯衝）

- **結果**：控制正常，miss（對虛擬目標）49 / 44 / 16 m，拉平後最低 117~124 m；空中 UART 連線 100%。
- **問題**：
  - ⚠ PRE_DIVE / DIVE **偵測率 0%**（俯衝時沒偵測到車；那天沒有車子 GPS 可比對）。
  - 雲台 roll 跟著機身轉；yaw 空中會動 ±5°。
  - 雲台 pitch 追蹤誤差 RMSE 3~4°。

### 4.7 11/18 台鴞 — 實飛（`--virtual-control`）❌ 失敗

- **現象**：撥 GUIDED 2 次都沒俯衝，飛機直接右轉繞圈。
- **原因**（從飛控 log 確認）：**接主電池時飛控重開機**，MAVROS 沒重連。程式一直收到舊資料，以為飛機在地上 / MANUAL，根本沒開始任務；飛控在 GUIDED 收不到命令就繞圈。
- **處理**：
  - 加飛控資料看門狗（`fc_age_s` 欄，資料太舊會大字警告）、`fclost` 快照（`34f4138`、`ce102a4`）。
  - 訂出**開機順序規則**：先接好全部電、飛控開機完成，再開 MAVROS；飛控重開過 → MAVROS 和飛行程式都要重開。

### 4.8 12/09 田屋大雲台 — 實飛（`--virtual-control`，4 趟完整俯衝）

- **問題 1：拉平時方向舵打滿 → 甩頭**（3 趟往左、1 趟往右）❌
  - 原因鏈：
    1. 程式啟動時讀 `GUIDED_P` 失敗（**MAVROS 參數還沒載完**）。
    2. 讀不到 → 橫向控制退回 legacy bank（整天都是）。
    3. legacy 路徑把「航向」塞進 SET_ATTITUDE_TARGET 的 yaw 欄位，但 **ArduPlane 的這個欄位是方向舵**，不是航向（飛控讀 180 − 送的值，±45 = 滿舵）。
    4. PULLOUT 強制 yaw（mask 192）→ 方向舵打滿。
  - 處理：`e08b283`（見 3.3）+ `--force-legacy` 地面重現工具（`0955362`）。
- **問題 2：俯衝偏陡**（航跡角 −32~−34°）→ miss 109~126 m。
- **好消息**：雲台偵測率 SEARCH 93~99%、DIVE 88~97% ✓，鎖定 −28°。
- **用車子 GPS 驗證偵測**（12/14 做的分析）：
  - SEARCH 時俯角準 ✓。
  - 方位偏左約 3°。
  - 推頭進 DIVE 後俯角多報 +4~5°。
- **控制器逐層驗證**、**Monte Carlo KPI**（1000 趟）：真實視覺模式 KPI 成功率 97~100% → 決定下次用正式視覺模式飛。

### 4.9 12/15 田屋大雲台 — **第一次真實視覺控制實飛**（4 趟）

| 項目 | 結果 |
|---|---|
| 任務流程 | **4 / 4 完整**，沒有 ABORT ✅ |
| KPI 1：俯衝時車子在動 | **4 / 4** ✅（車速最低 25 / 35 / 41 / 37 km/h）|
| KPI 2：俯衝時目標在畫面內 | **4 / 4** ✅（真車 100% 在畫面內；俯衝偵測 91 / 88 / 86 / 77%，最長斷 0.1~0.3 s，ABORT 門檻 1.5 s）|
| 12/09 拉平甩頭 | **沒有再發生** ✅（航向變化 ≤ 3.5°，`lateral_fallback` = 0）|
| 安全 | 拉平後最低 103~110 m，俯衝最大空速 48~53 m/s（上限 60）✅ |
| 落點（對真車）| **25 / 78 / 56 / 91 m**（第 4、2、3、1 趟由小到大）：偏短 6~86 m、**4 趟都偏東 25~39 m** ⚠ |

- **偏短的原因**：沒有前置瞄準（飛機瞄的是車子「現在」的位置），加上推頭後雲台上下多報 5~6°（第 4 趟只有 3°，所以第 4 趟最準）。12/14 模擬預估偏短約 85 m，一致。
- **偏東的原因（新發現，最重要）**：**鎖定模式時雲台左右沒有跟著機頭轉**（對地固定或跟很慢），但封包裡雲台 yaw 是 NaN，程式用 `'none'` 假設「相機 = 機頭」。
  → 機頭往右轉時，程式以為目標也往右移，「轉頭 → 目標回中心」的回饋消失，左右修正失效，機頭慢慢往右漂 4~9°。
  → 離線改成「推頭後相機方位固定在當時機頭方向」重算，偏差爬升消失，跳動從 1.7~2.3° 降到 0.6~1.0°。
- **其他**：
  - SEARCH 時偵測固定偏左約 4.7° → 推頭前航向誤差 −2~−5.5°。
  - 車速比計畫快（最高 45~50 km/h，計畫 36）。
  - 第 1 趟叫車晚（切 GUIDED 前 2.9 s，計畫 7~8 s），但推頭看的是真車，所以照樣成功。
  - 拉平後掉 17~25 m，跟模擬一致。
  - 飛控有 3 次「Airspeed 0 ratio reset」訊息 → 地面要檢查空速計。
  - 降落後（地面上）雲台 UART 斷線，任務期間 100%。
- **畫圖程式**：正式視覺模式的 log 裡 `tgt_*` 還是記虛擬目標，原本的圖會把虛擬目標畫出來造成誤解 → 12/15 修好（`dc3f64a`、`4214e10`）。報告的「用虛擬量測重放對不起來」在視覺模式下是正常的，可忽略。

---

## 5. 踩過的坑總整理（下次一定要注意）

### 飛控 / MAVROS

1. **飛控重開機 MAVROS 不會自己重連**（11/18 台鴞）。開機順序：**全部電接好 → 飛控開機完成 → 開 MAVROS → 等到 `parameters list received` → 才開飛行程式**。飛控重開過，MAVROS 和飛行程式都要重開。
2. **MAVROS 參數沒載完就開飛行程式 → 讀不到 `GUIDED_P` → 退回 legacy bank**（12/09）。現在程式會重試 20 秒，但開好後一定要看到 `[Bridge] GUIDED_P=... → 43002 航向控制可用`。看到「找不到 GUIDED_P」「橫向退回 legacy」或 ★★★ → **q 關掉重開，不要飛**。
3. **ArduPlane 的 SET_ATTITUDE_TARGET yaw 欄位是方向舵，不是航向**（飛控讀 180 − 送的值，±45 = 滿舵）。任何人改 `attitude_bridge.py` 前請先理解這點。正常的左右控制走 43002 航向命令（需要 `GUIDED_P`）；mask 132 = 不強制 yaw，192 = 強制 yaw（PULLOUT），198 = DONE。
4. **空速計**：地面讀到 ~10 m/s 就是沒校正（11/16 台鴞）；12/15 有「Airspeed 0 ratio reset」。每次飛前地面確認空速 ≈ 0~2 m/s。

### 雲台 / UART

5. **雲台控制板壞了角度會全 NaN**（11/16 田屋大）→ 程式會標 `no_angle`，不會推頭。
6. **台鴞延遲約 260 ms**（田屋約 85 ms），而且 SEARCH 會自己切鎖定。目前建議用田屋雲台。
7. **對方可能一開始沒送資料**（11/17 台鴞前 241 s）→ 用 `uart_mipi_receiver.py` 或 `uart_diag.py` 先確認。
8. **鎖定模式時雲台左右不跟機頭轉**（12/15），但程式假設會跟 → 落點偏東。**正式視覺模式飛之前必須先解決**（見第 7 節）。
9. **雲台角度偏差**：SEARCH 方位偏左 3~4.7°、推頭後俯角多報 4~6°。用 `gimbal_calib.py` 地面校正、或請對方查。
10. 最後一趟沒到 DONE（ABORT / 中途切出）→ 雲台還在鎖定，要用 `uart_mipi_receiver.py --mode 1` 切回追蹤，看到 `[模式已確認]` 再按 q。

### 飛測流程

11. **車子時機**：車停 WP4 南 97 m（23.7271472, 120.379874，車頭朝北），定速 **36 km/h**，飛機**開始拉平**才煞車。叫車：虛擬控制離 WP3 約 280 m（切 GUIDED 前 ~10 s）、視覺控制離 WP3 約 220 m（~8 s）。
12. **切 GUIDED 在 WP3**（可早 1 s，最多晚 1.5 s）。
13. 程式重開 → `--case` 換名字（flight1、flight2…），不然 log 不好分。
14. 實飛**不要加** `--bench --bench-dive --ground-test --force-legacy --start --tgt-heading`。
15. 每次都要帶回：機上 `flight_logs/`、`console_flight*.txt`、**飛機飛控 .BIN、車子 .BIN**、對方雲台 log。沒有車子 BIN 就沒辦法驗證偵測準不準（11/18 就缺）。

### 畫圖 / 分析

16. **資料夾名稱一定要是 `flight_logs`**（不是 `flights_logs`）。打錯會出現 `flight_logs 裡沒有 xwing_vision_*.csv`。或用 `--log-dir ..\你的資料夾`。
17. `flight_logs/` 在 `.gitignore` 裡，**git 不會有 log**。測試紀錄裡的 log 是 `.7z` / `.gz`，要先解壓到專案根目錄的 `flight_logs/`。
18. 車子 BIN 放 `xwing_plot/car_bin/`，Fig 14 才會畫真車比對。
19. 正式視覺模式的 log 裡，`tgt_*` / `ground_m` / `slant_m` / `virt_bbox_*` **還是虛擬目標**；控制實際用的是 `vg_tgt_n/e`、`vg_ground_m`、`vg_slant_m`、`gcomp_u/v`（見附錄 8.2）。自己寫分析程式時要分清楚。

---

## 6. 下一屆怎麼用

### 6.1 拿到程式

```bash
git clone https://github.com/rossi1122/x-wing_vision_flight.git
```

```bash
cd x-wing_vision_flight && git checkout claude/funny-gates-j8j7f7
```

Orin NX 上放在 `~/catkin_ws/src/x-wing_vision_flight`。

需要的 Python 套件：`numpy`、`matplotlib`、`pyserial`；解壓測試紀錄的 `.7z` 用 `py7zr` 或 7-Zip。飛行程式另外需要 ROS + MAVROS。

### 6.2 先跑測試（不用硬體）

```bash
python3 test_vision_guidance.py
```

最後要印 **PASS**（目前 99 項）。改過程式一定要再跑一次。

想看整個任務模擬：

```bash
python3 xwing_vision_sim.py
```

### 6.3 飛測當天

完整步驟照 **`COMMANDS_QUICK.txt`**（指令）和 **`FLIGHT_DAY_QUICK.txt`**（流程），重點：

1. 出發前 `git pull`、跑測試、確認 `MOVING_START_GPS` 是 23.7276618。
2. 確認硬體：`/dev/ttyACM0`（飛控）、`/dev/serial/by-id/usb-Silicon_Labs_CP2102...`（雲台）。
3. （選做）雲台單獨測試：`uart_mipi_receiver.py`，按 1 / 2 看模式切換，**一定要按 q 關**。
4. Terminal 1：`roslaunch mavros apm.launch`（全部電接好、飛控開機完成後；整天不要關）。
5. 地面方向舵測試（**拆槳或不解鎖**）：`--bench --case bench_rudder`，切 GUIDED → 2 s → 打 x，V 尾兩片同方向 ✓。
6. Terminal 2 實飛：
   - 虛擬控制：`python3 xwing_vision_flight.py --virtual-control --case flight1 2>&1 | tee console_flight1.txt`
   - 真實視覺控制：`python3 xwing_vision_flight.py --case flight1 2>&1 | tee console_flight1.txt`
   - 雲台壞掉：加 `--no-vision`（只能配 `--virtual-control`）
7. 開好要看到：起點 (23.7276618, 120.379874)、events 第一行「巡航 240m/30m/s 俯衝 30° 拉平 120m」、`GUIDED_P=... → 43002 航向控制可用`。
8. 按鍵：`x` + Enter = 中止拉起（飛手直接撥 FBWA 更快）；`q` + Enter = 結束存 log。
9. 落地後：拷 `flight_logs/` 和 `console_flight*.txt` 到隨身碟，另外帶回飛控 BIN、車子 BIN、對方雲台 log。

### 6.4 飛完畫圖

```
專案根目錄/
├── flight_logs/            ← 機上 log 放這（名字不能錯；.7z 先解壓）
│   └── xwing_vision_*.csv
└── xwing_plot/
    ├── car_bin/            ← 車子 .BIN 放這（Fig 14 用）
    └── plot_results/       ← 輸出：<log 名>/runN/report.pdf + summary.txt
```

在 `xwing_plot` 資料夾：

```bash
python3 xwing_plot_report.py --all
```

其他用法：`--latest`（只畫最新）、`--log-dir <資料夾>`（log 不在預設位置時）。Windows 用 `python` 取代 `python3`，路徑用 `..\flight_logs`。

每張圖怎麼看 → `xwing_plot/PLOT_GUIDE.md`。雲台斷線診斷 → `uart_diag.py`；log 太大要傳 → `cut_log.py`。

### 6.5 要改參數

全部在 `xwing_vision_config.py`（見附錄 8.1）。改完跑 `test_vision_guidance.py`，最好再跑 `xwing_vision_sim.py` 看閉迴路結果。**不要改 `dive_guidance.py`**，除非你確定要改導引邏輯並且重新驗證。

---

## 7. 還沒解決的問題與建議下一步

依優先順序：

1. **【必做】鎖定模式雲台左右的問題**（12/15 落點偏東的主因）
   - 先跟對方確認：鎖定（模式 2）時雲台左右是不是對地固定？能不能在封包送雲台 yaw（現在是 NaN）？
   - 依回覆二選一改程式：
     - 對方能送雲台 yaw → 改 `GIMBAL_YAW_MODE='earth'`（`vision_guidance.py` 已有這個模式）。
     - 對方沒辦法送 → 鎖定時把相機方位固定在鎖定那一刻的機頭航向（離線驗證跳動 0.6~1.0°）。
   - 改完用 12/15 的 log 離線重放驗證，再跑 Monte Carlo。
2. **校正雲台偏差**：用 `gimbal_calib.py` 地面校正（SEARCH 方位偏左約 4.7°），結果填進 `GIMBAL_YAW_OFFSET_DEG` / `GIMBAL_PITCH_OFFSET_DEG`（現在都是 0）。
3. **推頭後雲台俯角多報 4~6°**：請對方查推頭時雲台姿態估測。
4. **車速維持 36 km/h**（12/15 開到 45~50 km/h，會讓落點更偏短）。
5. **考慮前置瞄準**：`MOVING_TARGET_LEAD` 目前是 `False`，車在動時一定偏短。開之前先用模擬評估。
6. **12/09 的 legacy bank 修正也要套到 B 專案**（`hsu_realflight_true` 的 `xwing_virtual` 有同樣的 `attitude_bridge.py` 問題）。
7. **更新 `xwing_vision_README.md`**：「原檔都沒改」（實際改了 `attitude_bridge.py`）、「86 項測試」（實際 99 項）。
8. 俯衝偏陡（12/09 航跡角 −32~−34°）在 12/15 視覺模式下沒那麼明顯，但可以再檢查 pitch PID。

---

## 8. 附錄：重要參數、log 欄位、檔案地圖

### 8.1 `xwing_vision_config.py` 重要參數（目前值）

| 參數 | 值 | 說明 |
|---|---|---|
| `CRUISE_AGL_M` | 240 | 巡航高度 (m) |
| `DIVE_ANGLE_DEG` | 30 | 俯衝角 / 推頭俯角門檻 (°) |
| `PREDIVE_TRIGGER` | `'angle'` | 推頭觸發：`'angle'`（看車俯角）或 `'distance'` |
| `PULLOUT_AGL_M` | 120 | 拉平高度 (m)，12/14 前是 140 |
| `PULLOUT_VMAX_MPS` | 60 | 空速超過也拉平 (m/s) |
| `TECS_HOLD_ALT_M` | 120 | 拉平後保持高度 |
| `ABORT_TARGET_LOST_S` | 1.5 | 目標丟失多久 ABORT (s) |
| `VISION_PKT_MAX_AGE_S` | 0.3 | 雲台封包多舊就不用 (s) |
| `MOVING_START_GPS` | (23.7276618, 120.379874) | 虛擬目標起點（WP4 南 40 m）|
| `MOVING_TARGET_LEAD` | `False` | 前置瞄準 |
| `GIMBAL_YAW_MODE` | `'none'` | 相機方位 = 飛控航向（鎖定時有問題，見 7.1）|
| `GIMBAL_PITCH_OFFSET_DEG` / `GIMBAL_YAW_OFFSET_DEG` | 0 / 0 | 雲台角度偏差校正（待 `gimbal_calib.py`）|

### 8.2 log 欄位（`flight_logs/xwing_vision_*.csv`）重點

| 欄位 | 意思 |
|---|---|
| `control` | `virtual`（`--virtual-control`）或 `vision`（正式視覺）|
| `mode` | 狀態機狀態（SEARCH / PRE_DIVE / DIVE / PULLOUT / DONE / ABORT）；`run` = 第幾趟、`guided` = 飛控是否在 GUIDED |
| `tgt_n`, `tgt_e`, `ground_m`, `slant_m`, `virt_bbox_u/v`, `virt_detected` | **虛擬目標**（兩種模式都會記）|
| `vg_tgt_n`, `vg_tgt_e` | **偵測到的目標位置**（丟失時保持最後值），正式模式控制用這個 |
| `vg_ground_m`, `vg_slant_m` | 到偵測目標的水平 / 斜距 |
| `gcomp_u`, `gcomp_v` | 偵測目標的影像誤差（跟虛擬 bbox 用同一組相機內參），正式模式 DIVE 控制用這個 |
| `fc_age_s` | 飛控資料多舊（看門狗，11/18 加）|
| `lateral_fallback` | 1 = 橫向退回 legacy bank（應該要是 0）|

同資料夾還有 `*_events.txt`（狀態切換、警告）、`*_uart_raw.bin`（UART 原始資料，用 `uart_diag.py` 看）、`fclost` 快照（飛控資料中斷時）。

### 8.3 UART 協定

- 舊格式 v6 / v7 / v8，新格式 0~5 / 10（多 yaw 欄位），CRC-16/CCITT-FALSE。
- 我們送模式鍵：`'1'` 追蹤、`'2'` 鎖定 −30°（PRE_DIVE 送）、DONE 送 `'1'`。
- 程式會確認模式切換（log 有 `[模式已確認]`，12/15 鎖定確認時間 0.19~0.29 s）。

### 8.4 測試紀錄資料夾

| 資料夾 | 雲台 | 類型 |
|---|---|---|
| `20261116_tianwu_large_gimbal_link_test` | 田屋大 | 地面連線 |
| `20261116_tianwu_small_gimbal_link_test` | 田屋小 | 地面連線 |
| `20261116_taiyao_camera_link_test` | 台鴞 | 地面連線 |
| `20261117_tianwu_small_gimbal_link_test2` | 田屋小 | 地面連線 |
| `20261117_taiyao_camera_link_test2` | 台鴞 | 地面連線 |
| `20261118_tianwu_small_flight` | 田屋小 | 實飛（虛擬控制）|
| `20261118_taiyao_flight_mavros_lost` | 台鴞 | 實飛（失敗：MAVROS 斷）|
| `20261209_tianwu_large_flight` | 田屋大 | 實飛（虛擬控制，拉平滿舵）|
| `20261215_tianwu_large_vision_flight` | 田屋大 | **實飛（第一次真實視覺控制）**|

12/09 和 12/15 資料夾裡有 `analysis/`（分析程式，例如 `ana1215.py`）和圖，可以直接拿來當下次分析的範本。
