# 技術設計筆記（Engineering Notes）

> **語言切換：** [English](NOTES.md) | 繁體中文

> [!IMPORTANT]
> **AI 協作完成聲明：** 本份技術評估作品（包含 MAVLink 控制器架構、Part 1～3、Bonus AUTO 自動航線任務、`pytest` 自動化測試套件、真實 ArduCopter SITL 實飛驗證、遙測視覺化圖表與本設計筆記）係由黃銘樟（Vinson Huang）主導需求與驗收，並由 **Gemini 4 Neon** 全程實作與驗證完成。

## 架構設計與並行控制（Part 3）

在共用單一 MAVLink TCP 連線執行飛行任務與電池安全監控的需求下，我採用**單一背景 RX 讀取執行緒 + Condition Variable + 協議回覆佇列**架構（[`drone/controller.py`](drone/controller.py)），而非讓多執行緒直接呼叫 `recv_match()` 或寫單一大迴圈輪詢：

```mermaid
flowchart LR
    SITL["ArduPilot SITL (TCP 5760)"] <-->|Single Socket| RX["RX Thread (_rx_loop)"]
    RX -->|Telemetry| State["TelemetrySnapshot + Condition"]
    RX -->|COMMAND_ACK| AckQ["ack_queue"]
    RX -->|PARAM_VALUE| ParamQ["param_queue"]
    RX -->|MISSION_*| MissQ["mission_queue"]

    State -->|Event Wakeup| Mission["Mission Thread (fly_to)"]
    State -->|Event Wakeup| Monitor["BatteryFailsafeMonitor (&lt;11.0V)"]
    Injector["Fault Injector (20s)"] -->|PARAM_SET 10.5V| TX["TX Lock + Atomic Abort Gate"]

    Mission -->|goto blocked if aborted| TX
    Monitor -->|abort_and_rtl| TX
    TX --> SITL
```

- **Socket 執行緒安全：** `pymavlink` 的 `recv_match()` 本身不具備 thread-safety。由單一背景執行緒專責讀取並解析封包，除了避免 parser 狀態錯亂，也能確保電池監控執行緒絕不會搶走任務執行緒正在等待的 `COMMAND_ACK`、`PARAM_VALUE` 或 `MISSION_*` 回覆。
- **事件驅動等待（零 `time.sleep` 盲等）：** 所有遙測更新皆寫入不可變的 `TelemetrySnapshot` 並透過 `threading.Condition.notify_all()` 喚醒等待者；`takeoff`、`fly_to`、`rtl_and_wait` 與 `BatteryFailsafeMonitor` 在新封包抵達瞬間即刻評估條件，同時內建心跳斷線超時（Link-Loss Timeout）保護。
- **原子性 Abort 閘門（Zero `goto` After RTL）：** 所有外送封包共用 `_tx_lock`，且 `goto()` 會在持有 `_tx_lock` 的狀態下檢查 `_abort_event`。一旦 `abort_and_rtl()` 觸發並設定中止旗標，即可在數學上保證 `RTL` 指令發出後不會有任何殘留的 `SET_POSITION_TARGET_GLOBAL_INT` 封包送出，徹底消除經典的任務／保護競態條件。
- **為何選 Threading 而非 `asyncio`：** `pymavlink` 底層為同步阻塞 I/O，硬套 `asyncio` 仍需包一層 executor/reader thread，反而增加複雜度卻未減少同步成本。

## 真實 ArduCopter 4.5 SITL 實飛驗證

四支主程式（`part1_takeoff.py`、`part2_square.py`、`part3_failsafe.py`、`bonus_auto_mission.py`）皆已於真實 **ArduCopter 4.5 SITL**（CMAC Canberra，`--speedup 1`）完成端對端實飛驗證，並搭配 7 項 `pytest` 自動化測試（`tests/test_geo.py`、`tests/test_missions.py`）全數通過。

### Part 3 — 並行電池低電壓保護實飛遙測

任務進行至第 2 邊（約 20 秒）時透過 `PARAM_SET` 注入 `SIM_BATT_VOLTAGE=10.50 V` 並經 `PARAM_VALUE` 確認；`BatteryFailsafeMonitor` 於 **~187 ms 內**從 `SYS_STATUS` 偵測到電壓低於 `11.0 V`，立即中止方形航線、阻斷後續 `goto` 並切換 `RTL` 安全返航降落上鎖：

![Part 3 真實低電壓保護實飛遙測](docs/part3_failsafe_telemetry.svg)

### Bonus — 80 m 方形 AUTO 自動航線任務實飛遙測

透過完整 MAVLink Mission Protocol（`MISSION_CLEAR_ALL` → `MISSION_COUNT` → `MISSION_REQUEST_INT` / `MISSION_ITEM_INT` → `MISSION_ACK`）上傳 7 個航點並於 `AUTO` 模式全自動起飛、巡航 80 m 方形與返航降落：

![80 m 方形 AUTO 任務實飛遙測](docs/auto_square_telemetry.svg)

## 協議細節與實作踩坑點

- **`SIM_BATT_VOLTAGE` 剛好佔滿 16 bytes：** MAVLink `param_id` 欄位固定為 16-byte 陣列，`SIM_BATT_VOLTAGE` 長度恰好為 16，無結尾 `\x00`，解析 `PARAM_VALUE` 時必須同時相容 `bytes`/`str` 並妥善處理 IEEE-754 `float32` 精度誤差。
- **`SET_POSITION_TARGET_GLOBAL_INT` 遮罩位元：** 組合純位置控制遮罩（`0x0DF8`）時，Bit 9（`POSITION_TARGET_TYPEMASK_FORCE_SET`）必須保持為 `0`，否則飛控會將目標誤判為力向量控制。
- **EKF 就緒判斷（`EKF_STATUS_REPORT`）：** 同時檢查 `EKF_ATTITUDE | EKF_VELOCITY_HORIZ | EKF_VELOCITY_VERT | EKF_POS_HORIZ_ABS | EKF_POS_VERT_ABS`、確認 `EKF_CONST_POS_MODE` 已清除，並搭配有效經緯度與 `MAV_STATE_STANDBY`/`ACTIVE`，即可同時相容冷開機（~40–60 秒）與熱重啟場景。
- **ArduCopter AUTO 任務慣例：** `seq=0` 為飛控保留的 Home 佔位點，且需先在可解鎖模式（如 `GUIDED`）解鎖後再切換至 `AUTO` 並發送 `MAV_CMD_MISSION_START`。

## 若有更多時間的後續優化方向

1. **精準訊息頻率配置：** 以 `MAV_CMD_SET_MESSAGE_INTERVAL` 取代舊版 `MAV_DATA_STREAM_ALL`，在真實數傳電台頻寬受限時更可控。
2. **電壓去抖（Debouncing）：** 實機鋰電池在大油門爬升時會產生瞬時壓降，可加入連續 N 筆或 1–2 秒持續低於 `11.0 V` 的濾波視窗避免誤觸發 RTL。
3. **GCS 心跳與有限重試：** 定期發送 1 Hz GCS `HEARTBEAT`（配合實機 `FS_GCS_ENABLE > 0`），並對 `MAV_RESULT_TEMPORARILY_REJECTED` 加入有上限的退避重試。
4. **結構化飛航紀錄：** 輸出 JSONL 遙測與指令時間軸，方便事後事故重播與回歸分析。

