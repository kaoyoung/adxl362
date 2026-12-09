# ADXL362 振動監測系統（STM32L476 + FreeRTOS + SPI DMA）
 
在 NUCLEO-L476RG 上實作三軸加速度資料擷取流程。ADXL362 先把資料存在晶片內建的 FIFO，達到 watermark 時觸發中斷並啟動 SPI DMA 傳輸，再由 FreeRTOS task 解析資料，每秒計算一次振動的 RMS 與峰值。
 
決定架構前，我先在 bare-metal 環境下量測三種讀取方式（polling、data-ready 中斷、FIFO watermark + DMA）的實際成本。結果顯示在 400 Hz 下 CPU 負載並不是瓶頸，因此改以每秒喚醒次數與可容忍的中斷延遲作為依據，選定 FIFO + DMA，再放進 FreeRTOS 驗證整個系統。兩組量測結果都附在下方。
 
## 重點
 
- 用實測數據做架構取捨：以 Cortex-M4 的 DWT cycle counter 量測三種讀取方式，發現 400 Hz 下 CPU 負載並非瓶頸（data-ready 中斷僅 1.9%），改以喚醒次數與可容忍的中斷延遲作為選擇 FIFO + DMA 的依據。
- 中斷驅動的 DMA 資料流程：EXTI → SPI2 DMA → lock-free ring buffer → task notification → queue → 運算 task。
- 資料完整性檢查：ADXL362 FIFO 的每筆資料都帶有 2 bit 軸別標籤，用來偵測並丟棄錯位的 X/Y/Z 資料組。
- 異常恢復：超過 500 ms 沒收到資料時，SensorTask 會自動恢復：INT1 仍為高電位就以軟體重新觸發 EXTI，否則 soft reset 並重新設定 ADXL362。
- 符合 RTOS 規範的中斷優先權：EXTI 與 DMA 中斷優先權設為 6，低於 `configMAX_SYSCALL_INTERRUPT_PRIORITY`（5），因此可以安全呼叫 `FromISR` API。

## 硬體
 
| 項目 | 說明 |
|---|---|
| MCU 開發板 | NUCLEO-L476RG（STM32L476RG，Cortex-M4F，系統時脈 64 MHz） |
| 感測器 | ADXL362 |
| 感測器設定 | ±2 g、取樣率 400 Hz、FIFO stream mode、watermark 300 筆 |
| SPI | SPI2，mode 0（CPOL 0、CPHA 0），4 MHz（APB1 8 MHz / 2） |
| 除錯輸出 | USART2（經 ST-LINK 虛擬 COM port），115200 8N1 |
 
### 接線
 
| ADXL362 | NUCLEO-L476RG | 功能 |
|---|---|---|
| SCLK | PB10 | SPI2_SCK |
| MISO (SDO) | PB14 | SPI2_MISO |
| MOSI (SDI) | PB15 | SPI2_MOSI |
| CS | PB6 | GPIO 輸出（軟體控制 chip select） |
| INT1 | PB0 | EXTI0，上升緣觸發，下拉 |
| VS / VDDIO | 3V3 | |
| GND | GND | |

 
## 系統架構
 
```mermaid
flowchart LR
    A["ADXL362 FIFO<br/>400 Hz × 3 軸"] -- "INT1<br/>（watermark）" --> B["EXTI0 ISR"]
    B -- "啟動傳輸" --> C["SPI2 RX/TX DMA<br/>601 bytes"]
    C -- "傳輸完成<br/>callback" --> D["Ring buffer<br/>512 筆，軸別檢查"]
    D -- "task notification" --> E["SensorTask<br/>（高優先權）"]
    E -- "queue<br/>（256 筆）" --> F["ProcessTask<br/>每秒算 RMS / 峰值"]
    F --> G["USART2 輸出"]
```
 
| 階段 | 執行環境 | 負責的工作 |
|---|---|---|
| EXTI0 callback | ISR | 拉低 CS，啟動 601 bytes 的 SPI DMA 傳輸（1 byte 指令 + 300 筆 × 2 bytes） |
| SPI 傳輸完成 callback | ISR | 拉高 CS，檢查軸別標籤並在錯位時重新對齊，只把完整的 X/Y/Z 資料組寫入 ring buffer，通知 SensorTask |
| SensorTask | Task（高優先權） | 從 ring buffer 取資料，把 14 bit 資料做符號延伸，組成一筆三軸樣本送進 queue；500 ms 沒收到資料就執行異常恢復 |
| ProcessTask | Task（一般優先權） | 每軸先經一階高通濾波去除重力與零點偏移，每 1 秒輸出 RMS 與峰值 |
 

 
## 專案結構

 
```
Core/
├── Inc/
│   ├── adxl362.h        # ADXL362 暫存器定義與驅動 API
│   ├── ringbuffer.h     # Lock-free SPSC ring buffer
│   └── FreeRTOSConfig.h
└── Src/
    ├── adxl362.c        # 暫存器讀寫、burst read、FIFO 設定
    ├── ringbuffer.c     # 批次寫入（含軸別檢查）與讀出
    ├── freertos.c       # Task、EXTI 與 SPI DMA callback
    └── main.c           # 時脈與周邊初始化、DWT 設定
Drivers/                 # STM32 HAL、CMSIS（ST 提供）
Middlewares/             # FreeRTOS V10.3.1（CMSIS-RTOS2 介面）
STM32_Practice.ioc       # STM32CubeMX 腳位與周邊設定
```

## 建置與執行
 
1. 在 STM32CubeIDE 以 File → Import → Existing Projects into Workspace 匯入 repo 根目錄。
2. 以 Debug 設定建置，透過板上的 ST-LINK 燒錄到 NUCLEO-L476RG。
3. 依「接線」表接上 ADXL362，用 115200 8N1 開啟 ST-LINK 虛擬 COM port，每秒會輸出一行統計（欄位見「序列埠輸出」）。
 
## 量測
 
在相同取樣率下，比較三種讀取 ADXL362 的方式在 **CPU 閒置** 與 **CPU 忙碌** 時的取樣數、中斷頻率、每筆處理成本、CPU 負載與掉樣率。
 
量測在 bare-metal 環境下進行，程式碼不在目前的 main 分支。要重現請 checkout 對應的 commit：
 
| 模式 | Commit |
|---|---|
| Polling | `f065631` |
| Data-ready 中斷 | `3bdecad` |
| FIFO + DMA | `1d6b445` |
 

## 量測環境
 
| 項目 | 設定 |
|---|---|
| 感測器 | ADXL362，ODR 設定 400 Hz |
| 實測 ODR | 約 350 Hz |
| MCU | NUCLEO-L476RG，SystemCoreClock = 64 MHz |
| SPI | 4 Mbit/s |
| USART（輸出結果） | 115200 baud, 8N1，每分鐘輸出一次 |
| 量測時間窗 | 60 秒，捨棄開機後第一分鐘（暖機），每種情境取 10 個時間窗 |
| CPU 忙碌模擬 | 主迴圈每圈以 DWT cycle counter 忙等 5 ms |
| FIFO watermark | 150 筆（= 50 組 x/y/z） |
 
## 量測方法
 
- **處理時間**：以 DWT `CYCCNT` 量測讀取並整理資料的 cycle 數。
- **CPU 負載** = 讀取和處理資料的總 cycle 數 ÷（SystemCoreClock × 60 s）。
- **掉樣率** = 1 − 樣本數 ÷ 閒置基準樣本數。
- ISR 與主迴圈共用的計數器以 `volatile` 宣告；快照與清零在關中斷區段內完成。


| 模式 | 讀取方式 | 計時範圍 |
|---|---|---|
| Polling | 主迴圈輪詢 STATUS.DATA_READY，有資料就 burst read 6 bytes | STATUS 讀取 + burst read + 處理資料 |
| Data-ready 中斷 | INT1 = DATA_READY → EXTI，ISR 內阻塞式 burst read | ISR 內 burst read + 處理資料 |
| FIFO + DMA | INT1 = FIFO watermark → EXTI 啟動 SPI DMA，完成 callback 驗證軸別後寫入 ring buffer，主迴圈解析 | EXTI ISR + DMA 完成 callback + 處理資料 |
 
## 結果
 
### 總表
 
| 模式 | 情境 | 樣本數/分鐘（10 窗平均） | 實際取樣率 | EXTI 中斷/秒 | 每筆處理成本 | 讀資料 CPU 負載 | 空轉浪費 | 掉樣率 |
|---|---|---|---|---|---|---|---|---|
| Polling | 閒置 | 20954.8 | 349.25 Hz | 0 | ≈ 85 µs | 2.97% | 93.39% | 0%（基準） |
| Polling | 忙碌 5 ms | 11791.7 | 196.5 Hz | 0 | ≈ 83 µs | 1.64% | 0% | **43.7%** |
| Data-ready 中斷 | 閒置 | 20984.5 | 349.7 Hz | ≈ 349.7 | ≈ 56 µs | 1.98% | 0% | 0% |
| Data-ready 中斷 | 忙碌 5 ms | 20978.8 | 349.6 Hz | ≈ 349.6 | ≈ 55 µs | 1.92% | 0% | ≈ 0%（−0.03%） |
| FIFO + DMA | 閒置 | ≈ 20970 | ≈ 349.5 Hz | ≈ 7 | ≈ 11 µs | 0.39–0.41% | 0% | 0% |
| FIFO + DMA | 忙碌 5 ms | ≈ 20965 | ≈ 349.4 Hz | ≈ 7 | ≈ 9 µs | 0.32% | 0% | ≈ 0% |
 

### 結論與取捨
 
- polling 不適用：主迴圈一忙，掉樣率就達 43.7%。
- CPU 負載不是選擇 FIFO + DMA 的理由：data-ready 中斷在 400 Hz 下只佔 1.9%，FIFO + DMA 的 0.4% 雖然更低，但兩者對系統都不構成負擔。
- 真正的差別在喚醒次數與延遲容忍度：
  - 每秒中斷次數：data-ready 約 350 次，FIFO + DMA 約 7 次（main 分支 watermark 300 筆時約 3.5 次）。中斷越少，MCU 越有機會進入低功耗模式。
  - 可容忍的中斷延遲：data-ready 必須在下一筆資料到來前（約 2.5 ms, 以 400 Hz 計算）讀走；FIFO 觸發 watermark 後還有 512 − 300 = 212 筆空間，約 177 ms 後才會溢位 (依資料手冊與設定 400 Hz 所推算的值)。


## 系統驗證（FreeRTOS 版本）
 
以下皆為 main 分支目前的 FreeRTOS 版本（watermark 300 筆）在實機上的量測結果，感測器保持靜止。
 

### SPI DMA 波形
 
以邏輯分析儀擷取 INT1、CS、SCLK、MOSI、MISO，用 PulseView 解碼。
 
![單次 SPI DMA 傳輸](images/single_spi.png)

- MOSI 為 `0x0D` 後接 `0x00`。
- INT1 在讀出前幾筆後即降回低電位（FIFO 已低於 watermark）。


### 序列埠輸出
 
```
[1s] N=300 | RMS=1784.1 mg | Peak=4716.2 mg | Total=300 | qd=0 | sf=0 | se: 0 | eb: 0 | md: 0 | ro: 0 | ec: 3 | rt: 0 | ri: 0
[1s] N=400 | RMS=79.2 mg | Peak=224.4 mg | Total=700 | qd=0 | sf=0 | se: 0 | eb: 0 | md: 0 | ro: 0 | ec: 7 | rt: 0 | ri: 0
[1s] N=300 | RMS=6.3 mg | Peak=15.4 mg | Total=1000 | qd=0 | sf=0 | se: 0 | eb: 0 | md: 0 | ro: 0 | ec: 10 | rt: 0 | ri: 0
[1s] N=400 | RMS=6.0 mg | Peak=14.6 mg | Total=1400 | qd=0 | sf=0 | se: 0 | eb: 0 | md: 0 | ro: 0 | ec: 14 | rt: 0 | ri: 0
[1s] N=300 | RMS=5.7 mg | Peak=14.7 mg | Total=1700 | qd=0 | sf=0 | se: 0 | eb: 0 | md: 0 | ro: 0 | ec: 17 | rt: 0 | ri: 0
[1s] N=400 | RMS=6.0 mg | Peak=15.5 mg | Total=2100 | qd=0 | sf=0 | se: 0 | eb: 0 | md: 0 | ro: 0 | ec: 21 | rt: 0 | ri: 0
```
 
`N`：本秒樣本數；`Total`：累計樣本數；`ec`：EXTI 次數；`qd` / `sf` / `se` / `eb` / `md` / `ro`：queue 丟棄、DMA 啟動失敗、SPI 錯誤、忙碌略過、錯位略過、ring buffer 溢位；`rt` / `ri`：重新觸發 EXTI / 重設感測器次數。
 
每行 `Total` 都等於 `ec` × 100，即每次中斷完整讀回 100 組。第 3 秒起 RMS 約 6 mg，是靜止時的雜訊底；前兩行見「已知限制」。


### 一小時連續運作
 
`uptime_sec` 到 3600 時鎖定 `g_perf` 快照，以 Live Expressions 讀取。
 
| 項目 | 結果 |
|---|---|
| 樣本總數 / EXTI 次數 | 1,265,000 / 12,650（恰為 100 倍） |
| 所有錯誤與恢復計數 | 0 |
| CPU 負載（最後 2 秒 / 最大） | 2.58% / 3.57% |
| 最小剩餘 heap | 1,696 bytes |
| 剩餘 stack（words）Sensor / Process / Monitor / Idle | 201 / 303 / 68 / 104 |


- CPU 負載包含每秒的阻塞式 UART 輸出（約 1.1%），與 bare-metal 數字不能直接比較。
 
![一小時後的 g_perf](images/g_perf_1h.jpg)


## 已知限制
 
- **忙碌情境只考倒 polling**：無法區分兩種中斷式讀法；延遲容忍度的差異尚未實測，需加入週期性關中斷的情境。
- **`N` 在 300 / 400 間跳動**：資料每批 100 組，視窗以時間切分。
- **開機首秒數值異常**（RMS 1784 mg、峰值 4716 mg）：濾波器以首筆樣本初始化，首筆無效時誤差每筆 ×0.99 衰減；第 2 秒與第 1 秒的峰值比 0.048 ≈ 0.99³⁰⁰ 吻合。推測為感測器進入量測模式後 4/ODR 內的無效資料，可丟棄前幾筆修正。

## 授權
 
`Core/` 下我撰寫的應用程式碼（`adxl362.*`、`ringbuffer.*`，以及 `main.c`、`freertos.c` 的 USER CODE 區段）以 MIT License 釋出，見 [LICENSE](LICENSE)。`Drivers/` 與 `Middlewares/` 是 STMicroelectronics 與 FreeRTOS 提供的程式碼，適用各自目錄內的授權條款。