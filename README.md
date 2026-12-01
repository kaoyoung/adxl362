# ADXL362 振動監測系統（STM32L476 + FreeRTOS + SPI DMA）
 
在 NUCLEO-L476RG 上實作三軸加速度資料擷取流程。ADXL362 先把資料存在晶片內建的 FIFO，達到 watermark 時觸發中斷並啟動 SPI DMA 傳輸，再由 FreeRTOS task 解析資料，每秒計算一次振動的 RMS 與峰值。
 
決定架構前，我先在 bare-metal 環境下量測三種讀取方式（polling、data-ready 中斷、FIFO watermark + DMA）的 CPU 成本，選定 FIFO + DMA 後再放進 FreeRTOS 驗證整個系統。兩組量測結果都附在下方。
 
## 重點
 
- 用實測數據比較讀取策略：以 Cortex-M4 的 DWT cycle counter 量測三種讀取方式的 CPU 負載，並以模擬的主程式負載測試掉資料的情況。
- 中斷驅動的 DMA 資料流程：EXTI → SPI2 DMA → lock-free ring buffer → task notification → queue → 運算 task。
- 資料完整性檢查：ADXL362 FIFO 的每筆資料都帶有 2 bit 軸別標籤，用來偵測並丟棄錯位的 X/Y/Z 資料組。
- 異常恢復：超過 1 秒沒收到資料時，SensorTask 會自動 reset ADXL362 的 FIFO。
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
| SPI 傳輸完成 callback | ISR | 拉高 CS，檢查軸別標籤，把 X/Y/Z 資料組寫入 ring buffer，通知 SensorTask |
| SensorTask | Task（高優先權） | 從 ring buffer 取資料，把 14 bit 資料做符號延伸，組成一筆三軸樣本送進 queue；1 秒沒收到資料就 reset FIFO |
| ProcessTask | Task（一般優先權） | 計算動態加速度 `abs(‖a‖ − 1 g)`，每 1 秒輸出 RMS 與峰值 |
 

 
## 專案結構
 
```
Core/
├── Inc/
│   ├── adxl362.h        # ADXL362 暫存器定義與驅動 API
│   ├── ringbuffer.h     # Lock-free SPSC ring buffer
│   └── FreeRTOSConfig.h
└── Src/
    ├── adxl362.c        # 暫存器讀寫、burst read、FIFO 與動作偵測設定
    ├── ringbuffer.c     # 批次寫入（含軸別檢查）與讀出
    ├── freertos.c       # Task、EXTI 與 SPI DMA callback
    └── main.c           # 時脈與周邊初始化、DWT 設定
Drivers/                 # STM32 HAL、CMSIS（ST 提供）
Middlewares/             # FreeRTOS V10.3.1（CMSIS-RTOS2 介面）
```
 
