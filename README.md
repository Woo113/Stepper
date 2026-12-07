# STM32F446RE + micro-ROS 步進滑台控制系統 (FSK30)

本專案基於 **STM32 Nucleo-F446RE** 與 **FreeRTOS + micro-ROS**，透過硬體定時器中斷（`TIM3`）產生精準的梯形加減速脈衝，驅動 **A4988** 與 **FSK30 梯形螺桿滑台**進行高響應閉迴路高度定位，並透過 ROS 2 話題接收目標高度與回報即時位置。

---

## 1. 硬體架構與腳位配置

### 機構與驅動規格
* **微控制器**：STM32 Nucleo-F446RE（SYSCLK 84 MHz / APB1 Timer Clock 84 MHz）
* **滑台模組**：FSK30 梯形螺桿線性滑台（導程 Lead = **4 mm**）
* **步進馬達**：35 步進馬達（NEMA 14，步距角 $1.8^\circ$，全步 200 steps/rev）
* **馬達驅動器**：A4988 步進馬達驅動模組（設定為 **1/4 細分**）

### 腳位對照表
| 功能名稱 | MCU 腳位 | GPIO 模式 | 連接目標 | 說明 |
| :--- | :--- | :--- | :--- | :--- |
| `Motor_step` | `GPIOA`（依 `.ioc` 定義） | `GPIO_Output` (Push-Pull) | A4988 `STEP` | 步進脈衝訊號（預設 Low） |
| `Motor_dir` | `GPIOA`（依 `.ioc` 定義） | `GPIO_Output` (Push-Pull) | A4988 `DIR` | 運動方向控制（預設 Low） |
| `USART2_TX` | `PA2` | `AF7 (USART2)` | ST-Link VCP RX | micro-ROS 序列埠傳送（DMA1 Stream6） |
| `USART2_RX` | `PA3` | `AF7 (USART2)` | ST-Link VCP TX | micro-ROS 序列埠接收（DMA1 Stream5） |
| `LD2` | `PA5` | `GPIO_Output` | 板載綠色 LED | 連線狀態指示燈 |

> **A4988 細分腳位設定（1/4 Step）**：`MS1 = Low`、`MS2 = High`、`MS3 = Low`（每圈 $200 \times 4 = 800\text{ steps}$）。

---

## 2. 運動學與加減速參數

在 **1/4 細分**與 **4 mm 導程**配置下，系統解析度為 **`200 steps/mm`**（每步移動 $0.005\text{ mm}$）。韌體採用梯形速度曲線（起跳速度預設 `400 steps/s`），核心參數與理論性能如下：

| 參數項目 | 韌體設定值 | 換算物理量 / 理論表現 | 備註 |
| :--- | :--- | :--- | :--- |
| **機構解析度** | `200 steps/mm` | $0.005\text{ mm/step}$ | 800 steps/rev ÷ 4 mm |
| **最高速度 (`Max Speed`)** | `17000 steps/s` | **85.0 mm/s**（1275 RPM） | 高轉速區間需確保供電充足防失步 |
| **加速度 (`Acceleration`)** | `22000 steps/s²` | **110.0 mm/s²** | 線性加減速斜率 |
| **起跳速度 (`Min Speed`)** | `400 steps/s` | **2.0 mm/s** | 避免低速共振與靜摩擦卡頓 |
| **加速至極速耗時** | — | **約 0.75 秒** | $(17000 - 400) \div 22000$ |
| **單趟加速（或減速）距離** | — | **約 32.8 mm** | 單次行程需 $> 65.6\text{ mm}$ 才會達到 85 mm/s 極速 |
| **100 mm 全程移動耗時** | — | **約 1.91 秒** | 含加速段、等速巡航段與減速段 |

---

## 3. STM32CubeMX (`.ioc`) 設定

若需重新產生初始化程式碼，請務必確認以下硬體參數未被覆蓋：

### 1. `TIM3` 定時器設定（脈衝產生核心）
* **Clock Source**：Internal Clock
* **Prescaler (PSC)**：`89`（計數頻率約 $933.3\text{ kHz}$，解析度約 $1.07\ \mu\text{s}$）
* **Counter Mode**：Up
* **Period (ARR)**：`499`（初始值，實際運轉時由 `stepper.c` 依加減速曲線動態寫入）
* **Auto-Reload Preload**：**`Enable`**（**重要**：開啟預載緩衝可防止高速動態修改 `ARR` 時發生計數器溢位延遲，消除高頻抖動與失步）

### 2. NVIC 中斷優先權配置（防脈衝抖動與 FreeRTOS 衝突）
為確保步進脈衝不被通訊中斷延遲，同時符合 FreeRTOS 的 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`（預設門檻 `5`）規範，優先權配置如下：

| 中斷名稱 | Preemption Priority | Sub Priority | 設定原因 |
| :--- | :---: | :---: | :--- |
| **`TIM3 global interrupt`** | **`1`** | `0` | **最高優先權**，可隨時搶佔通訊中斷，確保脈衝時序精準 |
| `USART2 global interrupt` | **`5`** | `0` | 低於 `TIM3`，且 $\ge 5$ 以安全呼叫 FreeRTOS API |
| `DMA1 stream5 global interrupt` | **`5`** | `0` | micro-ROS RX DMA，避免拖慢步進中斷 |
| `DMA1 stream6 global interrupt` | **`5`** | `0` | micro-ROS TX DMA，避免拖慢步進中斷 |
| `EXTI line[15:10] interrupts` | **`5`** | `0` | 外部按鍵 / 限位開關中斷 |

### 3. `USART2` 與 DMA 設定
* **Baud Rate**：`115200 Bits/s`（8-N-1，無硬體流控）
* **DMA Settings**：新增 `USART2_RX`（`DMA1 Stream 5`，Circular 模式）與 `USART2_TX`（`DMA1 Stream 6`，Normal 模式）。

---

## 4. 韌體程式架構說明

### 程式碼保護規範
* 所有手寫邏輯皆集中於 `Core/Src/main.c` 的 `/* USER CODE BEGIN ... */` 與 `/* USER CODE END ... */` 區塊內，`freertos.c` 維持空白不啟用，避免修改 `.ioc` 存檔時被 CubeMX 自動清除。
* **傳輸層與記憶體配置**：`cubemx_transport_*` 與 `microros_*` 僅在 `main.c` 的 `PFP` 區塊做函式宣告，實際定義由 `micro_ros_stm32cubemx_utils` 內的 `dma_transport.c` 與 `microros_allocators.c` 提供，切勿在 `main.c` 重複實作。

### 執行流程 (`StartDefaultTask`)
1. **硬體初始化**：在 `main()` 的 `USER CODE BEGIN 2` 呼叫 `Stepper_Init(&htim3)`（`TIM3` 的啟停完全交由 `stepper.c` 內部狀態機控制，外部不額外呼叫 `HAL_TIM_Base_Start_IT`）。
2. **等待 Agent 連線**：迴圈執行 `rmw_uros_ping_agent(100, 1)`，未連上時板載 **`LD2` 每 0.5 秒閃爍一次**；連線成功後 **`LD2` 轉為恆亮**。
3. **主迴圈排程**：
   * 呼叫 `rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10))` 處理訂閱訊息（不檢查 `RCL_RET_TIMEOUT` 以免無訊息時誤觸發 `Error_Handler()`）。
   * 每 `100 ms`（`10 Hz`）讀取 `Stepper_GetCurrentHeightMM()` 並透過 `/current_height` 發佈當前高度。
4. **中斷回呼**：`HAL_TIM_PeriodElapsedCallback()` 偵測到 `TIM3` 溢位時，直接呼叫 `Stepper_TIM_ISR_Handler()` 推進步進狀態機。

---

## 5. ROS 2 通訊介面

* **節點名稱 (Node)**：`/stm32_stepper_node`

| 話題名稱 (Topic) | 方向 (STM32 視角) | 訊息型別 (Message Type) | 頻率 / 觸發方式 | 說明 |
| :--- | :--- | :--- | :--- | :--- |
| **`/target_height`** | Subscriber (訂閱) | `std_msgs/msg/Float32` | 事件觸發 (`ON_NEW_DATA`) | 設定滑台目標絕對高度（單位：**mm**） |
| **`/current_height`** | Publisher (發佈) | `std_msgs/msg/Float32` | **10 Hz** 週期發佈 | 回報滑台當前即時高度（單位：**mm**） |

---

## 6. 環境啟動與操作指令

### 步驟 1：將 Nucleo USB 掛載至 WSL2（Windows 系統管理員 PowerShell）
```powershell
# 1. 查詢 ST-Link 的 BUSID（例如 1-4）
usbipd list

# 2. 掛載進 WSL（加上 --auto-attach 可在重新插拔時自動重連，需保持視窗開啟）
usbipd attach --wsl --auto-attach --busid <你的BUSID>
```

### 步驟 2：在 WSL2 啟動 micro-ROS Agent
```bash
# 確認序列埠裝置名稱（通常為 /dev/ttyACM0）
ls -l /dev/ttyACM*

# 清除殘留容器並啟動 Humble 版 Serial Agent
docker rm -f $(docker ps -aq --filter ancestor=microros/micro-ros-agent:humble) 2>/dev/null
docker run -it --rm --privileged --net=host \
  -v /dev:/dev \
  microros/micro-ros-agent:humble serial --dev /dev/ttyACM0 -b 115200
```
> 啟動 Agent 並顯示 `running... | fd: 3` 後，按一下 Nucleo 板子上的黑色 **`RESET`** 鈕，終端機將在 2 秒內印出 `session established` 並建立話題。

### 步驟 3：ROS 2 控制與監控測試
```bash
# 查看話題清單（若未即時更新可先執行 ros2 daemon stop）
ros2 topic list

# 監看滑台即時高度 (mm)
ros2 topic echo /current_height

# 命令滑台移動至 50.0 mm 高度
ros2 topic pub --once /target_height std_msgs/msg/Float32 "{data: 50.0}"

# 命令滑台返回 0.0 mm 原點
ros2 topic pub --once /target_height std_msgs/msg/Float32 "{data: 0.0}"
```

---

## 7. 常見問題與故障排除 (Troubleshooting)

1. **Agent 卡在 `running... | fd: 3` 沒有反應**
   * **順序問題**：必須先啟動 Docker Agent，再按 Nucleo 板子上的黑色 `RESET` 鈕；確認板載 `LD2` 是否有閃爍。
   * **Windows 電腦待機喚醒後斷線**：Windows 休眠會切斷 ST-Link 供電並導致 WSL2 的 `vhci_hcd` USB/IP 驅動假死。請依序執行：
     1. 實體拔除 Nucleo USB 線等待 5 秒再插回（重啟板載 ST-Link 晶片）。
     2. 檢查 `/dev/ttyACM*` 編號是否跳成 `ttyACM1`，並確認無背景程式佔用（`sudo fuser -v /dev/ttyACM*`）。
     3. 若仍無封包傳輸，在 Windows PowerShell 執行 `wsl --shutdown` 重啟 WSL2 後再重新 `usbipd attach`。
2. **`ros2 topic list` 未顯示最新話題**
   * 同名節點重啟後 ROS 2 背景服務快取可能延遲，執行 `ros2 daemon stop` 後再重新查詢即可。
3. **滑台高速運轉時出現頓挫、異音或失步**
   * 檢查 `MX_TIM3_Init()` 內的 `AutoReloadPreload` 是否為 `TIM_AUTORELOAD_PRELOAD_ENABLE`。
   * 檢查 NVIC 設定，確認 `TIM3` 的 Preemption Priority 數字（`1`）嚴格小於 `USART2` 與 `DMA1`（`5`）。
   * 若垂直負載較重導致 1275 RPM（`17000 steps/s`）力矩不足，可適度下調 `Max Speed` 至 `12000 ~ 14000 steps/s`（60 ~ 70 mm/s）保留安全餘裕。