# STM32F446RE + micro-ROS 步進滑台控制系統 (FSK30)

本專案基於 **STM32 Nucleo-F446RE** 與 **FreeRTOS + micro-ROS**，透過硬體定時器中斷（`TIM3`）產生精準的梯形加減速脈衝，驅動 **A4988** 與 **FSK30 梯形螺桿滑台**進行高響應閉迴路高度定位，並透過 ROS 2 話題接收目標高度與回報即時位置。

---

## 1. 硬體架構與完整接線配置

### 1.1 機構與驅動規格
* **微控制器**：STM32 Nucleo-F446RE（SYSCLK 84 MHz / APB1 Timer Clock 84 MHz）
* **滑台模組**：FSK30 梯形螺桿線性滑台（導程 Lead = **4 mm**）
* **步進馬達**：35 步進馬達（NEMA 14，二相四線式，步距角 $1.8^\circ$，全步 200 steps/rev）
* **馬達驅動器**：A4988 步進馬達驅動模組（設定為 **1/4 細分**）

### 1.2 Nucleo-F446RE 與 A4988 腳位對照表
| 訊號 / 功能名稱 | Nucleo-F446RE 腳位 | 連接至 A4988 腳位 | 接線方式與說明 |
| :--- | :--- | :--- | :--- |
| `Motor_step` | `GPIOA`（依 `.ioc` 定義） | **`STEP`** | 實體杜邦線（`GPIO_Output` 推挽輸出，預設 Low） |
| `Motor_dir` | `GPIOA`（依 `.ioc` 定義） | **`DIR`** | 實體杜邦線（`GPIO_Output` 推挽輸出，預設 Low） |
| 邏輯電源 | **`3V3`** | **`VDD`** | 實體杜邦線，提供 A4988 內部邏輯電路 3.3V 電源 |
| 邏輯接地 | **`GND`** | **`GND`**（邏輯側） | 實體杜邦線，需與外部馬達電源負極共地 |
| 驅動致能（常駐開啟） | **`GND`** | **`EN`** | **實體杜邦線直接接 `GND`**（低電位有效；讓馬達在靜止時維持保持力矩，防止垂直滑台因自重下滑） |
| 休眠與重置腳位 | —（模組內部跳線） | **`RESET`** 與 **`SLEEP`** | **兩腳直接短接**（或共同接至 `3V3`），解除 A4988 預設休眠鎖定狀態 |
| 1/4 細分設定 | —（模組內部跳線） | **`MS1` / `MS2` / `MS3`** | `MS1 = GND`、`MS2 = 3V3`、`MS3 = GND`（每圈 $200 \times 4 = 800\text{ steps}$） |
| 動力電源 | 外部 12V～24V DC（`+` / `-`） | **`VMOT`** / **`GND`**（動力側） | 實體電源線，**兩腳之間必須並聯 47µF～100µF（耐壓 $\ge 35\text{V}$）電解電容** |
| `USART2_TX` / `RX` | `PA2` / `PA3` | —（不需外接線） | Nucleo PCB 內部已直連 ST-Link VCP，插上 USB 即自動通訊（`D1`/`D0` 預設斷路勿接） |
| `LD2` 狀態燈 | `PA5` | —（不需外接線） | Nucleo PCB 內部已直連板載綠色 LED（與 `D13` 相通，外接模組請避開 `D13`） |

### 1.3 步進馬達四條線圈接線 (`1A`、`1B`、`2A`、`2B`)
35 二相四線步進馬達內部有兩組獨立線圈（A 相與 B 相），需成對接入 A4988 的輸出端：
(黑, 綠, 紅, 藍) $\rightarrow$ (2B, 2A, 1A, 1B)

| A4988 輸出腳位 | 連接目標 | 說明 |
| :--- | :--- | :--- |
| **`1A`、`1B`** | 步進馬達 **第一組線圈（Phase A）** 兩端 | 同一組線圈的兩條線接在 `1A` 與 `1B`（極性可互換） |
| **`2A`、`2B`** | 步進馬達 **第二組線圈（Phase B）** 兩端 | 另一組獨立線圈的兩條線接在 `2A` 與 `2B`（極性可互換） |

* **如何判別哪兩條是同一組線圈**（不同廠牌線色定義不同，切勿只看顏色盲接）：
  1. **三用電表量測（推薦）**：將電表轉至蜂鳴檔或歐姆檔，任選兩條馬達線量測；**會導通蜂鳴（電阻約數歐姆）的兩條線即為同一組線圈**，剩下兩條則為另一組。
  2. **無電表判別法**：斷電狀態下將任意兩條馬達線金屬頭短接，用手轉動滑台螺桿；若感覺阻力明顯變大、轉動卡頓，代表這兩條就是同一組線圈。
* **移動方向相反時如何調整**：先**完全關閉 `VMOT` 與 USB 電源**，只需將 **`1A` 與 `1B` 兩條線對調**（或將整排 4-pin 杜邦接頭旋轉 $180^\circ$ 重插），即可反轉滑台升降方向。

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

---

## ⚠️ 安全與操作注意事項 (Safety & Operating Precautions)

### 1. 標準開電與斷電順序（務必遵守）
錯誤的上下電順序容易導致馬達暴衝或感應突波擊穿驅動晶片，操作時請嚴格依照以下順序：

* **開電順序（Power-On Sequence）**
  1. **斷電接線與檢查**：確認所有電源均已關閉，檢查 `VMOT`、`VDD`、`GND` 極性無誤且與 Nucleo 共地。
  2. **先供邏輯電源**：插上 Nucleo-F446RE 的 USB 線（提供 `3.3V` 邏輯電位給 A4988 `VDD`、`RESET` 與 `SLEEP`）。
  3. **啟動通訊端**：在 WSL 啟動 `micro-ros-agent`，並按一下 Nucleo 黑色 `RESET` 鈕確認 `LD2` 轉為恆亮。
  4. **最後開馬達動力電源**：確認通訊正常且無異常發熱後，再開啟外部步進馬達電源供應器（`VMOT` 12V～24V）。
* **斷電順序（Power-Off Sequence）**
  1. **先關馬達動力電源**：確認滑台已完全停止運動後，先關閉 `VMOT` 外部電源，並等待 3～5 秒讓電容放電完畢。
  2. **再斷邏輯電源**：最後再拔除 Nucleo 的 USB 線或關閉電腦端程式。

### 2. 硬體接線與 A4988 保護規範
* **嚴禁帶電熱插拔馬達線圈**：在 `VMOT` 仍有供電的狀態下，**絕對禁止**拔插 A4988 的 `1A`、`1B`、`2A`、`2B` 四條馬達線（或接觸不良鬆脫），否則線圈產生的反向電動勢突波會瞬間燒毀 A4988 晶片。
* **電源端必裝去耦電容**：在 A4988 的 `VMOT` 與 `GND` 腳位之間，**必須並聯一顆 47µF～100µF（耐壓 35V 以上）電解電容**（注意正負極方向），用以吸收電源接通瞬間的 LC 突波。
* **調降 35 步進馬達的限流值 ($V_{\text{ref}}$)**：35 步進馬達（NEMA 14）額定電流較小（通常為 `0.4A ~ 0.8A`）。上電測試前務必先用三用電表量測 A4988 十字電位器對 `GND` 的電壓 $V_{\text{ref}}$，依模組檢流電阻 $R_{\text{sense}}$ 調整至額定電流的 70%～80%（公式：$I_{\text{max}} = \frac{V_{\text{ref}}}{8 \times R_{\text{sense}}}$），避免馬達或驅動器過熱燒毀。
* **邏輯與動力電源共地**：外部馬達電源供應器的負極（`-`）必須與 Nucleo-F446RE 的 `GND` 確實相連，否則 `STEP` / `DIR` 訊號基準電位飄移會造成亂步或無法作動。

### 3. 機構行程與高速測試安全
* **開機原點認知**：在尚未啟用限位開關自動歸零前，每次按下 Nucleo `RESET` 鈕都會將**滑台當下停留的實體位置設為 `0.0 mm`**。發送 `/target_height` 指令前，請先目測確認剩餘滑軌長度大於目標移動距離，避免撞擊端蓋。
* **先低速確認方向、再切高速**：每次重新接線或修改 `stepper.c` 後，建議先將速度上限暫時調低（例如 `3000 steps/s`）並發送短距離測試（如 `10.0 mm`），確認滑台移動方向與 `/current_height` 增減一致後，再恢復至 `17000 steps/s`（85 mm/s）高速運行。