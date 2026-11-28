# DTI Inverter CAN Controller, Codec & Telemetry Library (C++17)

本專案依據 **DTI Inverter CAN Manual V2.5**（HV-500 / HV-550 / HV-850）、**`hv500_can2_map_v25_SID.dbc`** 與 **`DTI_Inverter_VCU_CAN_Matrix_V2.xlsx`** 實作，專為電動車控制單元（VCU）主程式設計，提供高階人性化控制介面與底層 CAN 編解碼功能。

---

## 📌 功能特色

1. **高階人性化封裝（`DTI::InverterController`）**：
   - 不需了解 Packet ID、Big-Endian 轉換、縮放倍率、Bitmask 或煞車限流負號規則，即可直接控制逆變器與讀取狀態。
   - 支援 **Callback 發送模式**（自動呼叫 VCU CAN TX 函式）與 **純回傳 `CANFrame` 模式**（回傳封包交由外部排程發送）。
   - 內建 **開機序列（`buildStartupSequence`）**、**Timeout 後 Drive Enable 自動恢復（`withDriveEnableGuard`）**、**DO1~DO4 狀態保持**、**急停（`emergencyStop`）** 與 **極對數機械 RPM 自動換算**。
2. **極簡 VCU 通用 `CANFrame` 格式**：
   - 直接輸出與接收與 `EM-IVT` / 常見 VCU 驅動一致的 POD 結構，無需額外轉型：
     ```cpp
     struct CANFrame {
         uint32_t id;
         uint8_t  dlc;
         uint8_t  data[8];
     };
     ```
3. **完整支援 Manual V2.5 與 SID / EID 雙模式**：
   - 預設採用 **Standard 11-bit ID (SID)**（符合 `hv500_can2_map_v25_SID.dbc` 與 11-bit CANopen 匯流排格式），並可選切 **Extended 29-bit ID (EID)**。
   - **VCU 控制指令（`0x01` ~ `0x0C`，共 12 條）**：全數採用 **DLC = 8、未使用位元組填 `0xFF`**（依 Manual Ch.2.4），並內建**上下限 Clamp 與 `NaN` 防護**，避免觸發 `CAN_CMD_ERR (0x09)`。
   - **逆變器遙測廣播（`0x1F` ~ `0x26`，共 8 組）**：完整解碼轉速、占空比、電壓、AC/DC 電流、IGBT/馬達溫度、故障碼、FOC Id/Iq、油門/煞車、具名 `DigitalIOStatus`（`di1..di4`, `do1..do4`）與 `LimitFlags`（11 項降額限制旗標）。
4. **純標準 C++17、硬體無關**：
   - 零第三方相依性，可整合至 PCAN、Kvaser、Linux SocketCAN、CANopen 匯流排或各類 VCU 平台。
   - 內建選用模組 `DTI::Logger`（Telemetry CSV、Raw CAN CSV、終端即時儀表板）。

---

## 📂 專案架構

```text
DTI_CAN_Code/
├── include/
│   └── dti_can/
│       ├── dti_types.hpp        // CANFrame POD、常數、Enum、DigitalIOStatus、LimitFlags、InverterState
│       ├── dti_codec.hpp        // 底層無狀態編解碼器（SID/EID、Big-Endian、12 條指令 + 8 組遙測）
│       ├── dti_receiver.hpp     // 執行緒安全遙測聚合器（超時偵測、Fault/Update Callbacks）
│       ├── dti_controller.hpp   // 【推薦】VCU 高階人性化控制器封裝（InverterController）
│       ├── dti_logger.hpp       // CSV 數據記錄器與終端儀表板（選用）
│       └── dti_can.hpp          // 主標頭檔（一次引入全部模組）
├── src/
│   ├── dti_codec.cpp
│   ├── dti_receiver.cpp
│   ├── dti_controller.cpp
│   └── dti_logger.cpp
├── examples/
│   ├── test_codec.cpp           // 單元測試（含 DBC SID ID、Manual V2.5 範例、86 項驗證）
│   └── demo_integration.cpp     // VCU 主程式整合範例
├── CMakeLists.txt
├── Makefile
└── README.md
```

---

## 📊 CAN 通訊協定規格（Manual V2.5）

### 1. CAN ID 編址格式
- **Standard 11-bit ID (SID，預設)**：
  - `CAN_ID = (Packet_ID << 5) | (Node_ID & 0x1F)`
  - 有效 Node ID：`1 ~ 30`（預設 `4`，對應 DBC），廣播：`31 (0x1F)`，`0` 會被拒絕（同時防止誤收 CANopen NMT `0x000` / SYNC `0x080`）。
- **Extended 29-bit ID (EID，可切換)**：
  - `CAN_ID = (Packet_ID << 8) | (Node_ID & 0xFF)`
  - 有效 Node ID：`1 ~ 254`，廣播：`255 (0xFF)`，`0` 會被拒絕。
- **位元組順序**：**Big-Endian (Motorola)**；所有傳送封包皆為 **8 Bytes**，未使用位元組填 `0xFF`。

> **CANopen 匯流排共存注意**：DTI CAN2 為 DTI 自訂 11-bit 協定（非 CiA 402 CANopen）。當 Node ID 設為 `4` 時，`0x0C Drive Enable` 的 CAN ID 為 `0x184`，請避免與同匯流排上 Node ID = 4 之 CANopen 節點的 TPDO1 (`0x184`) 衝突。

---

### 2. VCU 控制指令（VCU → Inverter，`0x01` ~ `0x0C`）

| Packet ID | SID (Node 4) | 指令名稱 | 資料區 | 型態 | Scale | 合法範圍 | 單位 | 說明 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **`0x01`** | `0x024` (36) | Set AC Current | Bytes 0-1 | int16 | 10 | `-850 ~ 850` | Apk | 目標交流相電流（正/負代表扭力方向） |
| **`0x02`** | `0x044` (68) | Set Brake Current | Bytes 0-1 | int16 | 10 | `0 ~ 850` | Apk | 回充煞車電流（**僅接受正值**） |
| **`0x03`** | `0x064` (100) | Set ERPM | Bytes 0-3 | int32 | 1 | `-100000 ~ 100000` | ERPM | 目標電轉速（`Motor RPM × 極對數`） |
| **`0x04`** | `0x084` (132) | Set Position | Bytes 0-1 | int16 | 10 | `0 ~ 359` | deg | 馬達位置保持（需安裝編碼器） |
| **`0x05`** | `0x0A4` (164) | Set Relative Current | Bytes 0-1 | int16 | 10 | `-100 ~ 100` | % | 相對電流油門百分比 |
| **`0x06`** | `0x0C4` (196) | Set Rel Brake Current | Bytes 0-1 | int16 | 10 | `0 ~ 100` | % | 相對回充煞車百分比（**僅接受正值**） |
| **`0x07`** | `0x0E4` (228) | Set Digital Output | Byte 0 | uint8 | 1 | `bits 0..3` | Bitmask | 控制 DO1 ~ DO4（1: HIGH, 0: LOW） |
| **`0x08`** | `0x104` (260) | Set Max AC Current | Bytes 0-1 | int16 | 10 | `0 ~ 850` | Apk | 動態最大 AC 驅動電流上限 |
| **`0x09`** | `0x124` (292) | Set Max AC Brake Current | Bytes 0-1 | int16 | 10 | **`-850 ~ 0`** | Apk | 動態最大 AC 煞車電流上限（**必須負值**） |
| **`0x0A`** | `0x144` (324) | Set Max DC Current | Bytes 0-1 | int16 | 10 | `0 ~ 850` | Adc | 動態最大 DC 放電電流上限（BMS 保護） |
| **`0x0B`** | `0x164` (356) | Set Max DC Brake Current | Bytes 0-1 | int16 | 10 | **`-850 ~ 0`** | Adc | 動態最大 DC 回充電流上限（**必須負值**） |
| **`0x0C`** | `0x184` (388) | Drive Enable | Byte 0 | uint8 | 1 | `0` 或 `1` | Enum | `1`: 允許驅動, `0`: 禁止驅動 |

> 使用 `InverterController::setMaxAcBrakeCurrentLimit()` / `setMaxDcBrakeCurrentLimit()` 時，傳入正值（如 `100.0f`）或負值（如 `-100.0f`）皆會自動安全轉為負值編碼。

---

### 3. 逆變器遙測廣播（Inverter → VCU，`0x1F` ~ `0x26`）

| Packet ID | SID (Node 4) | 訊息名稱 | 週期 | 主要訊號 |
| :--- | :--- | :--- | :--- | :--- |
| **`0x1F`** | `0x3E4` (996) | General Data 6 | 20 ms | `Control_Mode` (B0), `Target_Iq` (B1-2, /10), `Motor_Position` (B3-4, /10), `isMotorStill` (B5) |
| **`0x20`** | `0x404` (1028) | General Data 1 | 10 ms | `Real_ERPM` (B0-3), `Duty_Cycle` (B4-5, /10), `Input_Voltage` (B6-7) |
| **`0x21`** | `0x424` (1060) | General Data 2 | 10 ms | `AC_Current` (B0-1, /10), `DC_Current` (B2-3, /10) |
| **`0x22`** | `0x444` (1092) | General Data 3 | 100 ms | `Controller_Temp` (B0-1, /10), `Motor_Temp` (B2-3, /10), `Fault_Code` (B4, `0x00~0x0A`) |
| **`0x23`** | `0x464` (1124) | General Data 4 | 20 ms | `Id_Current` (B0-3, /100), `Iq_Current` (B4-7, /100) |
| **`0x24`** | `0x484` (1156) | General Data 5 | 100 ms | `Throttle` (B0), `Brake` (B1), `Digital_IOs` (B2: bits 0-3 DI1~4 / bits 4-7 DO1~4), `Drive_Enable` (B3), `Limit_Flags` (B4-5), `CAN_Map_Version` (B7) |
| **`0x25`** | `0x4A4` (1188) | Config & Avail AC | 100 ms | `Max_AC_Configured/Available`, `Min_AC_Configured/Available` (/10 Apk) |
| **`0x26`** | `0x4C4` (1220) | Config & Avail DC | 100 ms | `Max_DC_Configured/Available`, `Min_DC_Configured/Available` (/10 Adc) |

---

## 🔄 控制流程說明（Manual Section 4.3.2）

1. **DTI CAN Tool 前置設定**：需啟用 `Enable CAN2`、`Send CAN2 Status` 與 `Drive enable via CAN2`。
2. **開機初始化**：送出 AC/DC 電流上限（`0x08`~`0x0B`），並送出 `0x0C Drive Enable = 1`。
3. **週期控制**：每 **10 ~ 50 ms**（需小於 Timeout 的一半）持續送出控制指令以重置逆變器軟體 Timeout。
4. **斷線 / Timeout 恢復**：若超時，逆變器會自動切為 Free Running 並清除 Drive Enable；重新控制前必須再送一次 `0x0C Drive Enable = 1`（使用 `withDriveEnableGuard()` 會自動補送）。
5. **安全停機 / 急停**：先送 `Set AC Current = 0 A`，再送 `Drive Enable = 0`（呼叫 `emergencyStop()` 一次完成）。

---

## 🚀 VCU 主程式整合範例

只需 `#include "dti_can/dti_can.hpp"`：

```cpp
#include "dti_can/dti_can.hpp"

// 1. 建立控制器（Node ID = 4、11-bit SID、馬達極對數 = 5）
DTI::InverterConfig cfg{};
cfg.node_id         = 4;
cfg.id_mode         = DTI::CanIdMode::STANDARD_11BIT;
cfg.pole_pairs      = 5;
cfg.comm_timeout_ms = 500;

// 綁定 VCU 底層 CAN 發送函式（只需處理 struct CANFrame {id, dlc, data[8]}）
DTI::InverterController inverter(cfg, [](const DTI::CANFrame& txFrame) {
    return myVcuCanSend(txFrame.id, txFrame.data, txFrame.dlc);
});

// 2. 開機初始化（設定上下限 + Drive Enable；煞車限流正負值皆可，自動轉負）
inverter.buildStartupSequence(200.0f, 100.0f, 150.0f, 50.0f);

// 3. CAN RX 收到封包時直接丟入
void onCanRx(const DTI::CANFrame& rxFrame) {
    inverter.onCanReceive(rxFrame);
}

// 4. VCU 10ms 主迴圈控制
void vcuControlLoop10ms(float targetTorqueAmps) {
    if (!inverter.isOnline() || inverter.hasFault()) {
        inverter.emergencyStop();
        return;
    }

    // 自動檢查是否因 Timeout 被清除 Drive Enable，需要時自動補送 0x0C
    inverter.withDriveEnableGuard(
        DTI::Codec::encodeSetAcCurrent(targetTorqueAmps, cfg.node_id, cfg.id_mode)
    );

    // 人性化讀取即時資訊
    float rpm      = inverter.getMechanicalRpm();
    float vdc      = inverter.getDcVoltage();
    bool  derating = inverter.getLimits().motor_temp_limit;
    bool  di1High  = inverter.getDigitalIO().di1;
}
```

> 若不想使用 Callback，可直接不傳第二個參數建立 `DTI::InverterController inverter(cfg);`，所有控制函式皆會直接回傳 `DTI::CANFrame` 或 `std::vector<DTI::CANFrame>`，再交由你的 CAN 佇列發送。

---

## 🛠️ 編譯與測試

### 使用 Makefile（g++）
```bash
# 編譯並執行 86 項單元測試
make test

# 編譯並執行 VCU 整合範例
make demo
```

### 使用 CMake
```bash
mkdir build && cd build
cmake ..
cmake --build .
./dti_test
./dti_demo
```
