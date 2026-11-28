# DTI Inverter CAN 函式庫使用手冊（VCU 整合指南）

這份手冊給 **不需要看懂底層 CAN 封包與位元組編碼** 的 VCU 開發者使用。只要照著以下步驟，就可以直接在車上的 VCU 主程式完成 **解譯逆變器資料** 與 **發送控制指令**。

---

## 1. 接入前準備

### 1.1 需要引入的檔案
把 `include/dti_can/` 與以下 3 個核心 `.cpp` 加入你的 VCU 專案即可（如果不需要寫 CSV 檔，可以不用編譯 `dti_logger.cpp`）：
- `src/dti_codec.cpp`
- `src/dti_receiver.cpp`
- `src/dti_controller.cpp`

程式碼中只需要 `#include` 一個標頭檔：
```cpp
#include "dti_can/dti_can.hpp"
```

### 1.2 CAN 封包介面格式
本函式庫收發只使用這個極簡結構（與 `EM-IVT` 相同）：
```cpp
struct CANFrame {
    uint32_t id;       // 11-bit 標準 CAN ID（預設）或 29-bit 延伸 ID
    uint8_t  dlc;      // 資料長度（發送固定為 8）
    uint8_t  data[8];  // 資料內容
};
```

### 1.3 初始化控制器（只要做一次）
在 VCU 開機初始化時建立一個 `DTI::InverterController` 物件：
```cpp
DTI::InverterConfig cfg{};
cfg.node_id         = 4;                               // Inverter 的 Node ID（1~30，DBC 預設為 4）
cfg.id_mode         = DTI::CanIdMode::STANDARD_11BIT;  // 11-bit 標準幀（預設）
cfg.pole_pairs      = 5;                               // 馬達極對數（用來自動把 ERPM 換成真實 RPM）
cfg.comm_timeout_ms = 500;                             // 超過 500ms 沒收到訊號視為斷線

// 方式 A（推薦）：綁定 VCU 的 CAN 發送函式，之後呼叫控制函式就會自動發送
DTI::InverterController inverter(cfg, [](const DTI::CANFrame& txFrame) {
    return vcuCanBusSend(txFrame.id, txFrame.data, txFrame.dlc);
});

// 方式 B：不綁定 Callback，呼叫控制函式時會回傳 CANFrame 讓你自己發送
// DTI::InverterController inverter(cfg);
```

---

## 2. 如何「解譯」Inverter 回傳的資料（RX）

### 2.1 推薦做法：直接用 `InverterController`（自動整合全部 8 種封包）

只要在你的 CAN 接收函式（或中斷 / 接收執行緒）中，把收到的每個 CAN 封包丟進 `onCanReceive()`：
```cpp
void onVcuCanRx(const DTI::CANFrame& rxFrame) {
    // 若這筆封包屬於這個 Inverter，會自動解碼並更新內部狀態，回傳 true
    // 若不是（例如 BMS、IVT 或 CANopen 其他節點的封包），會安全忽略並回傳 false
    inverter.onCanReceive(rxFrame);
}
```

接著在 VCU 主迴圈的任何地方，直接呼叫人性化函式讀取最新數值：
```cpp
// 1. 連線與安全狀態
bool online       = inverter.isOnline();             // 是否在線（超過 comm_timeout_ms 自動變 false）
bool driveEnabled = inverter.isDriveEnabled();       // 逆變器目前是否處於允許驅動狀態
bool hasFault     = inverter.hasFault();             // 是否有故障
const char* fault = inverter.getFaultDescription();  // 故障中文/英文說明（如 "Over Temp Motor"）

// 2. 常用物理量（已自動換算成真實單位）
float rpm         = inverter.getMechanicalRpm();     // 馬達真實機械轉速 (RPM)
int32_t erpm      = inverter.getErpm();              // 電轉速 (ERPM)
float vdc         = inverter.getDcVoltage();         // 直流母線電壓 (V)
float acCurrent   = inverter.getAcCurrent();         // 交流相電流 (Apk)
float dcCurrent   = inverter.getDcCurrent();         // 直流母線電流 (Adc)
float invTemp     = inverter.getControllerTemp();    // 逆變器 IGBT 溫度 (°C)
float motorTemp   = inverter.getMotorTemp();         // 馬達溫度 (°C)

// 3. 降額 / 保護限制旗標（不用自己做位元運算！）
DTI::LimitFlags lim = inverter.getLimits();
if (lim.anyActive()) {
    if (lim.motor_temp_limit)    { /* 馬達過溫降額中 */ }
    if (lim.igbt_temp_limit)     { /* 逆變器過溫降額中 */ }
    if (lim.dc_current_limit)    { /* DC 限流中 */ }
    if (lim.input_voltage_limit) { /* 電壓限制中 */ }
    if (lim.power_limit)         { /* 功率限制中 */ }
}

// 4. 數位 I/O 腳位狀態（DI1~DI4, DO1~DO4）
DTI::DigitalIOStatus io = inverter.getDigitalIO();
bool di1 = io.di1;  // Digital Input 1
bool do1 = io.do1;  // Digital Output 1

// 5. 若需要一次取得完整快照（含 FOC Id/Iq、油門/煞車、可用最大電流等）
DTI::InverterState state = inverter.getState();
float availMaxAc = state.max_ac_available_apk;
float availMaxDc = state.max_dc_available_adc;
```

#### 註冊「故障即時通知」Callback（選用）
只要逆變器故障碼發生變化，就會立刻觸發通知：
```cpp
inverter.receiver().onFault([](DTI::FaultCode code, const char* desc) {
    if (code != DTI::FaultCode::NONE) {
        printf("[FAULT] Inverter error: %s\n", desc);
        // 在此執行降載或急停處理
    }
});
```

---

### 2.2 進階做法：只解譯單一筆 CAN 封包（不存狀態）
如果你只想把一筆 `CANFrame` 單純解譯出來（例如寫離線 Log 分析工具），可直接呼叫 `DTI::Codec::decodeTelemetryFrame()`：
```cpp
DTI::InverterPacketId pktId;
uint8_t nodeId = 0;
DTI::TelemetryPacket decoded;

if (DTI::Codec::decodeTelemetryFrame(rxFrame, pktId, nodeId, decoded)) {
    if (pktId == DTI::InverterPacketId::GENERAL_DATA_1) {
        const auto& gd1 = std::get<DTI::GeneralData1>(decoded);
        printf("ERPM=%d, Duty=%.1f%%, Vdc=%.1fV\n",
               gd1.real_erpm, gd1.duty_cycle_pct, gd1.input_voltage_v);
    }
}
```

---

## 3. 如何「發送控制指令」給 Inverter（TX）

### 3.1 DTI Inverter 正確上車控制流程（必讀）

依照 **DTI Manual V2.5 Section 4.3.2**：
1. **DTI CAN Tool 確認已勾選**：`Enable CAN2`、`Send CAN2 Status`、`Drive enable via CAN2`。
2. **開機步驟**：先設定電流安全上限，再送出 **Drive Enable = 1**（逆變器上電預設是禁止驅動的）。
3. **週期控制**：在行駛時，必須**每 10 ~ 50 ms 持續送出控制指令**（必須快於 DTI 設定的 Timeout 時間的一半），否則逆變器會判定通訊逾時，進入空轉（Free Running）並**自動把 Drive Enable 關掉**。
4. **逾時恢復**：只要發生過 Timeout，必須**重新送一次 Drive Enable = 1** 才能恢復出力（下方提供的 `withDriveEnableGuard()` 會自動幫你檢查並補送）。
5. **停機 / 急停**：呼叫 `emergencyStop()`，會依序送出 `0 A` 與 `Drive Enable = 0`。

---

### 3.2 標準開機與行駛主迴圈範例

```cpp
// ==================== [步驟 1] 車輛上電 / 進入 Ready 狀態 ====================
// 一次設定好 AC/DC 驅動與煞車電流上限，並送出 Drive Enable = 1
// 注意：煞車上限填正數（例如 100.0f、50.0f）即可，底層會自動安全轉為負值！
inverter.buildStartupSequence(
    200.0f,  // 最大 AC 驅動電流 (Apk)
    100.0f,  // 最大 AC 煞車電流 (Apk，自動編碼為 -100 Apk)
    150.0f,  // 最大 DC 放電電流 (Adc)
    50.0f    // 最大 DC 回充電流 (Adc，自動編碼為 -50 Adc)
);

// ==================== [步驟 2] 每 10ms 執行一次的 VCU 主迴圈 ====================
void vcuLoop10ms(float pedalTorqueAmps, float regenBrakeAmps, bool isBraking) {
    // 安全檢查：斷線或發生故障時立即急停
    if (!inverter.isOnline() || inverter.hasFault()) {
        inverter.emergencyStop();
        return;
    }

    if (isBraking) {
        // 煞車回充控制（僅接受正值 0 ~ 850 Apk）
        inverter.setBrakeCurrent(regenBrakeAmps);
    } else {
        // 扭力電流控制（自動保護：若剛剛發生過 Timeout 被關掉 Drive Enable，會自動補送 0x0C）
        auto cmd = DTI::Codec::encodeSetAcCurrent(
            pedalTorqueAmps,
            inverter.getConfig().node_id,
            inverter.getConfig().id_mode
        );
        inverter.withDriveEnableGuard(cmd);
    }
}

// ==================== [步驟 3] 熄火 / 急停 ====================
void onEmergencyStop() {
    inverter.emergencyStop(); // 立即送出 0A + Drive Disable
}
```

---

### 3.3 所有人性化控制函式速查表

所有數值都會自動做合法範圍限制（Clamp）與 `NaN` 防護，不會送出溢位數值導致 `CAN_CMD_ERR (0x09)`：

| 想做的動作 | 呼叫函式 | 參數範圍與單位 | 對應底層指令 |
| :--- | :--- | :--- | :--- |
| **開機流程（設限流 + 解鎖）** | `inverter.buildStartupSequence(acMax, acBrk, dcMax, dcBrk)` | 全部填正數 (A) 即可 | `0x08`~`0x0C` |
| **允許驅動 / 禁止驅動** | `inverter.enableDrive()` / `inverter.disableDrive()` | 無 | `0x0C` |
| **緊急停止（0A + 禁止驅動）** | `inverter.emergencyStop()` | 無 | `0x01` + `0x0C` |
| **設定扭力電流（AC 相電流）** | `inverter.setAcCurrent(amps)` | `-850.0 ~ +850.0` Apk | `0x01` |
| **設定回充煞車電流** | `inverter.setBrakeCurrent(amps)` | `0.0 ~ +850.0` Apk（正值） | `0x02` |
| **設定馬達真實轉速（RPM）** | `inverter.setTargetRpm(rpm)` | 自動乘極對數轉 ERPM | `0x03` |
| **設定馬達電轉速（ERPM）** | `inverter.setTargetErpm(erpm)` | `-100000 ~ +100000` ERPM | `0x03` |
| **設定馬達角度位置** | `inverter.setPositionDeg(deg)` | `0.0 ~ 359.0` 度（需編碼器） | `0x04` |
| **設定油門百分比（相對電流）** | `inverter.setThrottlePercent(pct)` | `-100.0 ~ +100.0` % | `0x05` |
| **設定煞車百分比（相對煞車）** | `inverter.setBrakePercent(pct)` | `0.0 ~ +100.0` % | `0x06` |
| **控制單一 DO 腳位（不影響其他腳位）** | `inverter.setDigitalOutput(ch, high)` | `ch = 1~4`, `true/false` | `0x07` |
| **同時控制 DO1 ~ DO4** | `inverter.setDigitalOutputs(d1, d2, d3, d4)` | `bool` | `0x07` |
| **動態調整最大 AC 驅動限流** | `inverter.setMaxAcCurrentLimit(amps)` | `0.0 ~ 850.0` Apk | `0x08` |
| **動態調整最大 AC 煞車限流** | `inverter.setMaxAcBrakeCurrentLimit(amps)` | 正負皆可，自動轉負發送 | `0x09` |
| **動態調整最大 DC 放電限流** | `inverter.setMaxDcCurrentLimit(amps)` | `0.0 ~ 850.0` Adc | `0x0A` |
| **動態調整最大 DC 回充限流** | `inverter.setMaxDcBrakeCurrentLimit(amps)` | 正負皆可，自動轉負發送 | `0x0B` |

---

### 3.4 如果不使用 Callback（自己接 `CANFrame` 送出）

如果你習慣像 `EM-IVT` 那樣自己拿回封包再送進 CAN Queue，初始化時不要傳 Callback 即可：
```cpp
DTI::InverterController inverter(cfg); // 不傳 Callback

// 單一指令：直接拿到 CANFrame
DTI::CANFrame tx1 = inverter.setAcCurrent(30.0f);
myCanQueue.push(tx1);

// 多筆序列（開機、急停、Timeout 保護）：直接拿到 std::vector<CANFrame>
for (const auto& f : inverter.buildStartupSequence(200.0f, 100.0f, 150.0f, 50.0f)) {
    myCanQueue.push(f);
}
```

---

## 4. 常見問題（FAQ）

1. **為什麼送了電流指令馬達卻完全不動？**
   - 確認 DTI CAN Tool 有開啟 **`Drive enable via CAN2`**。
   - 確認有先送 `enableDrive()` 或 `buildStartupSequence()`。
   - 確認發送頻率小於 `Timeout / 2`（建議 `10 ~ 50 ms`）；若發生過 Timeout，請檢查 `inverter.isDriveEnabled()` 是否變回 `false`，並使用 `withDriveEnableGuard()` 自動補送。
2. **為什麼 Inverter 報錯 `CAN Command Error (0x09)`？**
   - 通常是直接用底層函式送了超出範圍或正負號錯誤的值（例如 `0x09` / `0x0B` 必須是負值、`0x02` 必須是正值）。改用 `InverterController` 即可完全避免。
3. **跟 CANopen 裝置接在同一條匯流排上要注意什麼？**
   - DTI CAN2 在 Node ID = `4` 時，Drive Enable (`0x0C`) 的 ID 是 `0x184`，會與 CANopen Node ID `4` 的 TPDO1 (`0x184`) 重疊，請把 Inverter 的 Node ID 與其他 CANopen 節點錯開。
4. **Windows 上怎麼執行測試與範例？**
   ```powershell
   mingw32-make test
   mingw32-make demo
   ```
