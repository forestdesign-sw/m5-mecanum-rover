#include "display_ui.h"

static M5Canvas g_canvas(&M5.Display);
static bool g_spriteReady = false;

static inline uint16_t c565(uint16_t v) {
    return v;
}

void initDisplayUI() {
    M5.Display.setRotation(0); // 縦向き (ボタンAが下: 135x240)
    M5.Display.setBrightness(128);
    M5.Display.fillScreen(TFT_BLACK);

    // NimBLE 導入により十分な内部DRAM余裕があるため 16bit フルカラー優先で確保し、万一不足時は 8bit へフォールバック
    g_canvas.setColorDepth(16);
    void *buf = g_canvas.createSprite(135, 240);
    if (buf == nullptr) {
        g_canvas.setColorDepth(8);
        buf = g_canvas.createSprite(135, 240);
    }
    g_spriteReady = (buf != nullptr);
    if (!g_spriteReady) {
        Serial.printf("[ERR] createSprite(135,240) failed! FreeHeap=%u, MaxAlloc=%u\n",
                      (unsigned int)ESP.getFreeHeap(), (unsigned int)ESP.getMaxAllocHeap());
        return;
    }
    g_canvas.setTextSize(1);
}

void showAddressChangeMessage(const char *title, const char *status, uint16_t color) {
    if (!g_spriteReady || title == nullptr || status == nullptr) {
        return;
    }
    g_canvas.fillSprite(TFT_BLACK);
    g_canvas.fillRect(0, 0, 135, 30, color);
    g_canvas.setTextColor(TFT_WHITE, color);
    g_canvas.drawCenterString(title, 67, 8, &fonts::Font0);

    g_canvas.drawRoundRect(4, 40, 127, 180, 4, color);
    g_canvas.setTextColor(TFT_WHITE, TFT_BLACK);
    g_canvas.drawCenterString("I2C ADDR CHANGER", 67, 60, &fonts::Font0);

    g_canvas.setTextColor(color, TFT_BLACK);
    g_canvas.drawCenterString(status, 67, 110, &fonts::Font0);

    g_canvas.pushSprite(0, 0);
}

void updateDisplayUI(
    ControlSource source,
    const RoverMotorState &motorState,
    const DualJoystickData &dualJoy,
    const EspNowStatus &espNowStatus,
    const BleStatus &bleStatus,
    bool estopActive
) {
    if (!g_spriteReady) {
        return;
    }

    g_canvas.fillSprite(TFT_BLACK);

    // ==========================================
    // 1. ヘッダーバー (Y: 0〜21, 幅: 135)
    // ==========================================
    uint16_t headerBg = c565(0x18E3);
    if (estopActive) {
        headerBg = c565(0xF800); // RED
    } else if (source == SOURCE_FAILSAFE) {
        headerBg = c565(0xD800);
    } else if (source == SOURCE_ESPNOW) {
        // SAFEモード(0): シアン系 / NORMモード(1): エメラルドグリーン系
        headerBg = (espNowStatus.speed_mode == 0) ? c565(0x02B5) : c565(0x038A);
    } else if (source == SOURCE_BLE) {
        headerBg = c565(0x0015);
    } else if (source == SOURCE_JOYSTICK) {
        headerBg = c565(0x03E0);
    }

    g_canvas.fillRect(0, 0, 135, 22, headerBg);

    // タイトルとバッテリー
    g_canvas.setTextColor(TFT_WHITE, headerBg);
    g_canvas.drawString("ROVER", 4, 2, &fonts::Font0);

    int batLevel = M5.Power.getBatteryLevel();
    int batMv = M5.Power.getBatteryVoltage();
    char batStr[16];
    snprintf(batStr, sizeof(batStr), "%d%% %0.1fV", batLevel, (float)batMv / 1000.0f);
    g_canvas.drawRightString(batStr, 132, 2, &fonts::Font0);

    // 動作モードバッジ
    const char *modeTag = "[ IDLE ]";
    if (estopActive) {
        modeTag = "[ E-STOP ]";
    } else if (source == SOURCE_FAILSAFE) {
        modeTag = espNowStatus.failsafe_triggered ? "[ESPNOW LOST]" : "[ FAILSAFE ]";
    } else if (source == SOURCE_ESPNOW) {
        modeTag = (espNowStatus.speed_mode == 0) ? "[ESPNOW SAFE]" : "[ESPNOW NORM]";
    } else if (source == SOURCE_BLE) {
        modeTag = "[ BLE-NUS ]";
    } else if (dualJoy.move_joy.connected && dualJoy.turn_joy.connected) {
        modeTag = "[ DUAL-JOY ]";
    } else if (dualJoy.turn_joy.connected) {
        modeTag = "[ TURN-JOY ]";
    } else if (dualJoy.move_joy.connected) {
        modeTag = "[ MOVE-JOY ]";
    }
    g_canvas.drawCenterString(modeTag, 67, 12, &fonts::Font0);

    // ==========================================
    // 2. 入力ベクトルカード (Y: 24〜96, X: 2〜133)
    // ==========================================
    g_canvas.drawRoundRect(2, 24, 131, 73, 3, c565(0x39E7));
    g_canvas.setTextColor(TFT_CYAN, TFT_BLACK);
    g_canvas.drawString("INPUT VECTOR", 6, 27, &fonts::Font0);

    char valStr[32];
    g_canvas.setTextColor(TFT_WHITE, TFT_BLACK);
    snprintf(valStr, sizeof(valStr), "X  : %+0.2f", -motorState.current_omega);
    g_canvas.drawString(valStr, 6, 38, &fonts::Font0);

    snprintf(valStr, sizeof(valStr), "Y  : %+0.2f", motorState.current_vy);
    g_canvas.drawString(valStr, 6, 49, &fonts::Font0);

    snprintf(valStr, sizeof(valStr), "Rot: %+0.2f", motorState.current_vx);
    g_canvas.drawString(valStr, 6, 60, &fonts::Font0);

    // 入力ベクトルのミニ2Dクロスヘア描画 (中心 x: 104, cy: 53, 半径: 16)
    int cx = 104;
    int cy = 53;
    int r = 16;
    g_canvas.drawCircle(cx, cy, r, c565(0x5AEB));
    g_canvas.drawFastHLine(cx - r, cy, r * 2, c565(0x39E7));
    g_canvas.drawFastVLine(cx, cy - r, r * 2, c565(0x39E7));

    int px = cx + (int)(-motorState.current_omega * (float)(r - 2));
    int py = cy - (int)(motorState.current_vy * (float)(r - 2));
    g_canvas.fillCircle(px, py, 3, TFT_YELLOW);

    // 旋回インジケータ
    if (fabsf(motorState.current_vx) > 0.05f) {
        g_canvas.drawCircle(cx, cy, r + 2, motorState.current_vx > 0 ? TFT_MAGENTA : TFT_GREEN);
    }

    // 補助デバッグ行 (ESP-NOWアクティブ時は受信カウント・送信元MAC、それ以外は有線Joy情報)
    if (espNowStatus.active) {
        g_canvas.setTextColor(espNowStatus.speed_mode == 0 ? TFT_CYAN : TFT_GREEN, TFT_BLACK);
        snprintf(valStr, sizeof(valStr), "RX#%u (%s)",
            (unsigned int)espNowStatus.rx_packet_count,
            espNowStatus.speed_mode == 0 ? "SAFE 60%" : "NORM 100%");
        g_canvas.drawString(valStr, 5, 73, &fonts::Font0);

        g_canvas.setTextColor(c565(0x9CD3), TFT_BLACK);
        snprintf(valStr, sizeof(valStr), "TX:%02X:%02X:%02X:%02X:%02X:%02X",
            espNowStatus.peer_mac[0], espNowStatus.peer_mac[1], espNowStatus.peer_mac[2],
            espNowStatus.peer_mac[3], espNowStatus.peer_mac[4], espNowStatus.peer_mac[5]);
        g_canvas.drawString(valStr, 5, 84, &fonts::Font0);
    } else {
        g_canvas.setTextColor(c565(0x9CD3), TFT_BLACK);
        if (dualJoy.turn_joy.connected) {
            snprintf(valStr, sizeof(valStr), "T(64):%3u,%3u", dualJoy.turn_joy.raw_x, dualJoy.turn_joy.raw_y);
            g_canvas.drawString(valStr, 6, 73, &fonts::Font0);
        } else if (dualJoy.move_joy.connected) {
            snprintf(valStr, sizeof(valStr), "M(63):%3u,%3u", dualJoy.move_joy.raw_x, dualJoy.move_joy.raw_y);
            g_canvas.drawString(valStr, 6, 73, &fonts::Font0);
        } else {
            g_canvas.drawString("NO WIRED JOY", 6, 73, &fonts::Font0);
        }

        if (dualJoy.move_joy.connected && dualJoy.turn_joy.connected) {
            snprintf(valStr, sizeof(valStr), "M(63):%3u,%3u", dualJoy.move_joy.raw_x, dualJoy.move_joy.raw_y);
            g_canvas.drawString(valStr, 6, 84, &fonts::Font0);
        } else {
            g_canvas.drawString("HOLD B:0x63->64", 6, 84, &fonts::Font0);
        }
    }

    // ==========================================
    // 3. 4輪モーターPWM出力カード (Y: 99〜180, X: 2〜133)
    // ==========================================
    g_canvas.drawRoundRect(2, 99, 131, 82, 3, c565(0x39E7));
    g_canvas.setTextColor(TFT_GOLD, TFT_BLACK);
    char motorTitle[24];
    snprintf(motorTitle, sizeof(motorTitle), "MOTORS (MAX %d%%)", PWM_DUTY_MAX_LIMIT);
    g_canvas.drawString(motorTitle, 6, 102, &fonts::Font0);

    auto drawWheelBox = [&](int x, int y, const char *name, const WheelStatus &ws) {
        uint16_t boxColor = c565(0x2104);
        uint32_t txtColor = TFT_WHITE;
        const char *dirStr = "--";

        if (ws.direction > 0) {
            dirStr = "FWD";
            boxColor = c565(0x0320);
            txtColor = TFT_GREEN;
        } else if (ws.direction < 0) {
            dirStr = "REV";
            boxColor = c565(0x4000);
            txtColor = TFT_RED;
        }

        g_canvas.fillRoundRect(x, y, 59, 30, 2, boxColor);
        g_canvas.drawRoundRect(x, y, 59, 30, 2, c565(0x52AA));

        g_canvas.setTextColor(TFT_WHITE, boxColor);
        g_canvas.drawString(name, x + 3, y + 3, &fonts::Font0);

        g_canvas.setTextColor(txtColor, boxColor);
        g_canvas.drawRightString(dirStr, x + 56, y + 3, &fonts::Font0);

        int32_t signedPwm = (ws.direction < 0) ? -(int32_t)ws.pwm_val : (int32_t)ws.pwm_val;
        char pwmStr[16];
        snprintf(pwmStr, sizeof(pwmStr), "%+4d%%", (int)signedPwm);
        g_canvas.drawString(pwmStr, x + 4, y + 16, &fonts::Font0);
    };

    drawWheelBox(6, 113, "FL", motorState.fl);
    drawWheelBox(69, 113, "FR", motorState.fr);
    drawWheelBox(6, 146, "RL", motorState.rl);
    drawWheelBox(69, 146, "RR", motorState.rr);

    // ==========================================
    // 4. 下部システムステータスカード (Y: 183〜238, X: 2〜133)
    // ==========================================
    g_canvas.drawRoundRect(2, 183, 131, 56, 3, c565(0x2965));

    // 1行目: モータードライバ & 有線Joystick状態 (Y: 187)
    if (motorState.initialized) {
        g_canvas.setTextColor(TFT_GREEN, TFT_BLACK);
        g_canvas.drawString("8SV:OK", 5, 187, &fonts::Font0);
    } else {
        g_canvas.setTextColor(TFT_RED, TFT_BLACK);
        g_canvas.drawString("8SV:NG", 5, 187, &fonts::Font0);
    }

    char jStr[24];
    snprintf(jStr, sizeof(jStr), "M:%s T:%s",
        dualJoy.move_joy.connected ? "OK" : "--",
        dualJoy.turn_joy.connected ? "OK" : "--");
    g_canvas.setTextColor(TFT_WHITE, TFT_BLACK);
    g_canvas.drawRightString(jStr, 130, 187, &fonts::Font0);

    // 2行目: ローバー自身の STA MAC アドレス常時表示 (Y: 199)
    char macLine[24];
    snprintf(macLine, sizeof(macLine), "MAC:%s", espNowStatus.self_mac_str);
    g_canvas.setTextColor(TFT_YELLOW, TFT_BLACK);
    g_canvas.drawString(macLine, 4, 199, &fonts::Font0);

    // 3行目: ESP-NOW 受信ステータス (Y: 211)
    char eStr[24];
    if (!espNowStatus.initialized) {
        g_canvas.setTextColor(TFT_RED, TFT_BLACK);
        g_canvas.drawString("ENW:INIT ERR", 4, 211, &fonts::Font0);
    } else if (espNowStatus.rx_packet_count == 0) {
        g_canvas.setTextColor(c565(0xAD55), TFT_BLACK);
        g_canvas.drawString("ENW:WAIT CH1 (0pkt)", 4, 211, &fonts::Font0);
    } else if (espNowStatus.failsafe_triggered) {
        g_canvas.setTextColor(TFT_RED, TFT_BLACK);
        snprintf(eStr, sizeof(eStr), "ENW:TIMEOUT![%02X:%02X]",
            espNowStatus.peer_mac[4], espNowStatus.peer_mac[5]);
        g_canvas.drawString(eStr, 4, 211, &fonts::Font0);
    } else if (espNowStatus.active) {
        uint32_t dt = millis() - espNowStatus.last_packet_ms;
        if (dt > 999) dt = 999;
        g_canvas.setTextColor(espNowStatus.speed_mode == 0 ? TFT_CYAN : TFT_GREEN, TFT_BLACK);
        snprintf(eStr, sizeof(eStr), "ENW:%s %3ums[%02X:%02X]",
            espNowStatus.speed_mode == 0 ? "SAFE" : "NORM",
            (unsigned int)dt,
            espNowStatus.peer_mac[4], espNowStatus.peer_mac[5]);
        g_canvas.drawString(eStr, 4, 211, &fonts::Font0);
    } else {
        g_canvas.setTextColor(TFT_YELLOW, TFT_BLACK);
        snprintf(eStr, sizeof(eStr), "ENW:STBY CH1 #%u",
            (unsigned int)(espNowStatus.rx_packet_count % 100000U));
        g_canvas.drawString(eStr, 4, 211, &fonts::Font0);
    }

    // 4行目: BLE 状態 / 操作ガイド (Y: 223)
    char bStr[22]; // 最大21文字に制限して右枠はみ出しを防止
    if (!bleStatus.initialized) {
        g_canvas.setTextColor(TFT_RED, TFT_BLACK);
        g_canvas.drawString("BLE:INIT ERR", 4, 223, &fonts::Font0);
    } else if (bleStatus.connected) {
        if (bleStatus.rx_packet_count == 0) {
            g_canvas.setTextColor(TFT_YELLOW, TFT_BLACK);
            g_canvas.drawString("BLE:WAIT FIRST CMD", 4, 223, &fonts::Font0);
        } else if (bleStatus.failsafe_triggered) {
            g_canvas.setTextColor(TFT_RED, TFT_BLACK);
            snprintf(bStr, sizeof(bStr), "BLE:TIMEOUT [%s]", bleStatus.last_raw_msg);
            g_canvas.drawString(bStr, 4, 223, &fonts::Font0);
        } else {
            g_canvas.setTextColor(TFT_CYAN, TFT_BLACK);
            uint32_t dt = millis() - bleStatus.last_packet_ms;
            if (dt > 999) dt = 999;
            snprintf(bStr, sizeof(bStr), "BLE:OK(%ums)[%s]", (unsigned int)dt, bleStatus.last_raw_msg);
            g_canvas.drawString(bStr, 4, 223, &fonts::Font0);
        }
    } else {
        g_canvas.setTextColor(c565(0x7BEF), TFT_BLACK);
        g_canvas.drawString("BLE:ADV | B:CAL/ADDR", 4, 223, &fonts::Font0);
    }

    g_canvas.pushSprite(0, 0);
}
