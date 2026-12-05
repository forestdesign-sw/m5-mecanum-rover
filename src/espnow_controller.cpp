#include "espnow_controller.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <string.h>
#include <math.h>

static portMUX_TYPE g_espnowMux = portMUX_INITIALIZER_UNLOCKED;

// Wi-Fi タスク (受信コールバック) と loop() タスク間で共有する生データ
struct SharedRxData {
    float mapped_vx;
    float mapped_vy;
    float mapped_omega;
    uint8_t speed_mode;
    uint32_t last_packet_ms;
    uint32_t rx_packet_count;
    uint8_t peer_mac[6];
};

static SharedRxData g_rxShared = {};

static EspNowStatus g_espNowStatus = {
    .initialized = false,
    .active = false,
    .failsafe_triggered = false,
    .vx = 0.0f,
    .vy = 0.0f,
    .omega = 0.0f,
    .speed_mode = 0,
    .last_packet_ms = 0,
    .rx_packet_count = 0,
    .peer_mac = {0},
    .self_mac_str = "--:--:--:--:--:--"
};

static bool g_prevActive = false;
static bool g_prevFailsafe = false;

// 送信機と同一の XOR チェックサム計算 (先頭17バイト)
static uint8_t calcChecksum(const ControlPacket &pkt) {
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&pkt);
    uint8_t sum = 0;
    for (size_t i = 0; i < sizeof(ControlPacket) - 1; ++i) {
        sum ^= bytes[i];
    }
    return sum;
}

static void handleIncomingPacket(const uint8_t *mac_addr, const uint8_t *data, int data_len) {
    if (mac_addr == nullptr || data == nullptr) {
        return;
    }
    if (data_len != (int)sizeof(ControlPacket)) {
        return;
    }

    ControlPacket pkt;
    memcpy(&pkt, data, sizeof(ControlPacket));

    // 1. マジックナンバー検証
    if (pkt.magic != ESPNOW_PACKET_MAGIC) {
        return;
    }

    // 2. チェックサム検証
    if (pkt.checksum != calcChecksum(pkt)) {
        return;
    }

    // 3. 浮動小数点の異常値 (NaN / Inf) 排除
    if (isnan(pkt.vx) || isinf(pkt.vx) ||
        isnan(pkt.vy) || isinf(pkt.vy) ||
        isnan(pkt.omega) || isinf(pkt.omega)) {
        return;
    }

    // 4. 現行ローバー実機の軸マッピングへ変換
    //    ・左右平行移動 (pkt.vx)    -> 実機の平行移動項 omega へ (実機左右向きに合わせて符号反転)
    //    ・前後移動     (pkt.vy)    -> Y軸反転して vy
    //    ・その場旋回   (pkt.omega) -> 実機の旋回項 vx (旋回は正のためそのまま)
    const float mapped_omega = constrain(-pkt.vx, -1.0f, 1.0f);
    const float mapped_vy    = constrain(-pkt.vy, -1.0f, 1.0f);
    const float mapped_vx    = constrain(pkt.omega, -1.0f, 1.0f);
    const uint8_t mode       = (pkt.speed_mode == 0) ? 0 : 1;
    const uint32_t now_ms    = millis();

    portENTER_CRITICAL(&g_espnowMux);
    g_rxShared.mapped_vx    = mapped_vx;
    g_rxShared.mapped_vy    = mapped_vy;
    g_rxShared.mapped_omega = mapped_omega;
    g_rxShared.speed_mode   = mode;
    g_rxShared.last_packet_ms = now_ms;
    g_rxShared.rx_packet_count++;
    memcpy(g_rxShared.peer_mac, mac_addr, 6);
    portEXIT_CRITICAL(&g_espnowMux);
}

#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
static void onEspNowDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int data_len) {
    if (recv_info == nullptr) return;
    handleIncomingPacket(recv_info->src_addr, data, data_len);
}
#else
static void onEspNowDataRecv(const uint8_t *mac_addr, const uint8_t *data, int data_len) {
    handleIncomingPacket(mac_addr, data, data_len);
}
#endif

bool initEspNowController() {
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();

    // BLE (Bluedroid) との同時動作時は WIFI_PS_MIN_MODEM が必須 (WIFI_PS_NONE はパニック原因となる)
    WiFi.setSleep(WIFI_PS_MIN_MODEM);
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);

    // 未接続 STA 状態で確実にチャンネルを固定する
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(ESPNOW_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);

    // ローバー自身の STA MAC アドレスを取得・整形
    uint8_t staMac[6] = {0};
    if (esp_wifi_get_mac(WIFI_IF_STA, staMac) == ESP_OK) {
        snprintf(
            g_espNowStatus.self_mac_str,
            sizeof(g_espNowStatus.self_mac_str),
            "%02X:%02X:%02X:%02X:%02X:%02X",
            staMac[0], staMac[1], staMac[2], staMac[3], staMac[4], staMac[5]
        );
    } else {
        String macStr = WiFi.macAddress();
        strncpy(g_espNowStatus.self_mac_str, macStr.c_str(), sizeof(g_espNowStatus.self_mac_str) - 1);
        g_espNowStatus.self_mac_str[sizeof(g_espNowStatus.self_mac_str) - 1] = '\0';
    }

    Serial.println("-------------------------------------------------");
    Serial.printf("[ESPNOW] Rover STA MAC : %s\n", g_espNowStatus.self_mac_str);
    Serial.printf("[ESPNOW] ROVER_MAC_ADDR: {0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X}\n",
                  staMac[0], staMac[1], staMac[2], staMac[3], staMac[4], staMac[5]);
    Serial.println("-------------------------------------------------");

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ERR] esp_now_init() failed!");
        g_espNowStatus.initialized = false;
        return false;
    }

    if (esp_now_register_recv_cb(onEspNowDataRecv) != ESP_OK) {
        Serial.println("[ERR] esp_now_register_recv_cb() failed!");
        g_espNowStatus.initialized = false;
        return false;
    }

    uint8_t ch = 0;
    wifi_second_chan_t secondCh = WIFI_SECOND_CHAN_NONE;
    esp_wifi_get_channel(&ch, &secondCh);
    Serial.printf("[OK] ESP-NOW Initialized (Wi-Fi Ch: %u)\n", ch);

    g_espNowStatus.initialized = true;
    return true;
}

bool updateEspNowController(float &out_vx, float &out_vy, float &out_omega) {
    if (!g_espNowStatus.initialized) {
        out_vx = 0.0f;
        out_vy = 0.0f;
        out_omega = 0.0f;
        return false;
    }

    SharedRxData snap;
    portENTER_CRITICAL(&g_espnowMux);
    snap = g_rxShared;
    portEXIT_CRITICAL(&g_espnowMux);

    // 起動後まだ1度も有効パケットを受信していない場合は待機状態
    if (snap.rx_packet_count == 0) {
        g_espNowStatus.active = false;
        g_espNowStatus.failsafe_triggered = false;
        g_espNowStatus.vx = 0.0f;
        g_espNowStatus.vy = 0.0f;
        g_espNowStatus.omega = 0.0f;
        out_vx = 0.0f;
        out_vy = 0.0f;
        out_omega = 0.0f;
        return false;
    }

    const uint32_t now = millis();
    const int32_t signedElapsed = (int32_t)(now - snap.last_packet_ms);
    const uint32_t elapsed = (signedElapsed < 0) ? 0U : (uint32_t)signedElapsed;

    g_espNowStatus.rx_packet_count = snap.rx_packet_count;
    g_espNowStatus.last_packet_ms  = snap.last_packet_ms;
    g_espNowStatus.speed_mode      = snap.speed_mode;
    memcpy(g_espNowStatus.peer_mac, snap.peer_mac, 6);

    if (elapsed <= ESPNOW_PACKET_TIMEOUT_MS) {
        // 正常受信中 (<= 200ms)
        g_espNowStatus.active = true;
        g_espNowStatus.failsafe_triggered = false;
        g_espNowStatus.vx    = snap.mapped_vx;
        g_espNowStatus.vy    = snap.mapped_vy;
        g_espNowStatus.omega = snap.mapped_omega;

        if (!g_prevActive) {
            Serial.printf("[ESPNOW] Active from %02X:%02X:%02X:%02X:%02X:%02X (Mode: %s)\n",
                snap.peer_mac[0], snap.peer_mac[1], snap.peer_mac[2],
                snap.peer_mac[3], snap.peer_mac[4], snap.peer_mac[5],
                snap.speed_mode == 0 ? "SAFE 60%" : "NORM 100%");
        } else if (g_prevFailsafe) {
            Serial.println("[ESPNOW] Packet reception recovered - Failsafe cleared.");
        }
        g_prevActive = true;
        g_prevFailsafe = false;

        out_vx    = snap.mapped_vx;
        out_vy    = snap.mapped_vy;
        out_omega = snap.mapped_omega;
        return true;
    }

    if (elapsed <= ESPNOW_DISCONNECT_MS) {
        // 通信途絶フェールセーフ中 (200ms < elapsed <= 3000ms): 即時ゼロ出力
        g_espNowStatus.active = true;
        g_espNowStatus.failsafe_triggered = true;
        g_espNowStatus.vx    = 0.0f;
        g_espNowStatus.vy    = 0.0f;
        g_espNowStatus.omega = 0.0f;

        if (!g_prevFailsafe) {
            Serial.printf("[SAFETY] ESP-NOW Timeout (%ums > %ums) - Failsafe STOP!\n",
                (unsigned int)elapsed, (unsigned int)ESPNOW_PACKET_TIMEOUT_MS);
        }
        g_prevActive = true;
        g_prevFailsafe = true;

        out_vx    = 0.0f;
        out_vy    = 0.0f;
        out_omega = 0.0f;
        return true;
    }

    // 長時間途絶 (> 3000ms): 切断(待機)状態へ戻し、BLE / 有線Joystick へのフォールバックを許可
    g_espNowStatus.active = false;
    g_espNowStatus.failsafe_triggered = false;
    g_espNowStatus.vx    = 0.0f;
    g_espNowStatus.vy    = 0.0f;
    g_espNowStatus.omega = 0.0f;

    if (g_prevActive) {
        Serial.println("[ESPNOW] Disconnected (>3000ms) - Returning to standby.");
    }
    g_prevActive = false;
    g_prevFailsafe = false;

    out_vx    = 0.0f;
    out_vy    = 0.0f;
    out_omega = 0.0f;
    return false;
}

const EspNowStatus& getEspNowStatus() {
    return g_espNowStatus;
}
