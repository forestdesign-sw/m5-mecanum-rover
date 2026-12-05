#include "ble_controller.h"
#include <NimBLEDevice.h>
#include <string.h>
#include <ctype.h>

static NimBLEServer *g_pServer = nullptr;
static NimBLECharacteristic *g_pTxCharacteristic = nullptr;
static portMUX_TYPE g_bleMux = portMUX_INITIALIZER_UNLOCKED;

static BleStatus g_bleStatus = {
    .initialized = false,
    .connected = false,
    .vx = 0.0f,
    .vy = 0.0f,
    .omega = 0.0f,
    .last_packet_ms = 0,
    .rx_packet_count = 0,
    .last_raw_msg = {0},
    .failsafe_triggered = false
};

// サーバー接続コールバック
class MyServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* pServer) override {
        (void)pServer;
        portENTER_CRITICAL(&g_bleMux);
        g_bleStatus.connected = true;
        g_bleStatus.last_packet_ms = millis();
        g_bleStatus.failsafe_triggered = false;
        portEXIT_CRITICAL(&g_bleMux);
    }

    void onDisconnect(NimBLEServer* pServer) override {
        portENTER_CRITICAL(&g_bleMux);
        g_bleStatus.connected = false;
        g_bleStatus.failsafe_triggered = true;
        g_bleStatus.vx = 0.0f;
        g_bleStatus.vy = 0.0f;
        g_bleStatus.omega = 0.0f;
        portEXIT_CRITICAL(&g_bleMux);

        // 切断後に再度アドバタイズを開始して再接続を可能にする
        if (pServer != nullptr) {
            pServer->startAdvertising();
        }
    }
};

// コマンド文字列のトリム（前後の空白・改行削除）
static void trimWhitespace(char *str) {
    if (!str) return;
    char *p = str;
    while (*p && (*p == ' ' || *p == '\r' || *p == '\n' || *p == '\t')) p++;
    if (p != str) memmove(str, p, strlen(p) + 1);

    int len = strlen(str);
    while (len > 0 && (str[len - 1] == ' ' || str[len - 1] == '\r' || str[len - 1] == '\n' || str[len - 1] == '\t')) {
        str[len - 1] = '\0';
        len--;
    }
}

// データ受信コールバック
class MyCharacteristicCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic *pCharacteristic) override {
        if (pCharacteristic == nullptr) return;
        std::string rxValue = pCharacteristic->getValue();
        if (rxValue.length() == 0) return;

        // バイナリプロトコル判定: 0xAA 0x55 <int8_t raw_vx> <int8_t raw_vy> <int8_t raw_w>
        if (rxValue.length() >= 5 && (uint8_t)rxValue[0] == 0xAA && (uint8_t)rxValue[1] == 0x55) {
            int8_t raw_vx = (int8_t)rxValue[2];
            int8_t raw_vy = (int8_t)rxValue[3];
            int8_t raw_w  = (int8_t)rxValue[4];

            // 改修仕様:
            // ① Y軸反転: Vy = -Vy
            // ② X軸とRotate軸(Omega)の入れ替え (実機メカナム配置対応)
            //    左右スティック (raw_vx) -> omega (実機の平行移動項へ)
            //    旋回スティック (raw_w)  -> vx    (実機の旋回項へ)
            const float mapped_omega = constrain((float)raw_vx / 100.0f, -1.0f, 1.0f);
            const float mapped_vy    = constrain(-(float)raw_vy / 100.0f, -1.0f, 1.0f);
            const float mapped_vx    = constrain((float)raw_w / 100.0f, -1.0f, 1.0f);
            char rawMsg[32];
            snprintf(rawMsg, sizeof(rawMsg), "BIN:%d,%d,%d", raw_vx, raw_vy, raw_w);
            const uint32_t now_ms = millis();

            portENTER_CRITICAL(&g_bleMux);
            g_bleStatus.omega = mapped_omega;
            g_bleStatus.vy    = mapped_vy;
            g_bleStatus.vx    = mapped_vx;
            memcpy(g_bleStatus.last_raw_msg, rawMsg, sizeof(g_bleStatus.last_raw_msg));
            g_bleStatus.last_packet_ms = now_ms;
            g_bleStatus.rx_packet_count++;
            g_bleStatus.failsafe_triggered = false;
            portEXIT_CRITICAL(&g_bleMux);
            return;
        }

        // テキストプロトコル処理
        char buffer[64];
        size_t len = (rxValue.length() < sizeof(buffer) - 1) ? rxValue.length() : sizeof(buffer) - 1;
        memcpy(buffer, rxValue.data(), len);
        buffer[len] = '\0';

        char rawCopy[32];
        strncpy(rawCopy, buffer, sizeof(rawCopy) - 1);
        rawCopy[sizeof(rawCopy) - 1] = '\0';
        trimWhitespace(rawCopy);
        trimWhitespace(buffer);

        float mapped_vx = 0.0f, mapped_vy = 0.0f, mapped_omega = 0.0f;
        bool valid = false;

        // 1. カンマ区切りフォーマット: val_x, val_y, val_w (例: "0.5,-0.2,0.0")
        float val_x = 0.0f, val_y = 0.0f, val_w = 0.0f;
        int count = sscanf(buffer, "%f,%f,%f", &val_x, &val_y, &val_w);
        if (count == 3) {
            mapped_omega = constrain(val_x, -1.0f, 1.0f);
            mapped_vy    = constrain(-val_y, -1.0f, 1.0f);
            mapped_vx    = constrain(val_w, -1.0f, 1.0f);
            valid = true;
        } else if (strcasecmp(buffer, "F") == 0) {
            mapped_vx = 0.0f; mapped_vy = 0.7f; mapped_omega = 0.0f; valid = true;
        } else if (strcasecmp(buffer, "B") == 0) {
            mapped_vx = 0.0f; mapped_vy = -0.7f; mapped_omega = 0.0f; valid = true;
        } else if (strcasecmp(buffer, "L") == 0) {
            mapped_vx = -0.7f; mapped_vy = 0.0f; mapped_omega = 0.0f; valid = true;
        } else if (strcasecmp(buffer, "R") == 0) {
            mapped_vx = 0.7f; mapped_vy = 0.0f; mapped_omega = 0.0f; valid = true;
        } else if (strcasecmp(buffer, "CW") == 0 || strcasecmp(buffer, "TR") == 0) {
            mapped_vx = 0.0f; mapped_vy = 0.0f; mapped_omega = 0.7f; valid = true;
        } else if (strcasecmp(buffer, "CCW") == 0 || strcasecmp(buffer, "TL") == 0) {
            mapped_vx = 0.0f; mapped_vy = 0.0f; mapped_omega = -0.7f; valid = true;
        } else if (strcasecmp(buffer, "S") == 0 || strcasecmp(buffer, "STOP") == 0) {
            mapped_vx = 0.0f; mapped_vy = 0.0f; mapped_omega = 0.0f; valid = true;
        } else {
            Serial.printf("[BLE RX unknown] '%s' (len: %u)\n", buffer, (unsigned int)strlen(buffer));
            return;
        }

        if (valid) {
            const uint32_t now_ms = millis();
            portENTER_CRITICAL(&g_bleMux);
            g_bleStatus.vx = mapped_vx;
            g_bleStatus.vy = mapped_vy;
            g_bleStatus.omega = mapped_omega;
            memcpy(g_bleStatus.last_raw_msg, rawCopy, sizeof(g_bleStatus.last_raw_msg));
            g_bleStatus.last_packet_ms = now_ms;
            g_bleStatus.rx_packet_count++;
            g_bleStatus.failsafe_triggered = false;
            portEXIT_CRITICAL(&g_bleMux);
        }
    }
};

bool initBleController() {
    // 軽量な NimBLE スタックを使用 (Bluedroid比で約100KBのDRAMを節約し、Wi-Fi/ESP-NOWとの同時動作を安定化)
    NimBLEDevice::init(BLE_DEVICE_NAME);
    if (!NimBLEDevice::getInitialized()) {
        Serial.println("[ERR] NimBLEDevice::init() failed!");
        g_bleStatus.initialized = false;
        return false;
    }

    g_pServer = NimBLEDevice::createServer();
    if (g_pServer == nullptr) {
        Serial.println("[ERR] NimBLEDevice::createServer() returned nullptr!");
        g_bleStatus.initialized = false;
        return false;
    }
    g_pServer->setCallbacks(new MyServerCallbacks());

    NimBLEService *pService = g_pServer->createService(BLE_SERVICE_UUID);
    if (pService == nullptr) {
        Serial.println("[ERR] createService() returned nullptr!");
        g_bleStatus.initialized = false;
        return false;
    }

    // TX Characteristic (Notify - NimBLEが自動的に2902ディスクリプタを生成)
    g_pTxCharacteristic = pService->createCharacteristic(
        BLE_CHAR_TX_UUID,
        NIMBLE_PROPERTY::NOTIFY
    );
    if (g_pTxCharacteristic == nullptr) {
        Serial.println("[ERR] TX createCharacteristic() returned nullptr!");
        g_bleStatus.initialized = false;
        return false;
    }

    // RX Characteristic (Write / Write Without Response)
    NimBLECharacteristic *pRxCharacteristic = pService->createCharacteristic(
        BLE_CHAR_RX_UUID,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
    );
    if (pRxCharacteristic == nullptr) {
        Serial.println("[ERR] RX createCharacteristic() returned nullptr!");
        g_bleStatus.initialized = false;
        return false;
    }
    pRxCharacteristic->setCallbacks(new MyCharacteristicCallbacks());

    pService->start();

    // アドバタイズ開始
    NimBLEAdvertising *pAdvertising = NimBLEDevice::getAdvertising();
    if (pAdvertising == nullptr) {
        Serial.println("[ERR] NimBLEDevice::getAdvertising() returned nullptr!");
        g_bleStatus.initialized = false;
        return false;
    }
    pAdvertising->addServiceUUID(BLE_SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06); // iPhone等との接続安定化設定
    pAdvertising->setMaxPreferred(0x12);
    NimBLEDevice::startAdvertising();

    g_bleStatus.initialized = true;
    return true;
}

bool updateBleController(float &out_vx, float &out_vy, float &out_omega) {
    portENTER_CRITICAL(&g_bleMux);
    const bool connected = g_bleStatus.connected;
    const uint32_t last_ms = g_bleStatus.last_packet_ms;
    float vx = g_bleStatus.vx;
    float vy = g_bleStatus.vy;
    float omega = g_bleStatus.omega;
    portEXIT_CRITICAL(&g_bleMux);

    if (!connected) {
        out_vx = 0.0f;
        out_vy = 0.0f;
        out_omega = 0.0f;
        return false;
    }

    // フェールセーフ判定: パケット受信間隔が 500ms を超えたら即座に停止
    const uint32_t now = millis();
    const int32_t signedElapsed = (int32_t)(now - last_ms);
    const uint32_t elapsed = (signedElapsed < 0) ? 0U : (uint32_t)signedElapsed;

    if (elapsed > BLE_PACKET_TIMEOUT_MS) {
        portENTER_CRITICAL(&g_bleMux);
        g_bleStatus.failsafe_triggered = true;
        g_bleStatus.vx = 0.0f;
        g_bleStatus.vy = 0.0f;
        g_bleStatus.omega = 0.0f;
        portEXIT_CRITICAL(&g_bleMux);

        out_vx = 0.0f;
        out_vy = 0.0f;
        out_omega = 0.0f;
        return true; // BLEアクティブだがフェールセーフ停止
    }

    portENTER_CRITICAL(&g_bleMux);
    g_bleStatus.failsafe_triggered = false;
    portEXIT_CRITICAL(&g_bleMux);

    out_vx = vx;
    out_vy = vy;
    out_omega = omega;
    return true;
}

void sendBleMessage(const char *msg) {
    if (g_bleStatus.connected && g_pTxCharacteristic != nullptr && msg != nullptr) {
        g_pTxCharacteristic->setValue((const uint8_t*)msg, strlen(msg));
        g_pTxCharacteristic->notify();
    }
}

const BleStatus& getBleStatus() {
    return g_bleStatus;
}
