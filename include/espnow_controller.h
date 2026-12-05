#pragma once

#include <Arduino.h>
#include "config.h"

// NanoC6 送信機からの制御パケット構造体 (18バイト固定・リトルエンディアン)
struct __attribute__((packed)) ControlPacket {
    uint32_t magic;      // 識別用マジックナンバー (0x4D434E36: "MCN6")
    float vx;            // 左右平行移動 (-1.0 〜 +1.0, スティック右倒しが正)
    float vy;            // 前後移動 (-1.0 〜 +1.0, スティック前倒しが正)
    float omega;         // 旋回角速度 (-1.0 〜 +1.0, 時計回り・右倒しが正)
    uint8_t speed_mode;  // 0: 展示会セーフモード(送信側で50%乗算済), 1: 通常モード(100%)
    uint8_t checksum;    // 簡易チェックサム (先頭から speed_mode までの17バイトのXOR)
};
static_assert(sizeof(ControlPacket) == 18, "ControlPacket size must be 18 bytes");

struct EspNowStatus {
    bool initialized;          // ESP-NOW 初期化成功フラグ
    bool active;               // セッション有効フラグ (最終受信から ESPNOW_DISCONNECT_MS 以内)
    bool failsafe_triggered;   // 通信途絶フェールセーフ発動中 (200ms〜3000ms)
    float vx;                  // 実機モーター制御用 vx (旋回項)
    float vy;                  // 実機モーター制御用 vy (前後移動項・反転済)
    float omega;               // 実機モーター制御用 omega (左右平行移動項)
    uint8_t speed_mode;        // 0: SAFE(50%), 1: NORM(100%)
    uint32_t last_packet_ms;   // 最終有効パケット受信時刻 (millis)
    uint32_t rx_packet_count;  // 有効パケット累計受信数
    uint8_t peer_mac[6];       // 直近の送信元 MAC アドレス
    char self_mac_str[18];     // ローバー自身の STA MAC アドレス文字列 ("XX:XX:XX:XX:XX:XX")
};

// Wi-Fi (STA / Ch1 / BLE共存省電力設定) および ESP-NOW 受信の初期化
bool initEspNowController();

// ESP-NOW 受信状態の更新・フェールセーフ判定
// 戻り値: ESP-NOW セッションがアクティブな場合は true (200ms〜3000ms途絶時のフェールセーフ中も含む)
bool updateEspNowController(float &out_vx, float &out_vy, float &out_omega);

// 現在の ESP-NOW ステータス取得（UI表示用）
const EspNowStatus& getEspNowStatus();
