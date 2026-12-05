#pragma once

#include <Arduino.h>

// ==========================================
// ハードウェアピン設定
// ==========================================
// M5StickC Plus SE の Grove ポート
#define I2C_SDA_PIN               32
#define I2C_SCL_PIN               33
#define I2C_FREQ_HZ               400000

// ==========================================
// I2C スレーブデバイスアドレス
// ==========================================
#define UNIT_8SERVO_I2C_ADDR      0x25  // M5Stack Unit 8Servo (PWMモード: 1000 Hz)

// ツインスティック用アドレス定義
#define JOYSTICK_MOVE_ADDR        0x63  // 移動用スティック (Vx, Vy) デフォルト
#define JOYSTICK_TURN_ADDR        0x64  // 旋回用スティック (Omega) 変更後
#define JOYSTICK_LEGACY_ADDR      0x52  // 初代 Unit Joystick 用フォールバック

// ==========================================
// Unit 8Servo 出力チャンネルアサイン (L298N x 2台)
// ==========================================
// 実機配線: 左前(FL)と左後(RL)のチャンネル入れ替え済み（配置変更なし）
// FL: 左前 (Front-Left) -> CH 4, 5
#define CH_FL_IN1                 4
#define CH_FL_IN2                 5

// FR: 右前 (Front-Right) -> CH 2, 3
#define CH_FR_IN3                 2
#define CH_FR_IN4                 3

// RL: 左後 (Rear-Left) -> CH 0, 1
#define CH_RL_IN1                 0
#define CH_RL_IN2                 1

// RR: 右後 (Rear-Right) -> CH 6, 7
#define CH_RR_IN3                 6
#define CH_RR_IN4                 7

// ==========================================
// モーター制御パラメータ
// ==========================================
// Unit 8Servo PWM デューティ最大値 (0〜100%, 周波数 1kHz)
#define PWM_MAX_RESOLUTION        100
// PWMデューティ制限 (従来の 2252/4095 ≒ 55% 制限を維持)
#define PWM_DUTY_MAX_LIMIT        55

// ==========================================
// ジョイスティック制御パラメータ
// ==========================================
#define SWAP_JOYSTICK_XY          false // false: X軸(左右), Y軸(前後)
#define INVERT_JOYSTICK_X         false // スティック右倒しで右移動 / 右旋回 (正)
#define INVERT_JOYSTICK_Y         true  // スティック前倒しで前進 (正)

// デッドゾーン (不感帯): ±0.15
#define JOYSTICK_DEADZONE         0.15f

// 指数移動平均フィルタ係数 (0.0 < alpha <= 1.0)
#define JOYSTICK_FILTER_ALPHA     0.35f

// ==========================================
// フェールセーフ設定
// ==========================================
#define ESPNOW_PACKET_TIMEOUT_MS  200   // ESP-NOW: 200ms通信途絶で即時フェールセーフ停止
#define ESPNOW_DISCONNECT_MS      3000  // ESP-NOW: 3000ms通信途絶で待機状態(他モード許可)へ復帰
#define BLE_PACKET_TIMEOUT_MS     500   // BLE: 500ms通信途絶で自動停止

// ==========================================
// ESP-NOW 設定 (M5Stack NanoC6 無線ジョイスティック)
// ==========================================
#define ESPNOW_WIFI_CHANNEL       1            // Wi-Fi チャンネル固定 (1ch)
#define ESPNOW_PACKET_MAGIC       0x4D434E36UL // 識別マジックナンバー "MCN6"

// ==========================================
// BLE 設定 (Nordic UART Service: NUS)
// ==========================================
#define BLE_DEVICE_NAME           "M5-Mecanum-Rover"
#define BLE_SERVICE_UUID          "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_CHAR_RX_UUID          "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_CHAR_TX_UUID          "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
