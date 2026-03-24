/**
 * vesc_can_sample.cpp
 * ============================================================
 * VESC CAN Bus サンプルスケッチ (Arduino UNO R4 Minima/WiFi)
 * ── 複数VESC ERPM制御版（正正逆逆 / 逆逆正正 関数対応）──
 * ============================================================
 *
 * ERPMについて:
 *   正の値 = 正転 / 負の値 = 逆転
 *
 * ライブラリ:
 *   vesc_can_bus_uno_r4.h / .cpp を同じフォルダに置くこと
 */

#include "vesc_can_bus_uno_r4.h"

// ============================================================
// 設定
// ============================================================

static constexpr uint8_t  NUM_VESCS        = 4;
static constexpr float    TARGET_ERPM      = 10000.0f;

static constexpr CanBitRate CAN_BITRATE       = CanBitRate::BR_500k;
static constexpr uint32_t   CMD_INTERVAL_MS   = 1;
static constexpr uint32_t   TELEM_INTERVAL_MS = 1000;

// VESCのIDリスト（順番: ID10, ID11, ID12, ID13）
static constexpr uint8_t VESC_IDS[NUM_VESCS] = { 10, 11, 12, 13 };

// ============================================================
// グローバル
// ============================================================
VESC_CAN vesc(0, CAN_BITRATE, /*debug=*/false);

uint32_t lastCmdMs   = 0;
uint32_t lastTelemMs = 0;
uint8_t  cmdIndex    = 0;

// 現在の各VESCのERPM（再送信・ログ表示用）
float currentErpm[NUM_VESCS] = { 0 };

// ============================================================
// 基本送信関数
// ============================================================

void driveForward(uint8_t id, float erpm) {
    vesc.vesc_set_erpm(id, abs(erpm));
}

void driveReverse(uint8_t id, float erpm) {
    vesc.vesc_set_erpm(id, -abs(erpm));
}

void driveStop(uint8_t id) {
    vesc.vesc_set_erpm(id, 0.0f);
}

// ============================================================
// パターン送信関数
// ============================================================

/**
 * 正転・正転・逆転・逆転 で全台を駆動する
 * ID10=正転, ID11=正転, ID12=逆転, ID13=逆転
 */
void forward(float erpm) {
    driveForward(VESC_IDS[0], erpm);  currentErpm[0] =  abs(erpm);
    driveForward(VESC_IDS[1], erpm);  currentErpm[1] =  abs(erpm);
    driveReverse(VESC_IDS[2], erpm);  currentErpm[2] = -abs(erpm);
    driveReverse(VESC_IDS[3], erpm);  currentErpm[3] = -abs(erpm);
}

/**
 * 逆転・逆転・正転・正転 で全台を駆動する
 * ID10=逆転, ID11=逆転, ID12=正転, ID13=正転
 */
void reverse(float erpm) {
    driveReverse(VESC_IDS[0], erpm);  currentErpm[0] = -abs(erpm);
    driveReverse(VESC_IDS[1], erpm);  currentErpm[1] = -abs(erpm);
    driveForward(VESC_IDS[2], erpm);  currentErpm[2] =  abs(erpm);
    driveForward(VESC_IDS[3], erpm);  currentErpm[3] =  abs(erpm);
}

/**
 * 全台停止
 */
void driveAllStop() {
    for (uint8_t i = 0; i < NUM_VESCS; i++) {
        driveStop(VESC_IDS[i]);
        currentErpm[i] = 0;
    }
}

// ============================================================
// テレメトリ表示（1台分）
// ============================================================
void printTelemetry(const VESC_CAN::Telemetry &t, float targetErpm) {
    Serial.print("  -- VESC ID="); Serial.print(t.id); Serial.println(" --");
    Serial.print("    方向           : "); Serial.println(targetErpm >= 0 ? "正転" : "逆転");
    Serial.print("    ERPM 目標/実測 : ");
    Serial.print(targetErpm, 0); Serial.print(" / "); Serial.println(t.erpm);
    Serial.print("    Duty 実測      : ");
    Serial.print(t.dutyCycleNow * 100.0f, 1); Serial.println("%");
    Serial.print("    Motor Current  : "); Serial.print(t.avgMotorCurrent, 2); Serial.println(" A");
    Serial.print("    Input Voltage  : "); Serial.print(t.inpVoltage, 1); Serial.println(" V");
    Serial.print("    FET Temp       : "); Serial.print(t.tempFET, 1); Serial.println(" °C");
}

void rotate() {
    // 1台ずつ時間をずらして再送信（TXバッファ溢れ防止）
    uint32_t perVescInterval = CMD_INTERVAL_MS / NUM_VESCS;
    if (millis() - lastCmdMs > perVescInterval) {
        lastCmdMs = millis();
        vesc.vesc_set_erpm(VESC_IDS[cmdIndex], currentErpm[cmdIndex]);
        cmdIndex = (cmdIndex + 1) % NUM_VESCS;
    }

    // テレメトリ表示
    if (millis() - lastTelemMs > TELEM_INTERVAL_MS) {
        lastTelemMs = millis();
        Serial.println("========== VESC Telemetry ==========");
        for (uint8_t i = 0; i < NUM_VESCS; i++) {
            VESC_CAN::Telemetry telem;
            if (vesc.get_telemetry(VESC_IDS[i], telem)) {
                printTelemetry(telem, currentErpm[i]);
            } else {
                Serial.print("  -- VESC ID="); Serial.print(VESC_IDS[i]);
                Serial.println(" : テレメトリ未受信 --");
            }
        }
        Serial.println("====================================");
    }
}

// ============================================================
// setup
// ============================================================
void setup() {
    Serial.begin(115200);

    if (!vesc.initialize()) {
        Serial.println("[ERROR] CAN バス初期化失敗");
        while (true) {}
    }
    Serial.println("[OK] CAN バス初期化成功");

    forward(TARGET_ERPM);
}

// ============================================================
// loop
// ============================================================
void loop() {
    // 受信フレームを処理
    vesc.spin();
    rotate();
}