/**
 * vesc_can_sample.ino
 * ============================================================
 * VESC CAN Bus サンプルスケッチ (Arduino UNO R4 Minima/WiFi)
 * ── 複数VESC デューティ比制御版（送信分散対応）──
 * ============================================================
 *
 * デューティ比について:
 *   -1.0 〜 1.0 の範囲で指定（正=正転 / 負=逆転）
 *   例) 0.1f = 10%出力, -0.3f = 逆転30%出力
 *
 * ライブラリ:
 *   vesc_can_bus_uno_r4.h / .cpp を同じフォルダに置くこと
 */

#include "vesc_can_bus_uno_r4.h"

// ============================================================
// 設定
// ============================================================

static constexpr uint8_t NUM_VESCS = 4;

struct VescConfig {
    uint8_t id;
    float   targetErpm;  // -1.0 〜 1.0
};

static const VescConfig VESCS[NUM_VESCS] = {
    { 10,  10000 },   // ID=10
    { 11, -10000 },   // ID=11
    { 12, -10000 },   // ID=12
    { 13,  10000 },   // ID=13
};

static constexpr CanBitRate CAN_BITRATE       = CanBitRate::BR_500k;
// 1台あたりのコマンド送信間隔 = CMD_INTERVAL_MS / NUM_VESCS
// 例）400ms / 4台 = 100msごとに1台ずつ送信
static constexpr uint32_t   CMD_INTERVAL_MS   = 4;
static constexpr uint32_t   TELEM_INTERVAL_MS = 1000;

// ============================================================
// グローバル
// ============================================================
VESC_CAN vesc(0, CAN_BITRATE, /*debug=*/false);

uint32_t lastCmdMs   = 0;
uint32_t lastTelemMs = 0;
uint8_t  cmdIndex    = 0;  // 次に送信するVESCのインデックス

// ============================================================
// テレメトリ表示（1台分）
// ============================================================
void printTelemetry(const VESC_CAN::Telemetry &t, float targetDuty) {
    Serial.print("  -- VESC ID="); Serial.print(t.id); Serial.println(" --");
    Serial.print("    Duty 目標/実測 : ");
    Serial.print(targetDuty * 100.0f, 1); Serial.print("% / ");
    Serial.print(t.dutyCycleNow * 100.0f, 1); Serial.println("%");
    Serial.print("    ERPM           : "); Serial.println(t.erpm);
    Serial.print("    Motor Current  : "); Serial.print(t.avgMotorCurrent, 2); Serial.println(" A");
    Serial.print("    Input Voltage  : "); Serial.print(t.inpVoltage, 1); Serial.println(" V");
    Serial.print("    FET Temp       : "); Serial.print(t.tempFET, 1); Serial.println(" °C");
}

// ============================================================
// setup
// ============================================================
void setup() {
    Serial.begin(115200);
    Serial.println("VESC CAN 複数台Duty制御サンプル起動（送信分散版）");

    if (!vesc.initialize()) {
        Serial.println("[ERROR] CAN バス初期化失敗");
        while (true) {}
    }
    Serial.println("[OK] CAN バス初期化成功");

    // 起動時に全台へ順番に送信（各台の間に少し待つ）
    for (uint8_t i = 0; i < NUM_VESCS; i++) {
        vesc.vesc_set_erpm(VESCS[i].id, VESCS[i].targetErpm);
        Serial.print("erpm送信 -> ID="); Serial.print(VESCS[i].id);
        Serial.println(", erpm="); Serial.print(VESCS[i].targetErpm , 1);
        delay(1);  // 送信間に1ms待つ
    }
}

// ============================================================
// loop
// ============================================================
void loop() {
    // 受信フレームを処理
    vesc.spin();

    // 1台ずつ時間をずらして送信（TXバッファ溢れ防止）
    // CMD_INTERVAL_MS / NUM_VESCS ごとに1台送信
    uint32_t perVescInterval = CMD_INTERVAL_MS / NUM_VESCS;
    if (millis() - lastCmdMs > perVescInterval) {
        lastCmdMs = millis();
        vesc.vesc_set_erpm(VESCS[cmdIndex].id, VESCS[cmdIndex].targetErpm);
        cmdIndex = (cmdIndex + 1) % NUM_VESCS;
    }

    // テレメトリ表示
    if (millis() - lastTelemMs > TELEM_INTERVAL_MS) {
        lastTelemMs = millis();
        Serial.println("========== VESC Telemetry ==========");
        for (uint8_t i = 0; i < NUM_VESCS; i++) {
            VESC_CAN::Telemetry telem;
            if (vesc.get_telemetry(VESCS[i].id, telem)) {
                printTelemetry(telem, VESCS[i].targetErpm);
            } else {
                Serial.print("  -- VESC ID="); Serial.print(VESCS[i].id);
                Serial.println(" : テレメトリ未受信 --");
            }
        }
        Serial.println("====================================");
    }
}
