/**
 * vesc_can_sample.cpp
 * ============================================================
 * VESC CAN Bus サンプルスケッチ (Arduino UNO R4 Minima/WiFi)
 * ── タイマー割り込み版（FspTimer 使用）──
 * ============================================================
 *
 * タイマー割り込みの構成:
 *   Timer A (1ms)    ... CAN再送信フラグ
 *   Timer B (1000ms) ... 前進・後退切り替えフラグ
 *   Timer C (1000ms) ... テレメトリ表示フラグ
 *
 * ⚠️ ISR内では処理を行わずフラグを立てるだけにすること。
 *    CAN送信・Serial出力などはすべて loop() 内で実行する。
 *
 * ライブラリ:
 *   vesc_can_bus_uno_r4.h / .cpp を同じフォルダに置くこと
 *   FspTimer は Arduino UNO R4 コアに内蔵（追加不要）
 */

#include "vesc_can_bus_uno_r4.h"
#include <FspTimer.h>

// ============================================================
// 設定
// ============================================================

static constexpr uint8_t  NUM_VESCS         = 4;
static constexpr float    TARGET_ERPM       = 20000.0f;

static constexpr CanBitRate CAN_BITRATE     = CanBitRate::BR_500k;

static constexpr float CMD_INTERVAL_HZ      = 1000.0f;   // 1ms ごと
static constexpr float SWITCH_INTERVAL_HZ   = 0.1f;      // 10秒ごと
static constexpr float TELEM_INTERVAL_HZ    = 1.0f;      // 1秒ごと

// VESCのIDリスト（順番: ID10, ID11, ID12, ID13）
static constexpr uint8_t VESC_IDS[NUM_VESCS] = { 10, 11, 12, 13 };

// ============================================================
// グローバル
// ============================================================
VESC_CAN vesc(0, CAN_BITRATE, /*debug=*/false);

FspTimer timerCmd;     // CAN再送信用 (1ms)
FspTimer timerSwitch;  // 前進・後退切り替え用 (1s)
FspTimer timerTelem;   // テレメトリ表示用 (1s)

// ISR → loop() へ渡すフラグ（volatile必須）
volatile bool flagCmd    = false;
volatile bool flagSwitch = false;
volatile bool flagTelem  = false;

uint8_t cmdIndex  = 0;
bool    isForward = true;

float currentErpm[NUM_VESCS] = { 0 };

int speed = 0;
unsigned long startTime;
unsigned long currentTime;
int state = 0;

// ============================================================
// ISR（割り込みハンドラ） ── フラグを立てるだけ
// ============================================================
void onTimerCmd(timer_callback_args_t *) {
    flagCmd = true;
}


void onTimerTelem(timer_callback_args_t *) {
    flagTelem = true;
}

// ============================================================
// タイマー初期化ヘルパー
// GPTimerCbk_f = void (*)(timer_callback_args_t *)
// ============================================================
bool setupTimer(FspTimer &timer, float hz, GPTimerCbk_f callback) {
    uint8_t timerType = AGT_TIMER;
    int8_t  timerNum  = FspTimer::get_available_timer(timerType);
    if (timerNum < 0) {
        timerType = GPT_TIMER;
        timerNum  = FspTimer::get_available_timer(timerType);
    }
    if (timerNum < 0) return false;

    if (!timer.begin(TIMER_MODE_PERIODIC, timerType, (uint8_t)timerNum,
                     hz, 0.0f, callback)) return false;

    timer.setup_overflow_irq();
    timer.open();
    timer.start();
    return true;
}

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
 * 前進: 正転・正転・逆転・逆転
 * ID10=正転, ID11=正転, ID12=逆転, ID13=逆転
 */
void forward(float erpm) {
    driveForward(VESC_IDS[0], erpm);  currentErpm[0] =  abs(erpm);
    driveForward(VESC_IDS[1], erpm);  currentErpm[1] =  abs(erpm);
    driveReverse(VESC_IDS[2], erpm);  currentErpm[2] = -abs(erpm);
    driveReverse(VESC_IDS[3], erpm);  currentErpm[3] = -abs(erpm);
}

/**
 * 後退: 逆転・逆転・正転・正転
 * ID10=逆転, ID11=逆転, ID12=正転, ID13=正転
 */
void reverse(float erpm) {
    driveReverse(VESC_IDS[0], erpm);  currentErpm[0] = -abs(erpm);
    driveReverse(VESC_IDS[1], erpm);  currentErpm[1] = -abs(erpm);
    driveForward(VESC_IDS[2], erpm);  currentErpm[2] =  abs(erpm);
    driveForward(VESC_IDS[3], erpm);  currentErpm[3] =  abs(erpm);
}

void left(float erpm) {
    driveReverse(VESC_IDS[0], erpm);  currentErpm[0] = -abs(erpm);
    driveForward(VESC_IDS[1], erpm*0.5);  currentErpm[1] =  abs(erpm*0.5);
    driveForward(VESC_IDS[2], erpm);  currentErpm[2] =  abs(erpm);
    driveReverse(VESC_IDS[3], erpm*0.5);  currentErpm[3] = -abs(erpm*0.5);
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

    if (!setupTimer(timerCmd,    CMD_INTERVAL_HZ,    onTimerCmd))    Serial.println("[ERROR] timerCmd 初期化失敗");
    if (!setupTimer(timerTelem,  TELEM_INTERVAL_HZ,  onTimerTelem))  Serial.println("[ERROR] timerTelem 初期化失敗");

    Serial.println("[開始] 前進");
    startTime = millis();

}

// ============================================================
// loop  ── フラグを確認して実際の処理を実行する
// ============================================================
void loop() {
    vesc.spin();

    // CAN 再送信（1ms ごと・1台ずつ分散）
    if (flagCmd) {
        flagCmd = false;
        vesc.vesc_set_erpm(VESC_IDS[cmdIndex], currentErpm[cmdIndex]);
        cmdIndex = (cmdIndex + 1) % NUM_VESCS;
    }

    currentTime = millis();
    switch(state) {
        case 0:
            reverse(1);
            if (currentTime - startTime >= 5000) {
                state = 2;
                startTime = currentTime;
            }
            break;
        case 1:
            if((currentTime - startTime)*3 <= TARGET_ERPM) {
                reverse((currentTime - startTime)*3);
            } else {
                reverse(TARGET_ERPM);
            }
            if(currentTime - startTime >= 13000) {
                state = 2;
                startTime = currentTime;
                reverse(1);
            }
            break;
        case 2:
            if((currentTime - startTime)*5 <= TARGET_ERPM) {
                left((currentTime - startTime)*5);
            } else {
                left(TARGET_ERPM);
            }
            if(currentTime - startTime >= 15000) {
                state = 3;
                startTime = currentTime;
                reverse(1);
            }
            break;
        case 3:
            reverse(1);
            break;
    }

    // テレメトリ表示（1秒ごと）
    if (flagTelem) {
        flagTelem = false;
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