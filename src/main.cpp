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
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#define SERVOMIN  150 // This is the 'minimum' pulse length count (out of 4096)
#define SERVOMAX  600 // This is the 'maximum' pulse length count (out of 4096)
#define USMIN  600 // This is the rounded 'minimum' microsecond length based on the minimum pulse of 150
#define USMAX  2400 // This is the rounded 'maximum' microsecond length based on the maximum pulse of 600
#define SERVO_FREQ 50 // Analog servos run at ~50 Hz updates

// ============================================================
// 設定
// ============================================================

static constexpr uint8_t  NUM_VESCS         = 4;
static constexpr float    TARGET_ERPM       = 20000.0f;

static constexpr CanBitRate CAN_BITRATE     = CanBitRate::BR_500k;

static constexpr float CMD_INTERVAL_HZ      = 1000.0f;   // 1ms ごと
static constexpr float SWITCH_INTERVAL_HZ   = 0.1f;      // 10秒ごと
static constexpr float TELEM_INTERVAL_HZ    = 1.0f;      // 1秒ごと
static constexpr float DC_INTERVAL_HZ      = 100.0f;    // 10ms ごと

// VESCのIDリスト（順番: ID10, ID11, ID12, ID13）
static constexpr uint8_t VESC_IDS[NUM_VESCS] = { 10, 11, 12, 13 };

static constexpr uint8_t DC_ADDR = 0x40;

static constexpr float PWM_FREQ = 1000.0f;

static constexpr uint16_t PWM_MAX = 4095;

static constexpr uint8_t NUM_DC_MOTORS = 5;

struct MotorConfig {
    uint8_t fin_ch;  // PCA9685 FINチャンネル
    uint8_t rin_ch;  // PCA9685 RINチャンネル
};

static const MotorConfig MOTORS[NUM_DC_MOTORS] = {
    { 0, 1 },  // Motor 0: FIN=ch0, RIN=ch1
    { 2, 3 },  // Motor 1: FIN=ch2, RIN=ch3
    { 4, 5 },  // Motor 2: FIN=ch4, RIN=ch5
    { 6, 7 },  // Motor 3: FIN=ch6, RIN=ch7
    { 10, 11 }   // Motor 4: FIN=ch10, RIN=ch11
};

static constexpr uint8_t START_BUTTON_PIN = 2; // スタートボタンのピン番号
static constexpr uint8_t MAKITORI_BUTTON_PIN = 3; // マキトリボタンのピン番号

static constexpr uint8_t NUM_SE = 7;
static constexpr uint8_t SE_ADDR = 0x60;
static constexpr uint16_t SE_OPEN[NUM_SE] = {1900,1450,1100,600,1000,800,1600};
static constexpr uint16_t SE_CLOSE[NUM_SE] = {2400,1900,1600,1500,2000,1800,2400};
// ============================================================
// グローバル
// ============================================================
VESC_CAN vesc(0, CAN_BITRATE, /*debug=*/false);

FspTimer timerCmd;     // CAN再送信用 (1ms)
FspTimer timerSwitch;  // 前進・後退切り替え用 (1s)
FspTimer timerTelem;   // テレメトリ表示用 (1s)
FspTimer timerDC;     // DCモーター制御用 (10ms)

// ISR → loop() へ渡すフラグ（volatile必須）
volatile bool flagCmd    = false;
volatile bool flagSwitch = false;
volatile bool flagTelem  = false;
volatile bool flagDC = false;

uint8_t cmdIndex  = 0;
uint8_t DCCmdIndex = 0;
bool    isForward = true;

float currentErpm[NUM_VESCS] = { 0 };
int DCCurrentPwm[NUM_DC_MOTORS] = { 0 };
int SECurrentPwm[NUM_SE] = { 0 };
int lastDCPwm[NUM_DC_MOTORS] = {0};
int lastSEPwm[NUM_SE] = {0};

int speed = 0;
unsigned long startTime;
unsigned long currentTime;
int state = 0;

Adafruit_PWMServoDriver dc_pwm = Adafruit_PWMServoDriver(DC_ADDR);
Adafruit_PWMServoDriver se_pwm = Adafruit_PWMServoDriver(SE_ADDR);

// ============================================================
// ISR（割り込みハンドラ） ── フラグを立てるだけ
// ============================================================
void onTimerCmd(timer_callback_args_t *) {
    flagCmd = true;
}


void onTimerTelem(timer_callback_args_t *) {
    flagTelem = true;
}

void onTimerDC(timer_callback_args_t *) {
    flagDC = true;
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
    currentErpm[0] =  abs(erpm);
    currentErpm[1] =  abs(erpm);
    currentErpm[2] = -abs(erpm);
    currentErpm[3] = -abs(erpm);
}

/**
 * 後退: 逆転・逆転・正転・正転
 * ID10=逆転, ID11=逆転, ID12=正転, ID13=正転
 */
void reverse(float erpm) {
    currentErpm[0] = -abs(erpm);
    currentErpm[1] = -abs(erpm);
    currentErpm[2] =  abs(erpm);
    currentErpm[3] =  abs(erpm);
}

void left(float erpm) {
    currentErpm[0] = -abs(erpm);
    currentErpm[1] =  abs(erpm*0.5);
    currentErpm[2] =  abs(erpm);
    currentErpm[3] = -abs(erpm*0.5);
}

void right(float erpm) {
    currentErpm[0] =  abs(erpm);
    currentErpm[1] = -abs(erpm);
    currentErpm[2] = -abs(erpm);
    currentErpm[3] =  abs(erpm);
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
// モーター制御関数
// ============================================================

// speed: -4095〜4095（0=停止, 4095=最大）
void setMotor(uint8_t motor_index, int speed) {
    if (motor_index >= NUM_DC_MOTORS) return;

    // speedをクランプ
    if (speed < -PWM_MAX) speed = -PWM_MAX;
    if (speed > PWM_MAX) speed = PWM_MAX;

    uint8_t fin = MOTORS[motor_index].fin_ch;
    uint8_t rin = MOTORS[motor_index].rin_ch;

    if (speed > 0) {
        // 正転
        dc_pwm.setPWM(fin, 0, (uint16_t)speed);
        dc_pwm.setPWM(rin, 0, 0);
    } else if (speed < 0) {
        // 逆転
        dc_pwm.setPWM(fin, 0, 0);
        dc_pwm.setPWM(rin, 0, (uint16_t)(-speed));
    } else {
        // 停止（コースト）
        dc_pwm.setPWM(fin, 0, 0);
        dc_pwm.setPWM(rin, 0, 0);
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
    pinMode(START_BUTTON_PIN, INPUT_PULLDOWN);
    pinMode(MAKITORI_BUTTON_PIN, INPUT);

    if (!vesc.initialize()) {
        Serial.println("[ERROR] CAN バス初期化失敗");
        while (true) {}
    }
    Serial.println("[OK] CAN バス初期化成功");

    dc_pwm.begin();
    dc_pwm.setPWMFreq(PWM_FREQ);

    se_pwm.begin();
    se_pwm.setOscillatorFrequency(27000000);
    se_pwm.setPWMFreq(SERVO_FREQ);

    Wire.setClock(400000);

    if (!setupTimer(timerCmd,    CMD_INTERVAL_HZ,    onTimerCmd))    Serial.println("[ERROR] timerCmd 初期化失敗");
    if (!setupTimer(timerTelem,  TELEM_INTERVAL_HZ,  onTimerTelem))  Serial.println("[ERROR] timerTelem 初期化失敗");
    if (!setupTimer(timerDC,     DC_INTERVAL_HZ,     onTimerDC))     Serial.println("[ERROR] timerDC 初期化失敗");
    Serial.println("[開始] 前進");
    startTime = millis();
    for(uint8_t i = 0; i < NUM_SE; i++) {
        SECurrentPwm[i] = SE_CLOSE[i];
    }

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

    if (flagDC) {
        flagDC = false;

        if (DCCurrentPwm[DCCmdIndex] != lastDCPwm[DCCmdIndex]) {

            setMotor(DCCmdIndex, DCCurrentPwm[DCCmdIndex]);

            lastDCPwm[DCCmdIndex] = DCCurrentPwm[DCCmdIndex];
        }

        if(SECurrentPwm[DCCmdIndex] != lastSEPwm[DCCmdIndex]) {

            se_pwm.writeMicroseconds(DCCmdIndex, SECurrentPwm[DCCmdIndex]);

            lastSEPwm[DCCmdIndex] = SECurrentPwm[DCCmdIndex];
        }

        DCCmdIndex = (DCCmdIndex + 1) % NUM_DC_MOTORS;
    }

    currentTime = millis();
    switch(state) {
        case 0:
            reverse(1);
            if(digitalRead(START_BUTTON_PIN) == HIGH) {
                state = 1;
                startTime = currentTime;
            }
            if(digitalRead(MAKITORI_BUTTON_PIN) == HIGH) {
                state = -1;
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
                state++;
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
            if(currentTime - startTime >= 6000) {
                state++;
                startTime = currentTime;
                reverse(1);
            }
            break;
        case 3:
            if((currentTime - startTime)*5 <= TARGET_ERPM) {
                reverse((currentTime - startTime)*5);
            } else {
                reverse(TARGET_ERPM);
            }
            if(currentTime - startTime >= 6000) {
                state++;
                startTime = currentTime;
                reverse(1);
                DCCurrentPwm[1] = PWM_MAX/2;
            }
            break;
        case 4:
            if(currentTime - startTime >= 11000) {
                state++;
                startTime = currentTime;
                DCCurrentPwm[1] = 0;
            }
            break;
        case 5:
            if((currentTime - startTime)*3 <= TARGET_ERPM) {
                left((currentTime - startTime)*3);
            } else {
                left(TARGET_ERPM);
            }
            if(currentTime - startTime >=10000) {
                state++;
                startTime = currentTime;
                reverse(1);
            }
            break;
        case 6:
            if((currentTime - startTime)*3 <= TARGET_ERPM) {
                right((currentTime - startTime)*3);
            } else {
                right(TARGET_ERPM);
            }
            if(currentTime - startTime >= 2000) {
                state++;
                startTime = currentTime;
                reverse(1);
            }
            break;
        case 7:
            if((currentTime - startTime)*5 <= TARGET_ERPM) {
                reverse((currentTime - startTime)*5);
            } else {
                reverse(TARGET_ERPM);
            }
            if(currentTime - startTime >= 2000) {
                state++;
                startTime = currentTime;
                reverse(1);
                DCCurrentPwm[0] = PWM_MAX;
                DCCurrentPwm[2] = -PWM_MAX;
                DCCurrentPwm[3] = -PWM_MAX;
                DCCurrentPwm[4] = -PWM_MAX;
            }
            break;
        case 8:
            if((currentTime - startTime)*5 <= TARGET_ERPM/8) {
                forward((currentTime - startTime)*3);
            } else {
                forward(TARGET_ERPM/6);
            }
            if(currentTime - startTime >= 30000) {
                state++;
                startTime = currentTime;
                forward(1);
            }
            break;
        case 9:
            if(currentTime-startTime >= 10000) {
                state++;
                startTime = currentTime
                DCCurrentPwm[2] = 0;
                DCCurrentPwm[4] = 0;
                DCCurrentPwm[1] = -PWM_MAX/2;
            }
        case 10:
            if((currentTime - startTime)*5 <= TARGET_ERPM) {
                reverse((currentTime - startTime)*5);
            } else {
                reverse(TARGET_ERPM);
            }
            if(currentTime - startTime >= 12000) {
                state++;
                startTime = currentTime;
                reverse(1);
            }
            break;
        case 11:
            if(currentTime - startTime >= 3000) {
                state++;
                startTime = currentTime;
                DCCurrentPwm[1] = 0;
            }
            break;
        case 12:
            if((currentTime - startTime)%4000 <= 2000) {
                right((currentTime - startTime)%4000*5);
            } else {
                reverse(((currentTime - startTime)%4000-2000)*5);
            }
            if(currentTime - startTime >= 44000) {
                state++;
                startTime = currentTime;
                reverse(1);
            }
            break;
        case 13:
            if((currentTime - startTime)*5 <= TARGET_ERPM) {
                forward((currentTime - startTime)*3);
            } else {
                forward(TARGET_ERPM);
            }
            if(currentTime - startTime >= 4000) {
                state++;
                startTime = currentTime;
                reverse(1);
            }
            break;
        case 14:
            SECurrentPwm[1] = SE_OPEN[1];
            if(currentTime - startTime >= 10000) {
                state++;
                startTime = currentTime;
                SECurrentPwm[1] = SE_CLOSE[1];
            }
            break;
        case 15:
            SECurrentPwm[0] = SE_OPEN[0];
            if(currentTime - startTime >= 5000) {
                state++;
                startTime = currentTime;
                SECurrentPwm[0] = SE_CLOSE[0];
            }
            break;
        case 16:
            break;
        case -1:
            DCCurrentPwm[1] = -PWM_MAX/2;
            if(digitalRead(MAKITORI_BUTTON_PIN) == LOW) {
                state = 0;
                DCCurrentPwm[1] = 0;
                startTime = currentTime;
            }

            break;
        case -2:
            DCCurrentPwm[0] = PWM_MAX;
            DCCurrentPwm[3] = -PWM_MAX;
            if(digitalRead(MAKITORI_BUTTON_PIN) == LOW) {
                state = 0;
                DCCurrentPwm[0] = 0;
                DCCurrentPwm[3] = 0;
                startTime = currentTime;
            }
            break;
        case -3:
            if((currentTime - startTime)%4000 <= 2000) {
                right((currentTime - startTime)%4000*5);
            } else {
                reverse(((currentTime - startTime)%4000-2000)*5);
            }
            if(digitalRead(MAKITORI_BUTTON_PIN) == LOW) {
                reverse(1);
                state = 0;
                startTime = currentTime;
            }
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
        Serial.print("state: "); Serial.println(state);
    }
}