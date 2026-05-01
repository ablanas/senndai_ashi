/**
 * bd6231_pca9685.ino
 * ============================================================
 * PCA9685 + BD6231 モーター制御サンプル (Arduino UNO R4)
 * ============================================================
 *
 * PCA9685チャンネル割り当て（1台あたり2ch使用）:
 *   Motor 0 : FIN=ch0, RIN=ch1
 *   Motor 1 : FIN=ch2, RIN=ch3
 *   Motor 2 : FIN=ch4, RIN=ch5
 *   （台数を増やす場合は以下の MOTORS[] に追加するだけ）
 *
 * BD6231 制御ロジック:
 *   正転 : FIN=PWM, RIN=0
 *   逆転 : FIN=0,   RIN=PWM
 *   停止 : FIN=0,   RIN=0
 *   ブレーキ: FIN=4095, RIN=4095
 *
 * ⚠️ 注意:
 *   BD6231の推奨PWM周波数は20kHz〜100kHz。
 *   PCA9685の最大出力は約1500Hzのため、仕様外動作になります。
 *   モーターが唸る場合は許容範囲として使用してください。
 *
 * 必要ライブラリ（Arduino IDEのライブラリマネージャからインストール）:
 *   Adafruit PWM Servo Driver Library
 *
 * 配線:
 *   Arduino SDA (A4) --> PCA9685 SDA
 *   Arduino SCL (A5) --> PCA9685 SCL
 *   Arduino 3.3V/5V  --> PCA9685 VCC
 *   Arduino GND      --> PCA9685 GND
 *   PCA9685 V+       --> モータードライバ用電源（BD6231のVCC）
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// ============================================================
// 設定
// ============================================================

// PCA9685のI2Cアドレス（デフォルト: 0x40）
static constexpr uint8_t DC_ADDR = 0x40;
static constexpr uint8_t SE_ADDR = 0x41;

// PWM周波数（PCA9685の最大値）
static constexpr float PWM_FREQ = 1000.0f;

// PWMの最大値（12bit = 0〜4095）
static constexpr uint16_t PWM_MAX = 4095;

#define SERVOMIN  150 // This is the 'minimum' pulse length count (out of 4096)
#define SERVOMAX  600 // This is the 'maximum' pulse length count (out of 4096)
#define USMIN  600 // This is the rounded 'minimum' microsecond length based on the minimum pulse of 150
#define USMAX  2400 // This is the rounded 'maximum' microsecond length based on the maximum pulse of 600
#define SERVO_FREQ 50 // Analog servos run at ~50 Hz updates


// ============================================================
// モーター設定
// ============================================================
static constexpr uint8_t NUM_MOTORS = 3;

struct MotorConfig {
    uint8_t fin_ch;  // PCA9685 FINチャンネル
    uint8_t rin_ch;  // PCA9685 RINチャンネル
};

static const MotorConfig MOTORS[NUM_MOTORS] = {
    { 0, 1 },  // Motor 0: FIN=ch0, RIN=ch1
    { 2, 3 },  // Motor 1: FIN=ch2, RIN=ch3
    { 4, 5 }  // Motor 2: FIN=ch4, RIN=ch5
};

// ============================================================
// グローバル
// ============================================================
Adafruit_PWMServoDriver dc_pwm = Adafruit_PWMServoDriver(DC_ADDR);
Adafruit_PWMServoDriver se_pwm = Adafruit_PWMServoDriver(SE_ADDR);

// ============================================================
// モーター制御関数
// ============================================================

// speed: 0〜4095（0=停止, 4095=最大）
// dir:   1=正転, -1=逆転, 0=停止（コースト）
void setMotor(uint8_t motor_index, int speed, int dir) {
    if (motor_index >= NUM_MOTORS) return;

    // speedをクランプ
    if (speed < 0)    speed = 0;
    if (speed > PWM_MAX) speed = PWM_MAX;

    uint8_t fin = MOTORS[motor_index].fin_ch;
    uint8_t rin = MOTORS[motor_index].rin_ch;

    if (dir > 0) {
        // 正転
        dc_pwm.setPWM(fin, 0, (uint16_t)speed);
        dc_pwm.setPWM(rin, 0, 0);
    } else if (dir < 0) {
        // 逆転
        dc_pwm.setPWM(fin, 0, 0);
        dc_pwm.setPWM(rin, 0, (uint16_t)speed);
    } else {
        // 停止（コースト）
        dc_pwm.setPWM(fin, 0, 0);
        dc_pwm.setPWM(rin, 0, 0);
    }
}

// ブレーキ（急停止）
void brakeMotor(uint8_t motor_index) {
    if (motor_index >= NUM_MOTORS) return;
    dc_pwm.setPWM(MOTORS[motor_index].fin_ch, 0, PWM_MAX);
    dc_pwm.setPWM(MOTORS[motor_index].rin_ch, 0, PWM_MAX);
}

// 全台停止
void stopAll() {
    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        setMotor(i, 0, 0);
    }
}

// 全台ブレーキ
void brakeAll() {
    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        brakeMotor(i);
    }
}

void setServoPulse(uint8_t n, double pulse) {
    double pulselength;

    pulselength = 1000000;   // 1,000,000 us per second
    pulselength /= SERVO_FREQ;   // Analog servos run at ~60 Hz updates
    Serial.print(pulselength); Serial.println(" us per period");
    pulselength /= 4096;  // 12 bits of resolution
    Serial.print(pulselength); Serial.println(" us per bit");
    pulse *= 1000000;  // convert input seconds to us
    pulse /= pulselength;
    Serial.println(pulse);
    se_pwm.setPWM(n, 0, pulse);
}

// ============================================================
// setup
// ============================================================
void setup() {
    Serial.begin(115200);
    Serial.println("BD6231 + PCA9685 モーター制御起動");

    dc_pwm.begin();
    dc_pwm.setPWMFreq(PWM_FREQ);
    se_pwm.begin();
    se_pwm.setOscillatorFrequency(27000000);
    se_pwm.setPWMFreq(SERVO_FREQ);
    delay(10);

    // 起動時は全台停止
    stopAll();
    Serial.println("[OK] PCA9685 初期化完了");

}

// ============================================================
// loop（ここから自由に制御）
// ============================================================
void loop() {
    // setMotor(1, PWM_MAX/2, 1);
    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        setMotor(i, PWM_MAX/2, 1);
        Serial.println(i);
        delay(3000);
        stopAll();
    }
    delay(3000);
    for (uint16_t pulselen = SERVOMIN; pulselen < SERVOMAX; pulselen++) {
        se_pwm.setPWM(0, 0, pulselen);
    }
    delay(500);
    for (uint16_t pulselen = SERVOMAX; pulselen > SERVOMIN; pulselen--) {
        se_pwm.setPWM(0, 0, pulselen);
    }

    delay(500);

    // Drive each servo one at a time using writeMicroseconds(), it's not precise due to calculation rounding!
    // The writeMicroseconds() function is used to mimic the Arduino Servo library writeMicroseconds() behavior. 
    for (uint16_t microsec = USMIN; microsec < USMAX; microsec++) {
        se_pwm.writeMicroseconds(0, microsec);
    }

    delay(500);
    for (uint16_t microsec = USMAX; microsec > USMIN; microsec--) {
        se_pwm.writeMicroseconds(0, microsec);
    }

    delay(500);
}
