#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

static constexpr uint8_t NUM_SE = 7;
static constexpr uint8_t SE_ADDR = 0x60;
static constexpr uint16_t SE_OPEN[NUM_SE] = {1900,1500,1100,600,1000,800,1600};
static constexpr uint16_t SE_CLOSE[NUM_SE] = {2400,1900,1600,1500,2000,1800,2400};

#define SERVOMIN  150 // This is the 'minimum' pulse length count (out of 4096)
#define SERVOMAX  600 // This is the 'maximum' pulse length count (out of 4096)
#define USMIN  600 // This is the rounded 'minimum' microsecond length based on the minimum pulse of 150
#define USMAX  2400 // This is the rounded 'maximum' microsecond length based on the maximum pulse of 600
#define SERVO_FREQ 50 // Analog servos run at ~50 Hz updates

Adafruit_PWMServoDriver se_pwm = Adafruit_PWMServoDriver(SE_ADDR);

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

void setup() {
    Serial.begin(115200);
    Serial.println("BD6231 + PCA9685 モーター制御起動");

    se_pwm.begin();
    se_pwm.setOscillatorFrequency(27000000);
    se_pwm.setPWMFreq(SERVO_FREQ);
    delay(10);

    Serial.println("[OK] PCA9685 初期化完了");

}

void loop() {
    // setMotor(1, PWM_MAX/2, 1);
    // for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    //     setMotor(i, PWM_MAX/2, 1);
    //     Serial.println(i);
    //     delay(3000);
    //     stopAll();
    // }
    delay(3000);
    for(uint8_t i = 0; i < 7; i++) {
        se_pwm.writeMicroseconds(i, SE_OPEN[i]);
        Serial.println(SE_OPEN[i]);
    }
    delay(5000);
    for(uint8_t i = 0; i < 7; i++) {
        se_pwm.writeMicroseconds(i, SE_CLOSE[i]);
        Serial.println(SE_CLOSE[i]);
    }
}
