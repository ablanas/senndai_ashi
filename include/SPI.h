#pragma once
/**
 * SPI.h  ── スタブ（UNO R4 + Adafruit BusIO 向け）
 * PCA9685 は I2C のみ使用するため SPI の実装は不要。
 * Adafruit_SPIDevice が要求する型・定数だけ定義する。
 *
 * 注意: MSBFIRST / LSBFIRST は UNO R4 フレームワークが
 *       BitOrder 列挙型として定義済みのため、ここでは定義しない。
 */

#include <stdint.h>

// SPI モード定数
#define SPI_MODE0 0x00
#define SPI_MODE1 0x04
#define SPI_MODE2 0x08
#define SPI_MODE3 0x0C

// SPISettings スタブ
class SPISettings {
public:
    SPISettings(uint32_t, uint8_t, uint8_t) {}
    SPISettings() {}
};

// SPIClass スタブ
class SPIClass {
public:
    void begin() {}
    void end() {}
    void beginTransaction(SPISettings) {}
    void endTransaction() {}
    uint8_t transfer(uint8_t) { return 0; }
    void transfer(void *, size_t) {}
};

// グローバル SPI インスタンス
extern SPIClass SPI;