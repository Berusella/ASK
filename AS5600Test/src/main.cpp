#include <Arduino.h>
#include <SoftwareSerial.h>
#include <SoftwareWire.h>

static constexpr uint8_t  PIN_BT_RX  = A1;  // SoftSerial RX — module TX → MCU PC1 (DIP pin 24)
static constexpr uint8_t  PIN_BT_TX  = A0;  // SoftSerial TX — MCU PC0 → module RX (DIP pin 23)
static constexpr uint32_t BT_BAUD    = 9600;
static constexpr uint8_t  LINE_BUF_SIZE = 32;
static constexpr uint8_t AS5600_ADDR       = 0x36;
static constexpr uint8_t AS5600_REG_STATUS = 0x0B;  // bit3 MH, bit4 ML, bit5 MD
static constexpr uint8_t AS5600_REG_ANGLE_H = 0x0E; // ANGLE (filtered) high byte
// ANGLE low byte is at 0x0F; read as 2 bytes.
static constexpr uint8_t AS5600_REG_AGC    = 0x1A;  // 0-255

static constexpr uint8_t PIN_SDA1 = 3;              // Arduino D3 = PD3 (DIP pin 5)  — sensor M1
static constexpr uint8_t PIN_SCL1 = 4;              // Arduino D4 = PD4 (DIP pin 6)  — sensor M1
static constexpr uint8_t PIN_SDA2 = 1;              // Arduino D1 = PD1 (DIP pin 3)  — sensor M2 (shared with HW USART TX, unused here)
static constexpr uint8_t PIN_SCL2 = 2;              // Arduino D2 = PD2 (DIP pin 4)  — sensor M2
static constexpr uint8_t PIN_SDA3 = 5;              // Arduino D5 = PD5 (DIP pin 11) — sensor M3
static constexpr uint8_t PIN_SCL3 = 6;              // Arduino D6 = PD6 (DIP pin 12) — sensor M3
static constexpr uint8_t PIN_SDA4 = 7;              // Arduino D7 = PD7 (DIP pin 13) — sensor M4
static constexpr uint8_t PIN_SCL4 = 8;              // Arduino D8 = PB0 (DIP pin 14) — sensor M4

SoftwareSerial btSerial(PIN_BT_RX, PIN_BT_TX);
SoftwareWire   i2c1(PIN_SDA1, PIN_SCL1);
SoftwareWire   i2c2(PIN_SDA2, PIN_SCL2);
SoftwareWire   i2c3(PIN_SDA3, PIN_SCL3);
SoftwareWire   i2c4(PIN_SDA4, PIN_SCL4);

static char    lineBuf[LINE_BUF_SIZE];
static uint8_t lineLen = 0;
static bool    overflowed = false;

static bool equalsIgnoreCase(const char *a, const char *b) {
    while (*a && *b) {
        char ca = *a, cb = *b;
        if (ca >= 'a' && ca <= 'z') ca = (char)(ca - 'a' + 'A');
        if (cb >= 'a' && cb <= 'z') cb = (char)(cb - 'a' + 'A');
        if (ca != cb) return false;
        a++; b++;
    }
    return *a == '\0' && *b == '\0';
}

// Drop any bytes currently in the SoftwareSerial RX buffer. Called after
// every reply to discard phantom bytes latched by crosstalk between
// adjacent TX/RX pins during the TX burst.
static void drainRx() {
    while (btSerial.available() > 0) {
        (void)btSerial.read();
    }
}

// Common helper: point AS5600 at `reg`, then read `nBytes` into `buf`.
// Returns true on success. Any I2C error (NACK, timeout) → false.
static bool as5600_readRegs(SoftwareWire &bus, uint8_t reg, uint8_t *buf, uint8_t nBytes) {
    bus.beginTransmission(AS5600_ADDR);
    bus.write(reg);
    // Use stop+restart (endTransmission() with default true) instead of
    // repeated start — SoftwareWire handles it more reliably, and the
    // AS5600 accepts both per datasheet.
    uint8_t err = bus.endTransmission();
    if (err != 0) return false;

    uint8_t got = bus.requestFrom((uint8_t)AS5600_ADDR, nBytes);
    if (got != nBytes) return false;

    for (uint8_t i = 0; i < nBytes; i++) {
        buf[i] = (uint8_t)bus.read();
    }
    return true;
}

static bool as5600_readAngle(SoftwareWire &bus, uint16_t &out) {
    uint8_t b[2];
    if (!as5600_readRegs(bus, AS5600_REG_ANGLE_H, b, 2)) return false;
    out = ((uint16_t)(b[0] & 0x0F) << 8) | b[1];   // 12-bit, 0..4095
    return true;
}

static bool as5600_readStatus(SoftwareWire &bus, uint8_t &out) {
    return as5600_readRegs(bus, AS5600_REG_STATUS, &out, 1);
}

static bool as5600_readAgc(SoftwareWire &bus, uint8_t &out) {
    return as5600_readRegs(bus, AS5600_REG_AGC, &out, 1);
}

static void replyAngleFor(const __FlashStringHelper *label, SoftwareWire &bus) {
    btSerial.print(label);
    btSerial.print(' ');
    uint16_t raw;
    if (!as5600_readAngle(bus, raw)) {
        btSerial.print(F("ERR I2C\r\n"));
        return;
    }
    // Convert to degrees with one decimal place without using float prints
    // (SoftwareSerial + %f is heavy). deg10 = raw * 3600 / 4096 → 0..3599.
    uint16_t deg10 = (uint32_t)raw * 3600UL / 4096UL;
    uint16_t whole = deg10 / 10;
    uint8_t  frac  = deg10 % 10;

    btSerial.print(F("ANGLE="));
    btSerial.print(raw);
    btSerial.print(F(" DEG="));
    btSerial.print(whole);
    btSerial.print('.');
    btSerial.print(frac);
    btSerial.print(F("\r\n"));
}

static void replyAngle() {
    replyAngleFor(F("M1"), i2c1);
    replyAngleFor(F("M2"), i2c2);
    replyAngleFor(F("M3"), i2c3);
    replyAngleFor(F("M4"), i2c4);
    drainRx();
}

static void replyStatusFor(const __FlashStringHelper *label, SoftwareWire &bus) {
    btSerial.print(label);
    btSerial.print(' ');
    uint8_t status;
    uint8_t agc;
    if (!as5600_readStatus(bus, status) || !as5600_readAgc(bus, agc)) {
        btSerial.print(F("ERR I2C\r\n"));
        return;
    }
    bool md = (status & (1 << 5)) != 0;   // magnet detected
    bool ml = (status & (1 << 4)) != 0;   // magnet too weak (too far)
    bool mh = (status & (1 << 3)) != 0;   // magnet too strong (too close)

    btSerial.print(F("MAG="));
    if (!md)       btSerial.print(F("NONE"));
    else if (mh)   btSerial.print(F("HIGH"));
    else if (ml)   btSerial.print(F("LOW"));
    else           btSerial.print(F("OK"));

    btSerial.print(F(" AGC="));
    btSerial.print(agc);
    btSerial.print(F("\r\n"));
}

static void replyStatus() {
    replyStatusFor(F("M1"), i2c1);
    replyStatusFor(F("M2"), i2c2);
    replyStatusFor(F("M3"), i2c3);
    replyStatusFor(F("M4"), i2c4);
    drainRx();
}

static void replyHelp() {
    btSerial.print(F("CMDS: ? STATUS HELP (replies prefixed M1..M4)\r\n"));
    drainRx();
}

static void handleLine(const char *line) {
    if (equalsIgnoreCase(line, "?")) {
        replyAngle();
        return;
    }
    if (equalsIgnoreCase(line, "STATUS")) {
        replyStatus();
        return;
    }
    if (equalsIgnoreCase(line, "HELP")) {
        replyHelp();
        return;
    }
    btSerial.print(F("ERR UNKNOWN: '"));
    btSerial.print(line);
    btSerial.print(F("'\r\n"));
    drainRx();
}

static void resetLine() {
    lineLen = 0;
    lineBuf[0] = '\0';
    overflowed = false;
}

static void pumpSerial() {
    while (btSerial.available() > 0) {
        char c = (char)btSerial.read();

        if (c == '\r' || c == '\n') {
            if (overflowed) {
                btSerial.print(F("ERR OVERFLOW\r\n"));
                drainRx();
                resetLine();
                continue;
            }
            if (lineLen == 0) continue;  // Ignore empty lines (CRLF).
            lineBuf[lineLen] = '\0';
            handleLine(lineBuf);
            resetLine();
            continue;
        }

        if (overflowed) continue;

        if (lineLen >= LINE_BUF_SIZE - 1) {
            overflowed = true;
            continue;
        }

        lineBuf[lineLen++] = c;
    }
}

void setup() {
    i2c1.begin();
    i2c2.begin();
    i2c3.begin();
    i2c4.begin();

    btSerial.begin(BT_BAUD);
    resetLine();
    btSerial.print(F("READY\r\n"));
}

void loop() {
    pumpSerial();
}
