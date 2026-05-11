#include <Arduino.h>
#include <SoftwareSerial.h>
#include <SoftwareWire.h>

// ---------- pins ----------
static constexpr uint8_t  PIN_BT_RX  = A1;
static constexpr uint8_t  PIN_BT_TX  = A0;
static constexpr uint32_t BT_BAUD    = 9600;

static constexpr uint8_t PIN_SDA1 = 3, PIN_SCL1 = 4;   // M1 -> fore
static constexpr uint8_t PIN_SDA2 = 1, PIN_SCL2 = 2;   // M2 -> middle
static constexpr uint8_t PIN_SDA3 = 5, PIN_SCL3 = 6;   // M3 -> ring
static constexpr uint8_t PIN_SDA4 = 7, PIN_SCL4 = 8;   // M4 -> little

static constexpr uint8_t PIN_BUTTON = 9;               // PB1, DIP-15, INPUT_PULLUP, active LOW

// ---------- AS5600 ----------
static constexpr uint8_t AS5600_ADDR        = 0x36;
static constexpr uint8_t AS5600_REG_STATUS  = 0x0B;    // bit3 MH, bit4 ML, bit5 MD
static constexpr uint8_t AS5600_REG_ANGLE_H = 0x0E;    // raw 12-bit

// ---------- timing ----------
static constexpr uint16_t STREAM_PERIOD_MS = 33;       // ~30 Hz
static constexpr uint8_t  DEBOUNCE_MS      = 25;
static constexpr int16_t  WRAP_THRESHOLD   = 2048;

static constexpr uint8_t  LINE_BUF_SIZE = 16;

SoftwareSerial btSerial(PIN_BT_RX, PIN_BT_TX);
SoftwareWire   i2c1(PIN_SDA1, PIN_SCL1);
SoftwareWire   i2c2(PIN_SDA2, PIN_SCL2);
SoftwareWire   i2c3(PIN_SDA3, PIN_SCL3);
SoftwareWire   i2c4(PIN_SDA4, PIN_SCL4);

struct Sensor {
    SoftwareWire *bus;
    int32_t  turns;
    uint16_t lastRaw;
    bool     hasLastRaw;
    int32_t  openAbs;
    int32_t  closedAbs;
    enum { UNCAL, OPEN_CAPTURED, ACTIVE } cal;
    char     status;
};

static Sensor sensors[4];

static char    lineBuf[LINE_BUF_SIZE];
static uint8_t lineLen     = 0;
static bool    overflowed  = false;

static uint32_t lastTxMs       = 0;
static uint32_t lastBtnEdgeMs  = 0;
static bool     lastBtnLevel   = true;

static bool as5600_readRegs(SoftwareWire &bus, uint8_t reg, uint8_t *buf, uint8_t n) {
    bus.beginTransmission(AS5600_ADDR);
    bus.write(reg);
    if (bus.endTransmission() != 0) return false;
    if (bus.requestFrom((uint8_t)AS5600_ADDR, n) != n) return false;
    for (uint8_t i = 0; i < n; i++) buf[i] = (uint8_t)bus.read();
    return true;
}

static char statusFromMagBits(uint8_t st) {
    bool md = (st & (1 << 5)) != 0;
    bool ml = (st & (1 << 4)) != 0;
    bool mh = (st & (1 << 3)) != 0;
    if (!md) return 'N';
    if (mh)  return 'H';
    if (ml)  return 'W';
    return 'O';
}

static void readSensor(Sensor &s) {
    uint8_t st;
    if (!as5600_readRegs(*s.bus, AS5600_REG_STATUS, &st, 1)) {
        s.status     = 'I';
        s.hasLastRaw = false;
        return;
    }
    char mag = statusFromMagBits(st);
    if (mag != 'O') {
        s.status     = mag;
        s.hasLastRaw = false;
        return;
    }

    uint8_t b[2];
    if (!as5600_readRegs(*s.bus, AS5600_REG_ANGLE_H, b, 2)) {
        s.status     = 'I';
        s.hasLastRaw = false;
        return;
    }
    uint16_t raw = ((uint16_t)(b[0] & 0x0F) << 8) | b[1];

    if (!s.hasLastRaw) {
        s.lastRaw    = raw;
        s.hasLastRaw = true;
    } else {
        int16_t delta = (int16_t)raw - (int16_t)s.lastRaw;
        if (delta >  WRAP_THRESHOLD) s.turns--;
        if (delta < -WRAP_THRESHOLD) s.turns++;
        s.lastRaw = raw;
    }

    s.status = (s.cal == Sensor::ACTIVE) ? 'O' : 'U';
}

static int32_t absAngle(const Sensor &s) {
    return s.turns * 4096L + (int32_t)s.lastRaw;
}

static uint16_t computeCurl(const Sensor &s) {
    if (s.cal != Sensor::ACTIVE) return 0;
    int32_t span = s.closedAbs - s.openAbs;
    if (span == 0) return 0;
    int32_t num  = (absAngle(s) - s.openAbs) * 1000L;
    int32_t curl = num / span;
    if (curl < 0)    curl = 0;
    if (curl > 1000) curl = 1000;
    return (uint16_t)curl;
}

static void advanceCalibration() {
    for (uint8_t i = 0; i < 4; i++) {
        Sensor &s = sensors[i];
        if (!s.hasLastRaw) continue;
        int32_t abs = absAngle(s);
        switch (s.cal) {
            case Sensor::UNCAL:
                s.openAbs = abs;
                s.cal     = Sensor::OPEN_CAPTURED;
                break;
            case Sensor::OPEN_CAPTURED:
                if (abs == s.openAbs) break;
                s.closedAbs = abs;
                s.cal       = Sensor::ACTIVE;
                break;
            case Sensor::ACTIVE:
                s.openAbs = abs;
                s.cal     = Sensor::OPEN_CAPTURED;
                break;
        }
    }
}

static char calPhaseChar() {
    bool anyHealthy   = false;
    bool allActive    = true;
    bool anyActive    = false;
    bool allUncal     = true;
    for (uint8_t i = 0; i < 4; i++) {
        const Sensor &s = sensors[i];
        bool healthy = (s.status == 'O' || s.status == 'U');
        if (healthy) anyHealthy = true;
        if (s.cal == Sensor::ACTIVE) anyActive = true;
        else                          allActive = false;
        if (s.cal != Sensor::UNCAL)   allUncal  = false;
    }
    if (anyHealthy && allActive) return 'A';
    if (allUncal)                return 'U';
    if (anyActive)               return 'M';
    return 'O';
}

static void emitFrame() {
    btSerial.print(F("A,"));
    for (uint8_t i = 0; i < 4; i++) {
        btSerial.print(computeCurl(sensors[i]));
        btSerial.print(',');
    }
    for (uint8_t i = 0; i < 4; i++) btSerial.print(sensors[i].status);
    btSerial.print(',');
    btSerial.print(calPhaseChar());
    btSerial.print(F("\r\n"));
}

static void pollButton() {
    bool level = digitalRead(PIN_BUTTON);
    uint32_t now = millis();
    if (level == lastBtnLevel) return;
    if (now - lastBtnEdgeMs < DEBOUNCE_MS) return;
    lastBtnEdgeMs = now;
    if (lastBtnLevel == true && level == false) {
        advanceCalibration();
    }
    lastBtnLevel = level;
}

static void resetLine() {
    lineLen = 0;
    lineBuf[0] = '\0';
    overflowed = false;
}

static void handleLine(const char *line) {
    if (strcmp(line, "ZERO") == 0) {
        advanceCalibration();
    } else if (strcmp(line, "PING") == 0) {
        btSerial.print(F("PONG\r\n"));
    }
}

static void pumpSerial() {
    while (btSerial.available() > 0) {
        char c = (char)btSerial.read();
        if (c == '\r' || c == '\n') {
            if (!overflowed && lineLen > 0) {
                lineBuf[lineLen] = '\0';
                handleLine(lineBuf);
            }
            resetLine();
            continue;
        }
        if (overflowed) continue;
        if (lineLen >= LINE_BUF_SIZE - 1) { overflowed = true; continue; }
        lineBuf[lineLen++] = c;
    }
}

void setup() {
    pinMode(PIN_BUTTON, INPUT_PULLUP);

    sensors[0] = { &i2c1, 0, 0, false, 0, 0, Sensor::UNCAL, 'U' };
    sensors[1] = { &i2c2, 0, 0, false, 0, 0, Sensor::UNCAL, 'U' };
    sensors[2] = { &i2c3, 0, 0, false, 0, 0, Sensor::UNCAL, 'U' };
    sensors[3] = { &i2c4, 0, 0, false, 0, 0, Sensor::UNCAL, 'U' };

    i2c1.begin();
    i2c2.begin();
    i2c3.begin();
    i2c4.begin();

    btSerial.begin(BT_BAUD);
    resetLine();
    btSerial.print(F("READY\r\n"));
    lastBtnLevel = digitalRead(PIN_BUTTON);
}

void loop() {
    for (uint8_t i = 0; i < 4; i++) readSensor(sensors[i]);
    pollButton();
    pumpSerial();

    uint32_t now = millis();
    if (now - lastTxMs >= STREAM_PERIOD_MS) {
        lastTxMs = now;
        emitFrame();
    }
}
