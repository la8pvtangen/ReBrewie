#include "Pressure.h"

// Retain the original bus speed and timeout. A completed transaction is
// required before the caller can see either output measurement.
static bool waitTWI(uint8_t expected) {
    const uint32_t started = millis();
    while (!(TWCR & (1<<TWINT))) {
        if (uint32_t(millis()-started) > 20) return false;
    }
    return (TWSR & 0xF8) == expected;
}

static bool startTWI(uint8_t expected) {
    TWCR = (1<<TWINT)|(1<<TWSTA)|(1<<TWEN);
    return waitTWI(expected);
}

static bool writeTWI(uint8_t data, uint8_t expected) {
    TWDR = data;
    TWCR = (1<<TWINT)|(1<<TWEN);
    return waitTWI(expected);
}

static bool readTWI(uint8_t &data, bool ack) {
    TWCR = (1<<TWINT)|(1<<TWEN)|(ack ? (1<<TWEA) : 0);
    if (!waitTWI(ack ? 0x50 : 0x58)) return false;
    data = TWDR;
    return true;
}

static bool stopTWI() {
    TWCR = (1<<TWINT)|(1<<TWSTO)|(1<<TWEN);
    const uint32_t started = millis();
    while (TWCR & (1<<TWSTO)) {
        if (uint32_t(millis()-started) > 20) {
            TWCR = 0;
            TWCR = (1<<TWEN);
            return false;
        }
    }
    return true;
}

void TWIInit(void) {
    TWCR = 0;
    delay(10);
    TWSR = 0x00;
    TWBR = 72;
    TWCR = (1<<TWEN);
}

uint8_t PressureReadAll(int16_t *pressure, uint16_t *temperature, uint8_t address) {
    uint8_t hi=0, lo=0, th=0, tl=0;
    uint8_t error=0;
    if (!startTWI(0x08)) error=1;
    else if (!writeTWI(address << 1,0x18)) error=2;
    else if (!writeTWI(0,0x28)) error=3;
    else if (!startTWI(0x10)) error=4;
    else if (!writeTWI((address << 1)|1,0x40)) error=5;
    else if (!readTWI(hi,true)) error=6;
    else if (!readTWI(lo,true)) error=7;
    else if (!readTWI(th,true)) error=9;
    else if (!readTWI(tl,false)) error=10;
    if (!stopTWI() && !error) error=11;
    if (error) return error;
    *pressure = int16_t((uint16_t(hi)<<8)|lo);
    *temperature = (uint16_t(th)<<8)|tl;
    return 0;
}

uint8_t ScanTWI() {
    for (uint8_t address=0; address<128; ++address) {
        const bool ok=startTWI(0x08) && writeTWI(address<<1,0x18);
        const bool stopped=stopTWI();
        if (ok && stopped) return address;
    }
    return 255;
}
