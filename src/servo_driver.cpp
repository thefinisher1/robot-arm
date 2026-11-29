/**
 * @file servo_driver.cpp
 * @brief Implementation of PCA9685 driver communication, pulse-to-tick math,
 *        OE hardware enable control, I2C bus recovery, auto-detection,
 *        and register readback verification.
 */

#include "servo_driver.h"
#include "home_pose.h"
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// Dynamic driver instance pointer
static Adafruit_PWMServoDriver* s_pPwmDriver = nullptr;
static uint8_t s_activeI2CAddress = PCA9685_I2C_ADDR;
static int s_activeSdaPin = I2C_SDA_PIN;
static int s_activeSclPin = I2C_SCL_PIN;

void servoSetHardwareEnable(bool enable) {
    // PCA9685 OE is active LOW:
    // Writing LOW  -> Turns ON internal MOSFET gates (servos receive PWM pulses)
    // Writing HIGH -> Floats all outputs to high impedance (servos de-energized)
    digitalWrite(SERVO_OE_PIN, enable ? LOW : HIGH);
    Serial.printf("[SERVO] Hardware Output Enable set to: %s (GPIO%d = %s)\n",
                  enable ? "ENABLED" : "DISABLED",
                  SERVO_OE_PIN,
                  enable ? "LOW" : "HIGH");
}

/**
 * @brief Performs standard I2C bus recovery by toggling SCL if SDA is held LOW by a slave.
 */
static void recoverI2CBus(int sdaPin, int sclPin) {
    pinMode(sdaPin, INPUT_PULLUP);
    pinMode(sclPin, INPUT_PULLUP);
    delayMicroseconds(10);

    // If SDA is held low by a peripheral interrupted mid-byte:
    if (digitalRead(sdaPin) == LOW) {
        Serial.println("[I2C] Bus stuck! SDA is held LOW. Pulsing SCL to clear slave...");
        pinMode(sclPin, OUTPUT);
        for (int i = 0; i < 16; ++i) {
            digitalWrite(sclPin, LOW);
            delayMicroseconds(5);
            digitalWrite(sclPin, HIGH);
            delayMicroseconds(5);
            if (digitalRead(sdaPin) == HIGH) {
                break;
            }
        }
        // Send STOP condition
        pinMode(sdaPin, OUTPUT);
        digitalWrite(sdaPin, LOW);
        delayMicroseconds(5);
        digitalWrite(sclPin, HIGH);
        delayMicroseconds(5);
        digitalWrite(sdaPin, HIGH);
        delayMicroseconds(5);
    }
}

/**
 * @brief Probes the I2C bus on the given SDA and SCL pins for PCA9685.
 * @return Detected address or 0 if none.
 */
static uint8_t probeBusForPCA9685(int sdaPin, int sclPin) {
    Wire.end();
    recoverI2CBus(sdaPin, sclPin);

    if (!Wire.begin(sdaPin, sclPin, I2C_FREQ_HZ)) {
        return 0;
    }
    Wire.setTimeOut(40);

    uint8_t foundAddr = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            Serial.printf("[I2C] (SDA:%d, SCL:%d) -> Device responded at 0x%02X\n", sdaPin, sclPin, addr);
            if (addr == PCA9685_I2C_ADDR) {
                foundAddr = addr;
            } else if (foundAddr == 0 && (addr >= 0x40 && addr <= 0x7F)) {
                foundAddr = addr;
            }
        }
    }
    return foundAddr;
}

bool servoDriverInit() {
    Serial.println("[SERVO] Initializing I2C bus and PCA9685 driver...");

    // Configure OE pin and pull it LOW immediately to ensure output driver is uninhibited
    pinMode(SERVO_OE_PIN, OUTPUT);
    digitalWrite(SERVO_OE_PIN, LOW);

    // Step 1: Probe default pin configuration (GPIO 21 SDA, GPIO 22 SCL)
    s_activeSdaPin = I2C_SDA_PIN;
    s_activeSclPin = I2C_SCL_PIN;
    uint8_t detectedAddr = probeBusForPCA9685(s_activeSdaPin, s_activeSclPin);

    // Step 2: If nothing found, test swapped configuration (GPIO 22 SDA, GPIO 21 SCL)
    if (detectedAddr == 0) {
        Serial.println("[I2C] Nothing on default pins. Testing if SDA and SCL are swapped...");
        uint8_t swappedAddr = probeBusForPCA9685(I2C_SCL_PIN, I2C_SDA_PIN);
        if (swappedAddr != 0) {
            s_activeSdaPin = I2C_SCL_PIN; // 22
            s_activeSclPin = I2C_SDA_PIN; // 21
            detectedAddr = swappedAddr;
            Serial.printf("[I2C] NOTICE: Wires were swapped! Automatically using SDA: GPIO%d, SCL: GPIO%d!\n",
                          s_activeSdaPin, s_activeSclPin);
        }
    }

    if (detectedAddr == 0) {
        Serial.println("[I2C] ERROR: PCA9685 not responding on I2C bus!");
        Serial.println("[I2C] ================= HARDWARE CHECKLIST =================");
        Serial.println("  1. PCA9685 'VCC' (pin header) -> ESP32 3.3V (or 5V). Logic power must be on!");
        Serial.println("  2. PCA9685 'GND' (pin header) -> ESP32 GND (Common reference ground).");
        Serial.println("  3. PCA9685 'SDA' -> ESP32 GPIO 21.");
        Serial.println("  4. PCA9685 'SCL' -> ESP32 GPIO 22.");
        Serial.println("  5. PCA9685 'V+' (GREEN SCREW TERMINAL) -> External 5V-6V Power Supply (min 3A)!");
        Serial.println("     * Servos CANNOT turn on without external power on the screw terminal! *");
        Serial.println("  6. If OE pin on PCA9685 is wired to ESP32 GPIO 5, ensure it's firmly plugged.");
        Serial.println("     * If in doubt, wire PCA9685 OE directly to GND to force it permanently ON. *");
        Serial.println("============================================================");
        return false;
    }

    s_activeI2CAddress = detectedAddr;

    // Instantiate and initialize Adafruit PWM driver on the active address and pins
    if (s_pPwmDriver != nullptr) {
        delete s_pPwmDriver;
    }
    s_pPwmDriver = new Adafruit_PWMServoDriver(s_activeI2CAddress, Wire);

    if (!s_pPwmDriver->begin()) {
        Serial.printf("[SERVO] ERROR: s_pPwmDriver->begin() failed at address 0x%02X!\n", s_activeI2CAddress);
        return false;
    }

    // Configure PCA9685 registers for servos:
    s_pPwmDriver->setOscillatorFrequency(PCA9685_OSC_HZ);
    s_pPwmDriver->setPWMFreq(PCA9685_PWM_FREQ);

    // CRITICAL: Wake up oscillator and set Totem-Pole (push-pull) active output mode!
    // Open-drain outputs cannot source current to drive servo signal lines without pull-ups.
    s_pPwmDriver->wakeup();
    s_pPwmDriver->setOutputMode(true); // true = Totem-Pole active driver!

    Wire.setClock(I2C_FREQ_HZ);
    delay(15);

    // Readback verification on Channel 0: write 375 ticks and read back register
    s_pPwmDriver->setPWM(0, 0, 375);
    delay(5);
    uint16_t readbackVal = s_pPwmDriver->getPWM(0, true);
    bool readbackOk = (readbackVal == 375);

    Serial.println("==================================================");
    Serial.printf("[SERVO] SUCCESS: PCA9685 active at 0x%02X (SDA:%d, SCL:%d)\n",
                  s_activeI2CAddress, s_activeSdaPin, s_activeSclPin);
    Serial.printf("[SERVO] Register verification: Wrote 375 ticks, read back %u ticks -> %s\n",
                  readbackVal, readbackOk ? "PASSED (I2C 100% OK!)" : "FAILED");
    Serial.println("[SERVO] Hardware Output Enable: Active LOW (Outputs enabled)");
    Serial.println("==================================================");

    return true;
}

uint16_t servoAngleToTicks(const JointConfig& config, float angleDeg) {
    // 1. Clamp angle strictly within configured mechanical safety boundaries
    float clampedAngle = constrain(angleDeg, config.minAngle, config.maxAngle);

    // 2. Handle inversion if servo horn is mounted mirrored/reversed
    float effectiveAngle = config.invert
        ? (config.maxAngle - (clampedAngle - config.minAngle))
        : clampedAngle;

    // 3. Map mechanical angle to PCA9685 PWM pulse tick count [150, 600]
    float angleRange = config.maxAngle - config.minAngle;
    if (angleRange < 0.001f) {
        return config.minPulseTicks;
    }
    float angleRatio = (effectiveAngle - config.minAngle) / angleRange;
    int pulse = static_cast<int>(roundf(config.minPulseTicks + angleRatio * (config.maxPulseTicks - config.minPulseTicks)));

    // 4. Clamp ticks to 12-bit PCA9685 range [0, 4095]
    return static_cast<uint16_t>(constrain(pulse, 0, 4095));
}

void servoWriteAngle(uint8_t jointIndex, float angleDeg) {
    if (s_pPwmDriver == nullptr) {
        return;
    }

    if (jointIndex >= NUM_JOINTS) {
        Serial.printf("[SERVO] ERROR: Joint index %d exceeds NUM_JOINTS (%d)\n",
                      jointIndex, NUM_JOINTS);
        return;
    }

    const JointConfig& cfg = JOINT_CONFIGS[jointIndex];
    uint16_t ticks = servoAngleToTicks(cfg, angleDeg);

    // PCA9685 setPWM(channel, on_tick, off_tick):
    // Turn pulse ON at tick 0 and OFF at target tick count.
    s_pPwmDriver->setPWM(cfg.channel, 0, ticks);
}

void servoWriteAllHome() {
    Serial.println("[SERVO] Writing all joints to active HOME angles...");
    for (size_t i = 0; i < NUM_JOINTS; ++i) {
        servoWriteAngle(i, homePoseGetAngle(i));
    }
}
