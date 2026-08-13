#include <Arduino.h>
#include <SPI.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ============================================================================
// HARDWARE & PIN DEFINITIONS
// ============================================================================
#define PIN_CS        5
#define PIN_SCK       18
#define PIN_MISO      19
#define PIN_MOSI      23
#define PIN_RESET     17

#define NUM_CHANNELS  12
#define SPI_FREQ      2000000 // 2 MHz SPI clock

// ============================================================================
// LTC2983 REGISTER MAP
// ============================================================================
#define REG_COMMAND_STATUS    0x0000
#define REG_CH_ADDRESS_BASE   0x0200
#define REG_CONV_RESULT_BASE  0x0010

// LTC2983 Commands
#define CMD_START_CONVERSION  0x80

// Sensor Types
#define SENSOR_TYPE_TYPE_K    0x01
#define SENSOR_TYPE_OFF_DIODE 0x1C // Off-chip Diode for CJC

// ============================================================================
// BLE UUID DEFINITIONS (Matches HM-10 standard expected by HTML interface)
// ============================================================================
#define SERVICE_UUID        "0000ffe0-0000-1000-8000-00805f9b34fb"
#define CHARACTERISTIC_UUID "0000ffe1-0000-1000-8000-00805f9b34fb"

BLEServer* pServer = nullptr;
BLECharacteristic* pCharacteristic = nullptr;
bool deviceConnected = false;

// Array holding converted thermocouple readings
float temperatures[NUM_CHANNELS] = {0.0f};

// ============================================================================
// BLE CALLBACKS
// ============================================================================
class TelemetryServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) override {
        deviceConnected = true;
        Serial.println("[BLE] Client Connected!");
    }

    void onDisconnect(BLEServer* pServer) override {
        deviceConnected = false;
        Serial.println("[BLE] Client Disconnected - Restarting Advertising");
        BLEDevice::startAdvertising();
    }
};

// ============================================================================
// LTC2983 SPI DRIVER FUNCTIONS
// ============================================================================
void ltcWriteRegister(uint16_t address, uint32_t data, uint8_t byteCount) {
    digitalWrite(PIN_CS, LOW);
    SPI.beginTransaction(SPISettings(SPI_FREQ, MSBFIRST, SPI_MODE0));
    
    // Command byte 0x02 = Write
    SPI.transfer(0x02);
    SPI.transfer((address >> 8) & 0xFF);
    SPI.transfer(address & 0xFF);

    for (int i = byteCount - 1; i >= 0; i--) {
        SPI.transfer((data >> (i * 8)) & 0xFF);
    }

    SPI.endTransaction();
    digitalWrite(PIN_CS, HIGH);
}

uint32_t ltcReadRegister(uint16_t address, uint8_t byteCount) {
    digitalWrite(PIN_CS, LOW);
    SPI.beginTransaction(SPISettings(SPI_FREQ, MSBFIRST, SPI_MODE0));

    // Command byte 0x03 = Read
    SPI.transfer(0x03);
    SPI.transfer((address >> 8) & 0xFF);
    SPI.transfer(address & 0xFF);

    uint32_t result = 0;
    for (int i = 0; i < byteCount; i++) {
        result = (result << 8) | SPI.transfer(0x00);
    }

    SPI.endTransaction();
    digitalWrite(PIN_CS, HIGH);
    return result;
}

void resetLTC2983() {
    digitalWrite(PIN_RESET, LOW);
    delay(10);
    digitalWrite(PIN_RESET, HIGH);
    delay(100);
}

bool isLTC2983Ready() {
    uint8_t status = ltcReadRegister(REG_COMMAND_STATUS, 1);
    return (status & 0x40) != 0; // Bit 6 high indicates start/status ready
}

// ============================================================================
// LTC2983 CHANNEL CONFIGURATION
// ============================================================================
void setupLTC2983Channels() {
    // 1. Configure Channel 1 as Cold Junction Compensation (Diode)
    // Assignment Data: Type=Diode | Single-Ended | Ideal Factor 1.004
    uint32_t cjConfig = (uint32_t)SENSOR_TYPE_OFF_DIODE << 27 |
                        (uint32_t)0x1 << 26 |   // Single-ended
                        (uint32_t)0x0 << 24;    // 3-conversion cycle
    ltcWriteRegister(REG_CH_ADDRESS_BASE, cjConfig, 4);

    // 2. Configure Channels 2 through 13 as Type-K Thermocouples
    // CJ Sensor = Channel 1 (0x01 in bits 25..22)
    for (uint8_t ch = 2; ch <= 13; ch++) {
        uint16_t chReg = REG_CH_ADDRESS_BASE + ((ch - 1) * 4);
        
        uint32_t tcConfig = (uint32_t)SENSOR_TYPE_TYPE_K << 27 | // Type K
                            (uint32_t)1 << 22 |                  // Cold Junction = Channel 1
                            (uint32_t)0 << 21 |                  // Single-ended
                            (uint32_t)0 << 18;                   // OC Check 10uA
        
        ltcWriteRegister(chReg, tcConfig, 4);
    }
}

// Convert LTC 32-bit output value into Temperature Float (°C)
float parseLTCResult(uint32_t rawData) {
    if ((rawData & 0xFF000000) != 0x01000000) { // Check valid bit flag
        return 0.0f; // Return 0.0 if sensor fault or invalid
    }
    
    // Extraction: 24-bit signed value with 10 fractional bits
    int32_t rawTemp = rawData & 0x00FFFFFF;
    if (rawTemp & 0x00800000) { // Sign extension for negative temperatures
        rawTemp |= 0xFF000000;
    }

    return (float)rawTemp / 1024.0f; // 2^10 = 1024 LSB per °C
}

// ============================================================================
// CONVERSION & READ LOOP
// ============================================================================
void readAllChannels() {
    for (uint8_t i = 0; i < NUM_CHANNELS; i++) {
        uint8_t channelNum = i + 2; // Thermocouples are on CH2..CH13
        
        // Initiate conversion for target channel
        ltcWriteRegister(REG_COMMAND_STATUS, CMD_START_CONVERSION | channelNum, 1);

        // Wait for conversion completion
        uint16_t timeout = 500;
        while (!isLTC2983Ready() && timeout > 0) {
            delayMicroseconds(500);
            timeout--;
        }

        // Read conversion result register
        uint16_t resultReg = REG_CONV_RESULT_BASE + ((channelNum - 1) * 4);
        uint32_t rawData = ltcReadRegister(resultReg, 4);
        
        temperatures[i] = parseLTCResult(rawData);
    }
}

// ============================================================================
// INITIALIZATION
// ============================================================================
void setup() {
    Serial.begin(115200);
    
    // Pin Configuration
    pinMode(PIN_CS, OUTPUT);
    pinMode(PIN_RESET, OUTPUT);
    digitalWrite(PIN_CS, HIGH);

    // SPI Setup
    SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);

    // LTC2983 Initialization
    resetLTC2983();
    setupLTC2983Channels();
    Serial.println("[LTC2983] Configured & Ready.");

    // BLE Setup
    BLEDevice::init("Thermocouple_Telemetry");
    BLEDevice::setMTU(247); // Expand BLE MTU for high-throughput string transmission

    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new TelemetryServerCallbacks());

    BLEService* pService = pServer->createService(SERVICE_UUID);
    
    pCharacteristic = pService->createCharacteristic(
        CHARACTERISTIC_UUID,
        BLECharacteristic::PROPERTY_READ |
        BLECharacteristic::PROPERTY_NOTIFY
    );
    pCharacteristic->addDescriptor(new BLE2902());

    pService->start();
    BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    BLEDevice::startAdvertising();

    Serial.println("[BLE] Advertising Started. Ready for HTML Connection.");
}

// ============================================================================
// MAIN EXECUTION LOOP
// ============================================================================
void loop() {
    // 1. Read hardware sensors
    readAllChannels();

    // 2. Format CSV telemetry string (e.g., "150.2,151.0,152.5,...,161.5\n")
    String telemetryPacket = "";
    for (int i = 0; i < NUM_CHANNELS; i++) {
        telemetryPacket += String(temperatures[i], 1);
        if (i < NUM_CHANNELS - 1) telemetryPacket += ",";
    }
    telemetryPacket += "\n";

    // 3. Output to Serial
    Serial.print(telemetryPacket);

    // 4. Send via Bluetooth BLE if client is connected
    if (deviceConnected && pCharacteristic) {
        pCharacteristic->setValue(telemetryPacket.c_str());
        pCharacteristic->notify();
    }

    // 5. Pace transmission loop (~20 Hz timing window)
    delay(50);
}
