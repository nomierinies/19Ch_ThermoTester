#include <Arduino.h>
#include <SPI.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ============================================================================
// 1. ALL SIGNIFICANT CONFIGURATION VALUES (CENTRALIZED)
// ============================================================================

// --- BLE Configuration ---
#define BLE_DEVICE_NAME        "Thermocouple_Telemetry"
#define SERVICE_UUID           "0000ffe0-0000-1000-8000-00805f9b34fb"
#define CHARACTERISTIC_UUID    "0000ffe1-0000-1000-8000-00805f9b34fb"
#define BLE_MTU_SIZE           247

// --- Hardware Pin Definitions ---
#define PIN_LTC_CS             5
#define PIN_SPI_SCK            18
#define PIN_SPI_MISO           19
#define PIN_SPI_MOSI           23
#define PIN_LTC_RESET          17

// --- LTC2983 Sensor & Sampling Settings ---
#define NUM_CHANNELS           12
#define SPI_SPEED_HZ           2000000     // 2 MHz SPI Clock
#define SAMPLE_INTERVAL_MS     50          // Target 20 Hz loop rate (50ms)
#define LTC_CONV_TIMEOUT_MS    100         // Conversion timeout guard

// --- LTC2983 Internal Registers ---
#define REG_COMMAND_STATUS     0x0000
#define REG_CH_ADDRESS_BASE    0x0200
#define REG_CONV_RESULT_BASE   0x0010
#define CMD_START_CONVERSION   0x80
#define SENSOR_TYPE_TYPE_K     0x01
#define SENSOR_TYPE_OFF_DIODE  0x1C        // Diode Cold Junction Sensor

// --- FreeRTOS Multithreading Configuration ---
#define CORE_BLE               0           // Core 0: Bluetooth Stack & Tx
#define CORE_SENSOR            1           // Core 1: SPI Hardware & Reads
#define STACK_SIZE_BLE         4096        // Stack allocation for BLE Task (Bytes)
#define STACK_SIZE_SENSOR      4096        // Stack allocation for Sensor Task (Bytes)
#define PRIO_BLE               2           // Priority: BLE Notification Task
#define PRIO_SENSOR            3           // Priority: High-precision Hardware SPI Task
#define QUEUE_DEPTH            10          // Maximum buffered telemetry packets

// ============================================================================
// 2. DATA STRUCTURES & FREERTOS HANDLES
// ============================================================================
struct TelemetryPacket {
    float temperatures[NUM_CHANNELS];
    uint32_t timestampMs;
};

QueueHandle_t xTelemetryQueue = NULL;
BLEServer* pServer = nullptr;
BLECharacteristic* pCharacteristic = nullptr;
volatile bool deviceConnected = false;

// ============================================================================
// 3. BLE CALLBACKS
// ============================================================================
class ServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) override {
        deviceConnected = true;
        Serial.println("[BLE] Client Connected!");
    }

    void onDisconnect(BLEServer* pServer) override {
        deviceConnected = false;
        Serial.println("[BLE] Client Disconnected. Restarting Advertising...");
        BLEDevice::startAdvertising();
    }
};

// ============================================================================
// 4. LTC2983 LOW-LEVEL SPI DRIVER (THREAD-SAFE TO CORE 1 ONLY)
// ============================================================================
void ltcWriteRegister(uint16_t address, uint32_t data, uint8_t byteCount) {
    digitalWrite(PIN_LTC_CS, LOW);
    SPI.beginTransaction(SPISettings(SPI_SPEED_HZ, MSBFIRST, SPI_MODE0));
    
    SPI.transfer(0x02); // Command: Write
    SPI.transfer((address >> 8) & 0xFF);
    SPI.transfer(address & 0xFF);

    for (int8_t i = byteCount - 1; i >= 0; i--) {
        SPI.transfer((data >> (i * 8)) & 0xFF);
    }

    SPI.endTransaction();
    digitalWrite(PIN_LTC_CS, HIGH);
}

uint32_t ltcReadRegister(uint16_t address, uint8_t byteCount) {
    digitalWrite(PIN_LTC_CS, LOW);
    SPI.beginTransaction(SPISettings(SPI_SPEED_HZ, MSBFIRST, SPI_MODE0));

    SPI.transfer(0x03); // Command: Read
    SPI.transfer((address >> 8) & 0xFF);
    SPI.transfer(address & 0xFF);

    uint32_t result = 0;
    for (uint8_t i = 0; i < byteCount; i++) {
        result = (result << 8) | SPI.transfer(0x00);
    }

    SPI.endTransaction();
    digitalWrite(PIN_LTC_CS, HIGH);
    return result;
}

void resetLTC2983() {
    digitalWrite(PIN_LTC_RESET, LOW);
    vTaskDelay(pdMS_TO_TICKS(10));
    digitalWrite(PIN_LTC_RESET, HIGH);
    vTaskDelay(pdMS_TO_TICKS(100));
}

bool isLTC2983Ready() {
    uint8_t status = ltcReadRegister(REG_COMMAND_STATUS, 1);
    return (status & 0x40) != 0; // Bit 6 high indicates ready
}

void setupLTC2983Channels() {
    // Channel 1: Cold Junction Diode Configuration
    uint32_t cjConfig = (uint32_t)SENSOR_TYPE_OFF_DIODE << 27 |
                        (uint32_t)0x1 << 26 |   // Single-ended
                        (uint32_t)0x0 << 24;    // 3-conversion cycle
    ltcWriteRegister(REG_CH_ADDRESS_BASE, cjConfig, 4);

    // Channels 2..13: Type-K Thermocouples
    for (uint8_t ch = 2; ch <= 13; ch++) {
        uint16_t chReg = REG_CH_ADDRESS_BASE + ((ch - 1) * 4);
        uint32_t tcConfig = (uint32_t)SENSOR_TYPE_TYPE_K << 27 | 
                            (uint32_t)1 << 22 |                   // Cold Junction = Ch 1
                            (uint32_t)0 << 21 |                   // Single-ended
                            (uint32_t)0 << 18;                    // OC Check 10uA
        
        ltcWriteRegister(chReg, tcConfig, 4);
    }
}

float parseLTCResult(uint32_t rawData) {
    if ((rawData & 0xFF000000) != 0x01000000) { // Valid data flag check
        return 0.0f; 
    }
    
    int32_t rawTemp = rawData & 0x00FFFFFF;
    if (rawTemp & 0x00800000) { // Sign bit extension for negative temperatures
        rawTemp |= 0xFF000000;
    }

    return (float)rawTemp / 1024.0f; // 2^10 = 1024 LSB per °C
}

// ============================================================================
// 5. TASK 1: SENSOR READ TASK (PINNED TO CORE 1)
// ============================================================================
void vTaskSensorRead(void *pvParameters) {
    // Initialize SPI Hardware exclusively on Core 1
    pinMode(PIN_LTC_CS, OUTPUT);
    pinMode(PIN_LTC_RESET, OUTPUT);
    digitalWrite(PIN_LTC_CS, HIGH);

    SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_LTC_CS);
    
    resetLTC2983();
    setupLTC2983Channels();
    Serial.println("[CORE 1] LTC2983 Initialized and Ready.");

    TickType_t xLastWakeTime = xTaskGetTickCount();
    TelemetryPacket packet;

    for (;;) {
        // Read 12 Channels
        for (uint8_t i = 0; i < NUM_CHANNELS; i++) {
            uint8_t channelNum = i + 2; // CH2 through CH13
            
            ltcWriteRegister(REG_COMMAND_STATUS, CMD_START_CONVERSION | channelNum, 1);

            // Non-blocking wait loop for conversion completion (prevents TWDT trigger)
            uint16_t timeoutCount = 0;
            while (!isLTC2983Ready() && timeoutCount < LTC_CONV_TIMEOUT_MS) {
                vTaskDelay(pdMS_TO_TICKS(1)); // Yield 1ms to FreeRTOS scheduler
                timeoutCount++;
            }

            uint16_t resultReg = REG_CONV_RESULT_BASE + ((channelNum - 1) * 4);
            uint32_t rawData = ltcReadRegister(resultReg, 4);
            packet.temperatures[i] = parseLTCResult(rawData);
        }

        packet.timestampMs = millis();

        // Push packet to queue; drop oldest if queue fills up to prevent memory bloat
        if (xQueueSend(xTelemetryQueue, &packet, 0) != pdPASS) {
            TelemetryPacket dummy;
            xQueueReceive(xTelemetryQueue, &dummy, 0); // Drop old
            xQueueSend(xTelemetryQueue, &packet, 0);     // Push new
        }

        // Maintain strict periodic execution timing (20 Hz target)
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(SAMPLE_INTERVAL_MS));
    }
}

// ============================================================================
// 6. TASK 2: BLUETOOTH BLE TELEMETRY TASK (PINNED TO CORE 0)
// ============================================================================
void vTaskBLE(void *pvParameters) {
    // Initialize Bluetooth Stack on Core 0
    BLEDevice::init(BLE_DEVICE_NAME);
    BLEDevice::setMTU(BLE_MTU_SIZE);

    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new ServerCallbacks());

    BLEService* pService = pServer->createService(SERVICE_UUID);
    pCharacteristic = pService->createCharacteristic(
        CHARACTERISTIC_UUID,
        BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
    );
    pCharacteristic->addDescriptor(new BLE2902());

    pService->start();
    BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    BLEDevice::startAdvertising();

    Serial.println("[CORE 0] BLE Stack Initialized and Advertising.");

    TelemetryPacket packet;
    char csvBuffer[160]; // Pre-allocated stack memory (Zero GC overhead)

    for (;;) {
        // Wait indefinitely for telemetry packets from Core 1
        if (xQueueReceive(xTelemetryQueue, &packet, portMAX_DELAY) == pdTRUE) {
            
            // 1. Format CSV string safely without dynamic String allocations
            int offset = 0;
            for (uint8_t i = 0; i < NUM_CHANNELS; i++) {
                offset += snprintf(csvBuffer + offset, sizeof(csvBuffer) - offset,
                                   (i == NUM_CHANNELS - 1) ? "%.1f\n" : "%.1f,", 
                                   packet.temperatures[i]);
            }

            // 2. Output to Serial
            Serial.print(csvBuffer);

            // 3. Transmit via Bluetooth if client is connected
            if (deviceConnected && pCharacteristic) {
                pCharacteristic->setValue((uint8_t*)csvBuffer, strlen(csvBuffer));
                pCharacteristic->notify();
            }
        }
    }
}

// ============================================================================
// 7. ARDUINO SETUP & MAIN LOOP
// ============================================================================
void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 2000); // Short wait for serial port initialization

    Serial.println("\n=== ESP32 Dual-Core Telemetry System Starting ===");

    // Create FreeRTOS Queue
    xTelemetryQueue = xQueueCreate(QUEUE_DEPTH, sizeof(TelemetryPacket));
    if (xTelemetryQueue == NULL) {
        Serial.println("[FATAL] Failed to create FreeRTOS Queue!");
        while (1);
    }

    // Spawn Task 1: Sensor Hardware Read -> Core 1
    xTaskCreatePinnedToCore(
        vTaskSensorRead,     // Task Function
        "SensorReadTask",    // Name
        STACK_SIZE_SENSOR,   // Stack Size
        NULL,                // Parameters
        PRIO_SENSOR,         // Priority
        NULL,                // Task Handle
        CORE_SENSOR          // Core ID (1)
    );

    // Spawn Task 2: BLE Transmission -> Core 0
    xTaskCreatePinnedToCore(
        vTaskBLE,            // Task Function
        "BLETask",           // Name
        STACK_SIZE_BLE,      // Stack Size
        NULL,                // Parameters
        PRIO_BLE,            // Priority
        NULL,                // Task Handle
        CORE_BLE             // Core ID (0)
    );
}

void loop() {
    // Delete the default Arduino loop task to free up CPU memory resources
    vTaskDelete(NULL);
}