#include <WiFi.h>
#include <esp_now.h>
#include <TinyGPSPlus.h>

// Pin definitions (adjust to match hardware)
#define GPS_RX_PIN 16
#define GPS_TX_PIN 17
#define BUZZER_PIN 27
#define BATTERY_ADC_PIN 35

// How often to send updates (milliseconds)
constexpr unsigned long kSendIntervalMs = 1000;

constexpr uint8_t kEspNowChannel = 1;

// Minimum satellites to treat GPS as locked
constexpr uint8_t kLockSatelliteThreshold = 3;

struct HelmPayload
{
    uint32_t uptime_ms;
    float latitude;
    float longitude;
    float speed_kmh;
    uint8_t satellites;
    uint16_t battery_mv;
    uint8_t status_flags; // bit0: GPS lock, bit1: low battery, others reserved
};

// Replace with the MAC address of the TAS node (flow meter ESP32)
uint8_t peerMacAddress[6] = {0x58, 0xBF, 0x25, 0x82, 0x19, 0xA4}; // broadcast placeholder

HardwareSerial gpsSerial(2);
TinyGPSPlus gps;

bool gpsWasLocked = false;
unsigned long lastSend = 0;
unsigned long lastBuzzerToggle = 0;
bool buzzerState = false;

void logMessage(const char *msg)
{
    Serial.println(msg);
}

void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status)
{
    char msg[60];
    snprintf(msg, sizeof(msg), "ESP-NOW send status: %s", status == ESP_NOW_SEND_SUCCESS ? "SUCCESS" : "FAIL");
    logMessage(msg);
}

uint16_t readBatteryMillivolts()
{
    // TODO: adjust divider and calibration constants to actual hardware
    constexpr float adcMax = 4095.0f;
    constexpr float vref = 3.3f;
    constexpr float dividerRatio = (100.0f + 100.0f) / 100.0f; // example 100k/100k
    int raw = analogRead(BATTERY_ADC_PIN);
    float voltage = (raw / adcMax) * vref * dividerRatio;
    return static_cast<uint16_t>(voltage * 1000.0f);
}

bool gpsLocked() { return gps.location.isValid() && gps.satellites.value() >= kLockSatelliteThreshold; }

void updateBuzzer(bool locked)
{
    if (locked)
    {
        gpsWasLocked = true;
        buzzerState = false;
        digitalWrite(BUZZER_PIN, LOW);
        return;
    }

    if (gpsWasLocked) // transitioned to unlocked
    {
        logMessage("GPS lock lost");
        gpsWasLocked = false;
    }

    unsigned long now = millis();
    if (now - lastBuzzerToggle >= 1000)
    {
        buzzerState = !buzzerState;
        digitalWrite(BUZZER_PIN, buzzerState ? HIGH : LOW);
        lastBuzzerToggle = now;
    }
}

void initGPS()
{
    logMessage("Initializing GPS module...");
    gpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    delay(1000);
    while (gpsSerial.available())
        gpsSerial.read();
    logMessage("GPS ready");
}

void initEspNow()
{
    // ========================================
    // MODIFIED: AP + STA mode for WiFi scanning
    // ========================================
    WiFi.mode(WIFI_AP_STA);
    
    // Create unique SSID from MAC address for easy scanning
    uint8_t mac[6];
    WiFi.macAddress(mac);
    char ssid[20];
    snprintf(ssid, sizeof(ssid), "HELM-%02X%02X", mac[4], mac[5]);
    
    // Start AP mode (no password for easy detection)
    WiFi.softAP(ssid, "", kEspNowChannel);
    
    char apMsg[50];
    snprintf(apMsg, sizeof(apMsg), "AP started: %s", ssid);
    logMessage(apMsg);
    
    WiFi.disconnect();
    // ========================================

    if (esp_now_init() != ESP_OK)
    {
        logMessage("Error initializing ESP-NOW");
        return;
    }

    esp_now_register_send_cb(onDataSent);

    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, peerMacAddress, 6);
    peerInfo.channel = kEspNowChannel;
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK)
    {
        logMessage("Failed to add ESP-NOW peer");
    }
}

void setup()
{
    Serial.begin(115200);
    delay(1000);
    logMessage("Helmet node booting...");

    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);

    pinMode(BATTERY_ADC_PIN, INPUT);

    initGPS();
    initEspNow();
}

void loop()
{
    while (gpsSerial.available())
    {
        gps.encode(gpsSerial.read());
    }

    bool locked = gpsLocked();
    updateBuzzer(locked);

    unsigned long now = millis();
    if (now - lastSend >= kSendIntervalMs)
    {
        lastSend = now;

        HelmPayload payload = {};
        payload.uptime_ms = now;

        if (gps.location.isValid())
        {
            payload.latitude = gps.location.lat();
            payload.longitude = gps.location.lng();
        }
        if (gps.speed.isValid())
        {
            payload.speed_kmh = gps.speed.kmph();
        }
        payload.satellites = gps.satellites.value();
        payload.battery_mv = readBatteryMillivolts();
        payload.status_flags = locked ? 0x01 : 0x00;

        esp_err_t result = esp_now_send(peerMacAddress, reinterpret_cast<const uint8_t *>(&payload), sizeof(payload));
        if (result != ESP_OK)
        {
            char msg[50];
            snprintf(msg, sizeof(msg), "ESP-NOW send error: %d", result);
            logMessage(msg);
        }
    }
}
