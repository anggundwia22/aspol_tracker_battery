#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <Wire.h>
#include <RTClib.h>
#include <esp_now.h>
#include <Preferences.h>
#include <cstring>

// Pin Definitions
#define SERIAL_BUFFER_SIZE 100
#define PRESSURE_HISTORY_SIZE 10
#define FLOW_SENSOR_PIN 14

// Flow sensor variables
volatile unsigned long pulseCount = 0;
float flowRate = 0.0;
const float calibrationFactor = 4.5;

unsigned long lastLogTime = 0;

struct FlowHistory
{
    float readings[PRESSURE_HISTORY_SIZE];
    int index = 0;
    int count = 0;
};
FlowHistory flowHistory;

// Prevent duplicate logging
float lastLoggedFlowRate = -1.0;
float lastLoggedAverageFlow = -1.0;

// Global Objects
WebServer server(80);
RTC_DS3231 rtc;
Preferences preferences;

// Forward declarations
void handlePressure();
void handleTimeTemp();
void saveConfig();
void handleDownloadGPSLog();
void handleDeleteGPSLog();
void handleDownloadGPSTrack();
void handleDeleteGPSTrack();
void initEspNowReceiver();
void logGPSDataFlow(float flow);
void handleGetTasMAC();
void handleGetHelmMAC();
void handleSetHelmMAC();
void handleScanESP32();
void handleHelmetStatus();

// Optimized circular buffer for serial messages
struct LogMessage
{
    unsigned long timestamp;
    char message[80];
};

LogMessage serialBuffer[SERIAL_BUFFER_SIZE];
int serialBufferIndex = 0;
int totalMessages = 0;

// Configuration structure
struct Config
{
    char ssid[32] = "Aspol Tracker";
    char password[32] = "sulungresearch";
    int deviceName = 1;
    char currentSensor[10] = "YF401";
    float flowThreshold = 20.0;
    uint32_t trackLogInterval = 300;
};

void IRAM_ATTR pulseISR()
{
    pulseCount++;
}

Config currentConfig;
bool littleFSInitialized = false;
bool rtcInitialized = false;

constexpr uint8_t WIFI_CHANNEL = 1;
constexpr uint32_t HELM_DATA_TIMEOUT_MS = 5000;

// Default Helmet MAC - can be changed via web interface
uint8_t EXPECTED_HELM_MAC[6] = {0x40, 0x22, 0xD8, 0x5F, 0x26, 0x4C};

struct HelmPayload
{
    uint32_t uptime_ms;
    float latitude;
    float longitude;
    float speed_kmh;
    uint8_t satellites;
    uint16_t battery_mv; // Not used anymore, kept for compatibility
    uint8_t status_flags;
};

struct HelmStatus
{
    HelmPayload data;
    bool hasData = false;
    bool hasFix = false;
    uint32_t lastReceiveMs = 0;
    uint8_t mac[6] = {0};
};

struct HelmSnapshot
{
    HelmPayload data;
    bool hasData = false;
    bool hasFix = false;
    uint32_t ageMs = 0;
    uint8_t mac[6] = {0};
};

portMUX_TYPE helmDataMux = portMUX_INITIALIZER_UNLOCKED;
HelmStatus helmStatus;

// ESP32 MAC Vendor Prefixes (Espressif)
const char* ESP32_MAC_PREFIXES[] = {
    "24:0A:C4", "30:AE:A4", "40:22:D8", "58:BF:25",
    "7C:9E:BD", "A4:CF:12", "B4:E6:2D", "C4:4F:33",
    "C8:F0:9E", "D8:A0:1D", "E8:68:E7", "EC:62:60", 
    "F0:08:D1"
};
const int ESP32_MAC_PREFIX_COUNT = 13;

// Function to generate filenames based on device name
String getFlowLogFilename()
{
    return "/flow_log_" + String(currentConfig.deviceName) + ".csv";
}

String getTrackLogFilename()
{
    return "/gps_track_" + String(currentConfig.deviceName) + ".csv";
}

void loadConfig(); // Forward declaration

// Serial logging function
void serialPrintln(const char *message)
{
    Serial.println(message);

    serialBuffer[serialBufferIndex].timestamp = millis();
    strncpy(serialBuffer[serialBufferIndex].message, message, sizeof(serialBuffer[0].message) - 1);
    serialBuffer[serialBufferIndex].message[sizeof(serialBuffer[0].message) - 1] = '\0';

    serialBufferIndex = (serialBufferIndex + 1) % SERIAL_BUFFER_SIZE;
    if (totalMessages < SERIAL_BUFFER_SIZE)
        totalMessages++;
}

// Initialize RTC
void initRTC()
{
    Wire.begin();
    if (!rtc.begin())
    {
        serialPrintln("RTC not found");
        rtcInitialized = false;
    }
    else
    {
        rtcInitialized = true;
        if (rtc.lostPower())
        {
            serialPrintln("RTC lost power, setting time!");
            rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
        }
        serialPrintln("RTC initialized successfully");
    }
}

// Initialize LittleFS
void initLittleFS()
{
    if (!LittleFS.begin(true))
    {
        serialPrintln("LittleFS Mount Failed");
        littleFSInitialized = false;
        return;
    }

    littleFSInitialized = true;

    if (!LittleFS.exists("/config.txt"))
    {
        serialPrintln("Creating new config file");
        saveConfig();
    }

    loadConfig();
    serialPrintln("LittleFS initialized successfully");
}

void loadConfig()
{
    if (!LittleFS.exists("/config.txt"))
    {
        serialPrintln("No config file found, using defaults");
        return;
    }

    File configFile = LittleFS.open("/config.txt", "r");
    if (!configFile)
    {
        serialPrintln("Failed to open config file");
        return;
    }

    String ssid = configFile.readStringUntil('\n');
    String password = configFile.readStringUntil('\n');
    int deviceName = configFile.parseInt();
    configFile.readStringUntil('\n');
    String currentSensor = configFile.readStringUntil('\n');
    float flowThreshold = configFile.parseFloat();
    uint32_t trackLogInterval = configFile.parseInt();

    while (configFile.available())
        configFile.read();

    ssid.trim();
    password.trim();
    currentSensor.trim();

    ssid.toCharArray(currentConfig.ssid, sizeof(currentConfig.ssid));
    password.toCharArray(currentConfig.password, sizeof(currentConfig.password));
    if (deviceName > 0)
        currentConfig.deviceName = deviceName;
    currentSensor.toCharArray(currentConfig.currentSensor, sizeof(currentConfig.currentSensor));

    if (trackLogInterval == 0)
        currentConfig.trackLogInterval = 300;
    else
        currentConfig.trackLogInterval = trackLogInterval;

    if (flowThreshold > 0)
        currentConfig.flowThreshold = flowThreshold;

    configFile.close();
    serialPrintln("Configuration loaded from LittleFS");
}

void saveConfig()
{
    File configFile = LittleFS.open("/config.txt", "w");
    if (!configFile)
    {
        serialPrintln("Failed to open config file for writing");
        return;
    }

    configFile.println(currentConfig.ssid);
    configFile.println(currentConfig.password);
    configFile.println(currentConfig.deviceName);
    configFile.println(currentConfig.currentSensor);
    configFile.println(currentConfig.flowThreshold);
    configFile.println(currentConfig.trackLogInterval);

    configFile.close();
    serialPrintln("Configuration saved to LittleFS");
}

// Load Helmet MAC from Preferences
void loadHelmMAC()
{
    if (!preferences.begin("aspol-config", true))
    {
        // NVS partition not initialized, format it
        serialPrintln("Preferences NVS not initialized, formatting...");
        preferences.begin("aspol-config", false); // try read-write mode
        preferences.end();
        
        // Try again
        if (!preferences.begin("aspol-config", true))
        {
            serialPrintln("Using default Helmet MAC (Preferences failed)");
            return;
        }
    }
    
    if (preferences.isKey("helm_mac"))
    {
        preferences.getBytes("helm_mac", EXPECTED_HELM_MAC, 6);
        char msg[60];
        snprintf(msg, sizeof(msg), "Loaded Helmet MAC: %02X:%02X:%02X:%02X:%02X:%02X",
                 EXPECTED_HELM_MAC[0], EXPECTED_HELM_MAC[1], EXPECTED_HELM_MAC[2],
                 EXPECTED_HELM_MAC[3], EXPECTED_HELM_MAC[4], EXPECTED_HELM_MAC[5]);
        serialPrintln(msg);
    }
    else
    {
        serialPrintln("Using default Helmet MAC");
    }
    preferences.end();
}

// Save Helmet MAC to Preferences
void saveHelmMAC(const uint8_t *mac)
{
    preferences.begin("aspol-config", false);
    preferences.putBytes("helm_mac", mac, 6);
    preferences.end();
    
    char msg[60];
    snprintf(msg, sizeof(msg), "Saved Helmet MAC: %02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    serialPrintln(msg);
}

void setupWiFi()
{
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(currentConfig.ssid, currentConfig.password, WIFI_CHANNEL);
    IPAddress IP = WiFi.softAPIP();
    char ipMsg[50];
    snprintf(ipMsg, sizeof(ipMsg), "AP IP address: %d.%d.%d.%d", IP[0], IP[1], IP[2], IP[3]);
    serialPrintln(ipMsg);
    String mac = WiFi.softAPmacAddress();
    serialPrintln(("AP MAC address: " + mac).c_str());
    char channelMsg[40];
    snprintf(channelMsg, sizeof(channelMsg), "WiFi channel set to: %d", WIFI_CHANNEL);
    serialPrintln(channelMsg);
}

HelmSnapshot getHelmSnapshot()
{
    HelmSnapshot snapshot;
    uint32_t now = millis();
    portENTER_CRITICAL(&helmDataMux);
    if (helmStatus.hasData)
    {
        snapshot.data = helmStatus.data;
        snapshot.hasData = true;
        snapshot.hasFix = helmStatus.hasFix;
        snapshot.ageMs = now - helmStatus.lastReceiveMs;
        memcpy(snapshot.mac, helmStatus.mac, sizeof(snapshot.mac));
    }
    portEXIT_CRITICAL(&helmDataMux);
    return snapshot;
}

bool isHelmDataFresh(const HelmSnapshot &snapshot)
{
    return snapshot.hasData && snapshot.ageMs <= HELM_DATA_TIMEOUT_MS;
}

String formatMac(const uint8_t *mac)
{
    char buffer[18];
    snprintf(buffer, sizeof(buffer), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return String(buffer);
}

void onHelmData(const uint8_t *mac, const uint8_t *incomingData, int len)
{
    if (len != sizeof(HelmPayload))
        return;

    if (memcmp(mac, EXPECTED_HELM_MAC, 6) != 0)
    {
        String warn = "Ignored ESP-NOW packet from unknown MAC: " + formatMac(mac);
        serialPrintln(warn.c_str());
        return;
    }

    HelmPayload payload;
    memcpy(&payload, incomingData, sizeof(payload));

    bool hasFix = (payload.status_flags & 0x01) != 0;

    bool firstMessage = false;
    bool gpsStatusChanged = false;
    bool previousHasFix = false;

    portENTER_CRITICAL(&helmDataMux);
    if (!helmStatus.hasData)
    {
        firstMessage = true;
    }
    else
    {
        previousHasFix = helmStatus.hasFix;
        gpsStatusChanged = (previousHasFix != hasFix);
    }
    
    helmStatus.data = payload;
    helmStatus.hasData = true;
    helmStatus.hasFix = hasFix;
    helmStatus.lastReceiveMs = millis();
    memcpy(helmStatus.mac, mac, sizeof(helmStatus.mac));
    portEXIT_CRITICAL(&helmDataMux);

    // Log first message
    if (firstMessage)
    {
        String msg = "Helmet connection established (" + formatMac(mac) + ")";
        serialPrintln(msg.c_str());
    }
    
    // Log GPS status changes
    if (gpsStatusChanged)
    {
        if (hasFix)
        {
            serialPrintln("GPS lock acquired");
        }
        else
        {
            serialPrintln("GPS lock lost");
        }
    }
}

void initEspNowReceiver()
{
    if (esp_now_init() != ESP_OK)
    {
        serialPrintln("Error initializing ESP-NOW");
        return;
    }
    esp_now_register_recv_cb(onHelmData);
    serialPrintln("ESP-NOW receiver ready");
}

void logGPSTrackData()
{
    if (!littleFSInitialized)
        return;

    HelmSnapshot snapshot = getHelmSnapshot();
    if (!isHelmDataFresh(snapshot) || !snapshot.hasFix)
        return;

    if (!rtcInitialized)
        return;

    DateTime now = rtc.now();
    String trackFilename = getTrackLogFilename();
    bool newFile = !LittleFS.exists(trackFilename);
    File file = LittleFS.open(trackFilename, "a");
    if (file)
    {
        if (newFile)
        {
            file.println("Date,Time,Latitude,Longitude,Satellites");
        }
        file.printf("%02d/%02d/%04d,%02d:%02d:%02d,%.6f,%.6f,%d\n",
                    now.day(), now.month(), now.year(),
                    now.hour(), now.minute(), now.second(),
                    snapshot.data.latitude, snapshot.data.longitude,
                    snapshot.data.satellites);
        file.close();
    }
}

// Web handlers
void handleSerial()
{
    String logs;
    logs.reserve(SERIAL_BUFFER_SIZE * 100);

    int start = (serialBufferIndex - totalMessages + SERIAL_BUFFER_SIZE) % SERIAL_BUFFER_SIZE;
    for (int i = 0; i < totalMessages; i++)
    {
        int index = (start + i) % SERIAL_BUFFER_SIZE;
        logs += String(serialBuffer[index].timestamp);
        logs += ": ";
        logs += serialBuffer[index].message;
        logs += "\n";
    }

    server.send(200, "text/plain", logs);
}

String getFileList()
{
    if (!littleFSInitialized)
        return "<p>LittleFS not available</p>";

    String html;
    html.reserve(1024);
    html = "<h2>LittleFS Files</h2><table>";
    html += "<tr><th>File Name</th><th>Size</th><th>Actions</th></tr>";

    File root = LittleFS.open("/");
    File file = root.openNextFile();
    while (file)
    {
        String fileName = String(file.name());
        html += "<tr><td>" + fileName + "</td>";
        html += "<td>" + String(file.size()) + " bytes</td>";
        html += "<td>";
        html += "<a href='/download?file=" + fileName + "'>Download</a> | ";
        html += "<a href='/delete?file=" + fileName + "' onclick='return confirm(\"Delete " + fileName + "?\")'>Delete</a>";
        html += "</td></tr>";
        file.close();
        file = root.openNextFile();
    }

    html += "</table>";
    return html;
}

void handleDownload()
{
    String fileName = server.arg("file");
    if (!LittleFS.exists("/" + fileName))
    {
        server.send(404, "text/plain", "File not found");
        return;
    }

    File file = LittleFS.open("/" + fileName, "r");
    if (!file)
    {
        server.send(500, "text/plain", "Failed to open file");
        return;
    }

    server.sendHeader("Content-Type", "application/octet-stream");
    server.sendHeader("Content-Disposition", "attachment; filename=" + fileName);
    server.sendHeader("Connection", "close");

    uint8_t buf[1024];
    size_t bytesRead;
    while ((bytesRead = file.read(buf, sizeof(buf))) > 0)
    {
        server.sendContent((char *)buf, bytesRead);
    }

    file.close();
}

void handleDelete()
{
    String fileName = server.arg("file");
    if (LittleFS.remove("/" + fileName))
    {
        server.sendHeader("Location", "/");
        server.send(303);
    }
    else
    {
        server.send(500, "text/plain", "Failed to delete file");
    }
}

void handleConfig()
{
    if (server.method() == HTTP_POST)
    {
        server.arg("sensorType").toCharArray(currentConfig.currentSensor, sizeof(currentConfig.currentSensor));
        currentConfig.flowThreshold = server.arg("flowThreshold").toFloat();
        currentConfig.trackLogInterval = server.arg("trackLogInterval").toInt();

        strncpy(currentConfig.ssid, server.arg("ssid").c_str(), sizeof(currentConfig.ssid));
        if (server.arg("password").length() > 0)
        {
            strncpy(currentConfig.password, server.arg("password").c_str(),
                    sizeof(currentConfig.password));
        }

        int newDeviceName = server.arg("deviceName").toInt();
        if (newDeviceName > 0)
        {
            currentConfig.deviceName = newDeviceName;
        }

        saveConfig();
        setupWiFi();

        server.sendHeader("Location", "/");
        server.send(303);
    }
}

void handleDateTime()
{
    if (server.method() == HTTP_POST && rtcInitialized)
    {
        String dateTimeStr = server.arg("datetime");

        int year = dateTimeStr.substring(0, 4).toInt();
        int month = dateTimeStr.substring(5, 7).toInt();
        int day = dateTimeStr.substring(8, 10).toInt();
        int hour = dateTimeStr.substring(11, 13).toInt();
        int minute = dateTimeStr.substring(14, 16).toInt();

        DateTime newDateTime(year, month, day, hour, minute, 0);
        rtc.adjust(newDateTime);

        char timeMsg[50];
        snprintf(timeMsg, sizeof(timeMsg), "Time updated to: %04d-%02d-%02d %02d:%02d:00",
                 year, month, day, hour, minute);
        serialPrintln(timeMsg);
    }

    server.sendHeader("Location", "/");
    server.send(303);
}

// New API handlers
void handleGetTasMAC()
{
    String mac = WiFi.macAddress();
    String json = "{\"mac\":\"" + mac + "\"}";
    server.send(200, "application/json", json);
}

void handleGetHelmMAC()
{
    String mac = formatMac(EXPECTED_HELM_MAC);
    String json = "{\"mac\":\"" + mac + "\"}";
    server.send(200, "application/json", json);
}

void handleSetHelmMAC()
{
    if (server.method() != HTTP_POST)
    {
        server.send(405, "application/json", "{\"error\":\"Method not allowed\"}");
        return;
    }

    String macStr = server.arg("mac");
    macStr.trim();
    macStr.toUpperCase();

    // Validate MAC format
    if (macStr.length() != 17)
    {
        server.send(400, "application/json", "{\"error\":\"Invalid MAC format\"}");
        return;
    }

    // Parse MAC address
    uint8_t newMac[6];
    if (sscanf(macStr.c_str(), "%2hhX:%2hhX:%2hhX:%2hhX:%2hhX:%2hhX",
               &newMac[0], &newMac[1], &newMac[2], &newMac[3], &newMac[4], &newMac[5]) != 6)
    {
        server.send(400, "application/json", "{\"error\":\"Invalid MAC format\"}");
        return;
    }

    // Update MAC
    memcpy(EXPECTED_HELM_MAC, newMac, 6);
    saveHelmMAC(newMac);

    // Reset helmet status since we're expecting a different MAC now
    portENTER_CRITICAL(&helmDataMux);
    helmStatus.hasData = false;
    helmStatus.hasFix = false;
    portEXIT_CRITICAL(&helmDataMux);

    String json = "{\"success\":true,\"message\":\"Helmet MAC updated to " + macStr + "\"}";
    server.send(200, "application/json", json);
}

void handleScanESP32()
{
    serialPrintln("Starting WiFi scan for ESP32 devices...");
    
    int n = WiFi.scanNetworks(false, true, false, 500); // show hidden, longer timeout
    
    // DEBUG: Log ALL devices to serial monitor
    serialPrintln("=== SCAN RESULTS (ALL DEVICES) ===");
    char logBuf[100];
    snprintf(logBuf, sizeof(logBuf), "Total devices found: %d", n);
    serialPrintln(logBuf);
    
    for (int i = 0; i < n; i++)
    {
        String ssid = WiFi.SSID(i);
        String bssid = WiFi.BSSIDstr(i);
        int32_t rssi = WiFi.RSSI(i);
        
        snprintf(logBuf, sizeof(logBuf), "%d. '%s' | %s | %d dBm", 
                 i+1, ssid.c_str(), bssid.c_str(), rssi);
        serialPrintln(logBuf);
    }
    serialPrintln("=== END SCAN ===");
    
    // Filter ESP32 only for JSON response
    String json = "{\"devices\":[";
    bool first = true;
    int esp32Count = 0;

    for (int i = 0; i < n; i++)
    {
        String bssid = WiFi.BSSIDstr(i);
        bssid.toUpperCase();
        
        // Check if MAC starts with any ESP32 prefix
        bool isESP32 = false;
        for (int j = 0; j < ESP32_MAC_PREFIX_COUNT; j++)
        {
            if (bssid.startsWith(ESP32_MAC_PREFIXES[j]))
            {
                isESP32 = true;
                break;
            }
        }

        if (isESP32)
        {
            if (!first)
                json += ",";
            
            json += "{\"ssid\":\"" + WiFi.SSID(i) + "\",";
            json += "\"mac\":\"" + bssid + "\",";
            json += "\"rssi\":" + String(WiFi.RSSI(i)) + "}";
            first = false;
            esp32Count++;
        }
    }

    json += "]}";
    
    snprintf(logBuf, sizeof(logBuf), "WiFi scan complete: found %d ESP32 device(s)", esp32Count);
    serialPrintln(logBuf);
    
    WiFi.scanDelete();
    server.send(200, "application/json", json);
}

void handleHelmetStatus()
{
    HelmSnapshot snapshot = getHelmSnapshot();
    bool connected = isHelmDataFresh(snapshot);
    
    String json = "{";
    json += "\"connected\":" + String(connected ? "true" : "false") + ",";
    json += "\"gpsLocked\":" + String(snapshot.hasFix ? "true" : "false") + ",";
    json += "\"satellites\":" + String(snapshot.data.satellites) + ",";
    json += "\"latitude\":" + String(snapshot.data.latitude, 6) + ",";
    json += "\"longitude\":" + String(snapshot.data.longitude, 6) + ",";
    json += "\"lastUpdate\":" + String(snapshot.ageMs / 1000.0, 1);
    json += "}";
    
    server.send(200, "application/json", json);
}

void handleRoot()
{
    String html;
    html.reserve(8192);

    html = "<!DOCTYPE html><html><head>";
    html += "<meta charset='utf-8'>";
    html += "<meta name='viewport' content='width=device-width, initial-scale=1.0'>";
    html += "<title>Aspol Tracker</title>";

    html += "<style>";
    html += "body { font-family: Arial, sans-serif; max-width: 900px; margin: auto; padding: 20px; background-color: #f5f5f5; }";
    html += "h1, h2 { color: #333; border-bottom: 2px solid #ddd; padding-bottom: 10px; }";
    html += "table { width: 100%; border-collapse: collapse; margin-bottom: 20px; background-color: white; box-shadow: 0 1px 3px rgba(0,0,0,0.1); }";
    html += "th, td { border: 1px solid #ddd; padding: 12px; text-align: left; }";
    html += "th { background-color: #f8f9fa; font-weight: bold; }";
    html += "input, select { width: 100%; padding: 8px; margin: 5px 0; border: 1px solid #ddd; border-radius: 4px; box-sizing: border-box; }";
    html += "input[type='submit'], button { background-color: #007bff; color: white; border: none; padding: 10px 15px; cursor: pointer; font-weight: bold; border-radius: 4px; margin: 2px; }";
    html += "input[type='submit']:hover, button:hover { background-color: #0056b3; }";
    html += "button.secondary { background-color: #6c757d; }";
    html += "button.secondary:hover { background-color: #545b62; }";
    html += "button.success { background-color: #28a745; }";
    html += "button.success:hover { background-color: #218838; }";
    html += "#serialMonitor { background: #f8f8f8; padding: 15px; font-family: monospace; height: 200px; overflow-y: auto; margin: 10px 0; white-space: pre; border: 1px solid #ddd; border-radius: 4px; }";
    html += "#sensorData { background: #f0f8ff; padding: 20px; margin: 20px 0; border-radius: 8px; box-shadow: 0 2px 4px rgba(0,0,0,0.1); }";
    html += ".status-card { background: white; padding: 15px; margin: 10px 0; border-radius: 8px; box-shadow: 0 2px 4px rgba(0,0,0,0.1); }";
    html += ".status-connected { color: #28a745; font-weight: bold; }";
    html += ".status-disconnected { color: #dc3545; font-weight: bold; }";
    html += ".mac-display { font-family: monospace; font-size: 16px; padding: 8px; background: #f8f9fa; border-radius: 4px; }";
    html += ".scan-results { max-height: 300px; overflow-y: auto; border: 1px solid #ddd; border-radius: 4px; margin: 10px 0; }";
    html += ".scan-item { padding: 10px; border-bottom: 1px solid #eee; display: flex; justify-content: space-between; align-items: center; }";
    html += ".scan-item:hover { background-color: #f8f9fa; }";
    html += ".scan-item.selected { background-color: #e7f3ff; }";
    html += ".signal-strength { font-size: 12px; color: #666; }";
    html += ".modal { display: none; position: fixed; z-index: 1000; left: 0; top: 0; width: 100%; height: 100%; background-color: rgba(0,0,0,0.4); }";
    html += ".modal-content { background-color: white; margin: 10% auto; padding: 20px; border-radius: 8px; width: 80%; max-width: 500px; box-shadow: 0 4px 6px rgba(0,0,0,0.3); }";
    html += ".close { color: #aaa; float: right; font-size: 28px; font-weight: bold; cursor: pointer; }";
    html += ".close:hover { color: #000; }";
    html += "</style>";

    html += "<script>";
    html += "let scanResults = [];";
    html += "function updateData() {";
    html += "  fetch('/pressure').then(r => r.json()).then(data => {";
    html += "    document.getElementById('currentValue').textContent = data.current.toFixed(2);";
    html += "    document.getElementById('avgValue').textContent = data.average.toFixed(2);";
    html += "    document.getElementById('threshold').textContent = data.threshold.toFixed(2);";
    html += "    const ve = document.getElementById('currentValue').parentElement;";
    html += "    ve.style.backgroundColor = data.current > data.threshold ? '#ffebee' : '';";
    html += "  });";
    html += "  fetch('/serial').then(r => r.text()).then(data => {";
    html += "    const m = document.getElementById('serialMonitor');";
    html += "    m.textContent = data;";
    html += "    m.scrollTop = m.scrollHeight;";
    html += "  });";
    html += "  fetch('/timeTemp').then(r => r.json()).then(data => {";
    html += "    document.getElementById('time').textContent = data.time;";
    html += "  });";
    html += "  fetch('/helmet_status').then(r => r.json()).then(data => {";
    html += "    const helmStatus = document.getElementById('helmStatus');";
    html += "    const gpsStatus = document.getElementById('gpsStatus');";
    html += "    if(data.connected) {";
    html += "      helmStatus.innerHTML = '<span class=\"status-connected\">🟢 Connected</span>';";
    html += "    } else {";
    html += "      helmStatus.innerHTML = '<span class=\"status-disconnected\">🔴 Disconnected</span>';";
    html += "    }";
    html += "    if(data.connected && data.gpsLocked) {";
    html += "      gpsStatus.innerHTML = '<span class=\"status-connected\">🟢 Locked</span> LAT: ' + data.latitude.toFixed(6) + ' | LNG: ' + data.longitude.toFixed(6) + ' | SAT: ' + data.satellites;";
    html += "    } else if(data.connected) {";
    html += "      gpsStatus.innerHTML = '<span class=\"status-disconnected\">🔴 Not Locked</span> (Satellites: ' + data.satellites + ')';";
    html += "    } else {";
    html += "      gpsStatus.innerHTML = '<span style=\"color:#ffc107\">❓ Unknown</span> (No data)';";
    html += "    }";
    html += "  });";
    html += "}";
    html += "function loadMACs() {";
    html += "  fetch('/get_tas_mac').then(r => r.json()).then(data => {";
    html += "    document.getElementById('tasMac').textContent = data.mac;";
    html += "  });";
    html += "  fetch('/get_helm_mac').then(r => r.json()).then(data => {";
    html += "    document.getElementById('helmMac').textContent = data.mac;";
    html += "  });";
    html += "}";
    html += "function showEditMACModal() {";
    html += "  document.getElementById('editMacInput').value = document.getElementById('helmMac').textContent;";
    html += "  document.getElementById('editMacModal').style.display = 'block';";
    html += "}";
    html += "function closeEditMACModal() {";
    html += "  document.getElementById('editMacModal').style.display = 'none';";
    html += "}";
    html += "function saveMAC() {";
    html += "  const mac = document.getElementById('editMacInput').value.trim();";
    html += "  if(!/^[0-9A-Fa-f]{2}:[0-9A-Fa-f]{2}:[0-9A-Fa-f]{2}:[0-9A-Fa-f]{2}:[0-9A-Fa-f]{2}:[0-9A-Fa-f]{2}$/.test(mac)) {";
    html += "    alert('Invalid MAC format! Use XX:XX:XX:XX:XX:XX');";
    html += "    return;";
    html += "  }";
    html += "  fetch('/set_helm_mac', {method:'POST', headers:{'Content-Type':'application/x-www-form-urlencoded'}, body:'mac='+encodeURIComponent(mac)})";
    html += "    .then(r => r.json()).then(data => {";
    html += "      if(data.success) {";
    html += "        alert('Helmet MAC updated successfully!');";
    html += "        closeEditMACModal();";
    html += "        loadMACs();";
    html += "      } else {";
    html += "        alert('Error: ' + (data.error || 'Unknown error'));";
    html += "      }";
    html += "    });";
    html += "}";
    html += "function scanESP32() {";
    html += "  document.getElementById('scanBtn').disabled = true;";
    html += "  document.getElementById('scanBtn').textContent = '🔄 Scanning...';";
    html += "  document.getElementById('scanResults').innerHTML = '<div style=\"padding:20px;text-align:center;\">Scanning for ESP32 devices...</div>';";
    html += "  fetch('/scan_esp32').then(r => r.json()).then(data => {";
    html += "    scanResults = data.devices;";
    html += "    displayScanResults();";
    html += "    document.getElementById('scanBtn').disabled = false;";
    html += "    document.getElementById('scanBtn').textContent = '🔍 Scan ESP32 Devices';";
    html += "  });";
    html += "}";
    html += "function displayScanResults() {";
    html += "  const container = document.getElementById('scanResults');";
    html += "  if(scanResults.length === 0) {";
    html += "    container.innerHTML = '<div style=\"padding:20px;text-align:center;color:#999;\">No ESP32 devices found</div>';";
    html += "    return;";
    html += "  }";
    html += "  const currentMac = document.getElementById('helmMac').textContent;";
    html += "  let html = '';";
    html += "  scanResults.forEach((dev, idx) => {";
    html += "    const isSelected = dev.mac === currentMac;";
    html += "    const signal = dev.rssi >= -50 ? 'Excellent' : dev.rssi >= -70 ? 'Good' : dev.rssi >= -85 ? 'Fair' : 'Weak';";
    html += "    html += '<div class=\"scan-item' + (isSelected ? ' selected' : '') + '\">';";
    html += "    html += '<div>';";
    html += "    html += '<strong>' + (dev.ssid || 'Hidden SSID') + '</strong><br>';";
    html += "    html += '<span style=\"font-family:monospace;\">' + dev.mac + '</span><br>';";
    html += "    html += '<span class=\"signal-strength\">' + dev.rssi + ' dBm (' + signal + ')</span>';";
    html += "    html += '</div>';";
    html += "    html += '<button class=\"success\" onclick=\"selectMAC(\\'' + dev.mac + '\\')\">Select' + (isSelected ? ' ✓' : '') + '</button>';";
    html += "    html += '</div>';";
    html += "  });";
    html += "  container.innerHTML = html;";
    html += "}";
    html += "function selectMAC(mac) {";
    html += "  if(confirm('Change Helmet MAC to ' + mac + '?')) {";
    html += "    fetch('/set_helm_mac', {method:'POST', headers:{'Content-Type':'application/x-www-form-urlencoded'}, body:'mac='+encodeURIComponent(mac)})";
    html += "      .then(r => r.json()).then(data => {";
    html += "        if(data.success) {";
    html += "          alert('Helmet MAC updated successfully!');";
    html += "          loadMACs();";
    html += "          displayScanResults();";
    html += "        } else {";
    html += "          alert('Error: ' + (data.error || 'Unknown error'));";
    html += "        }";
    html += "      });";
    html += "  }";
    html += "}";
    html += "setInterval(updateData, 1000);";
    html += "document.addEventListener('DOMContentLoaded', function() { updateData(); loadMACs(); });";
    html += "</script>";
    html += "</head>";

    html += "<body>";
    html += "<h1>🏷️ Aspol Tracker Status (Device: " + String(currentConfig.deviceName) + ")</h1>";

    // Sensor Monitoring
    html += "<div id='sensorData'>";
    html += "<h2>📈 Sensor Monitoring</h2>";
    html += "<table>";
    html += "<tr><th>Current Flow Rate</th><td><span id='currentValue'>0.00</span> L/min</td></tr>";
    html += "<tr><th>Average Flow Rate</th><td><span id='avgValue'>0.00</span> L/min</td></tr>";
    html += "<tr><th>Threshold Level</th><td><span id='threshold'>0.00</span> L/min</td></tr>";
    html += "</table>";
    html += "</div>";

    // Device Status
    html += "<div class='status-card'>";
    html += "<h2>🔧 Device Status</h2><table>";
    
    if (rtcInitialized)
    {
        html += "<tr><th>Current Time</th><td><span id='time'>Loading...</span></td></tr>";
    }
    else
    {
        html += "<tr><th>Time</th><td>RTC Not Initialized</td></tr>";
    }

    html += "<tr><th>🪖 Helmet</th><td><span id='helmStatus'>Loading...</span></td></tr>";
    html += "<tr><th>📡 GPS</th><td><span id='gpsStatus'>Loading...</span></td></tr>";
    html += "</table></div>";

    // MAC Address Management (replaces GPS Log Management)
    html += "<div class='status-card'>";
    html += "<h2>🔗 MAC Address Management</h2>";
    
    html += "<h3>📱 TAS Node MAC (This Device)</h3>";
    html += "<div class='mac-display' id='tasMac'>Loading...</div>";
    
    html += "<h3 style='margin-top:20px;'>🪖 Helmet Node MAC</h3>";
    html += "<div class='mac-display' id='helmMac'>Loading...</div>";
    html += "<div style='margin-top:10px;'>";
    html += "<button onclick='showEditMACModal()'>✏️ Edit Manual</button> ";
    html += "<button id='scanBtn' class='secondary' onclick='scanESP32()'>🔍 Scan ESP32 Devices</button>";
    html += "</div>";
    
    html += "<div id='scanResults' class='scan-results' style='margin-top:15px;'></div>";
    html += "</div>";

    // Edit MAC Modal
    html += "<div id='editMacModal' class='modal'>";
    html += "<div class='modal-content'>";
    html += "<span class='close' onclick='closeEditMACModal()'>&times;</span>";
    html += "<h2>Edit Helmet MAC Address</h2>";
    html += "<p>Enter MAC Address (format: XX:XX:XX:XX:XX:XX):</p>";
    html += "<input type='text' id='editMacInput' placeholder='40:22:D8:5F:26:4C' style='text-transform:uppercase;'>";
    html += "<div style='margin-top:15px;'>";
    html += "<button onclick='saveMAC()'>Save & Apply</button> ";
    html += "<button class='secondary' onclick='closeEditMACModal()'>Cancel</button>";
    html += "</div>";
    html += "</div>";
    html += "</div>";

    // Serial Monitor
    html += "<div class='status-card'>";
    html += "<h2>📺 Serial Monitor</h2>";
    html += "<div id='serialMonitor'></div>";
    html += "</div>";

    // File List
    html += "<div class='status-card'>";
    html += getFileList();
    html += "</div>";

    // RTC Configuration
    html += "<div class='status-card'>";
    html += "<h2>🕐 RTC Configuration</h2>";
    html += "<form method='POST' action='/datetime'>";
    html += "<table><tr><th>Set Date & Time</th><td>";
    html += "<input type='datetime-local' name='datetime' required></td></tr>";
    html += "<tr><td colspan='2'><input type='submit' value='Update DateTime'></td></tr></table>";
    html += "</form></div>";

    // Device Configuration
    html += "<div class='status-card'>";
    html += "<h2>⚙️ Device Configuration</h2>";
    html += "<form method='POST' action='/config'><table>";
    html += "<tr><th>Sensor Type</th><td>YF-401 Flow Meter";
    html += "<input type='hidden' name='sensorType' value='YF401'>";
    html += "</td></tr>";
    html += "<tr><th>Flow Threshold (%)</th><td><input type='number' step='0.1' name='flowThreshold' value='" + String(currentConfig.flowThreshold) + "'></td></tr>";
    html += "<tr><th>SSID</th><td><input type='text' name='ssid' value='" + String(currentConfig.ssid) + "'></td></tr>";
    html += "<tr><th>Password</th><td><input type='password' name='password' placeholder='Enter new password'></td></tr>";
    html += "<tr><th>Device ID</th><td><input type='number' name='deviceName' value='" + String(currentConfig.deviceName) + "' min='1'></td></tr>";
    html += "<tr><th>Track Log Interval (sec)</th><td><input type='number' name='trackLogInterval' value='" + String(currentConfig.trackLogInterval) + "'></td></tr>";
    html += "<tr><td colspan='2'><input type='submit' value='Save Configuration'></td></tr>";
    html += "</table></form></div>";

    html += "</body></html>";

    server.send(200, "text/html", html);
}

void addFlowReading(float flow)
{
    flowHistory.readings[flowHistory.index] = flow;
    flowHistory.index = (flowHistory.index + 1) % PRESSURE_HISTORY_SIZE;
    if (flowHistory.count < PRESSURE_HISTORY_SIZE)
        flowHistory.count++;
}

float calculateAverageFlow()
{
    if (flowHistory.count == 0)
        return 0;
    float sum = 0;
    for (int i = 0; i < flowHistory.count; i++)
        sum += flowHistory.readings[i];
    return sum / flowHistory.count;
}

void checkFlowAndLog()
{
    // Check GPS lock first
    HelmSnapshot snapshot = getHelmSnapshot();
    bool gpsValid = isHelmDataFresh(snapshot) && snapshot.hasFix;
    
    if (!gpsValid)
    {
        flowRate = 0.0;
        noInterrupts();
        pulseCount = 0;
        interrupts();
        return;
    }
    
    static unsigned long lastCheckTime = 0;
    unsigned long currentTime = millis();
    unsigned long timeDiff = currentTime - lastCheckTime;

    if (timeDiff == 0)
        return;

    if (timeDiff >= 1000)
    {
        noInterrupts();
        unsigned long pulses = pulseCount;
        pulseCount = 0;
        interrupts();

        flowRate = (pulses / calibrationFactor) * (1000.0 / (float)max(timeDiff, (unsigned long)100));
        lastCheckTime = currentTime;
        addFlowReading(flowRate);
    }

    float averageFlow = calculateAverageFlow();
    float threshold = averageFlow * (1.0 + (currentConfig.flowThreshold / 100.0));

    if (flowRate > 7 && millis() - lastLogTime > 1000)
    {
        bool flowRateChanged = (fabs(flowRate - lastLoggedFlowRate) > 0.1);
        bool averageFlowChanged = (fabs(averageFlow - lastLoggedAverageFlow) > 0.1);

        if (flowRateChanged || averageFlowChanged || lastLoggedFlowRate == -1.0)
        {
            lastLogTime = millis();
            char msg[100];
            snprintf(msg, sizeof(msg), "Flow rate: %.2f L/min (Avg: %.2f/T: %.2f)", flowRate, averageFlow, threshold);
            serialPrintln(msg);
            logGPSDataFlow(flowRate);

            lastLoggedFlowRate = flowRate;
            lastLoggedAverageFlow = averageFlow;
        }
    }
}

void logGPSDataFlow(float flow)
{
    if (!littleFSInitialized || !rtcInitialized)
        return;

    HelmSnapshot snapshot = getHelmSnapshot();
    if (!isHelmDataFresh(snapshot) || !snapshot.hasFix)
        return;

    static float lastFileLoggedFlow = -1.0;
    if (fabs(flow - lastFileLoggedFlow) < 0.05)
        return;

    DateTime now = rtc.now();
    String logFilename = getFlowLogFilename();
    File file = LittleFS.open(logFilename, "a");
    if (file)
    {
        file.printf("%02d/%02d/%04d,%02d:%02d:%02d,%.6f,%.6f,%.2f\n",
                    now.day(), now.month(), now.year(),
                    now.hour(), now.minute(), now.second(),
                    snapshot.data.latitude, snapshot.data.longitude, flow);
        file.close();
        lastFileLoggedFlow = flow;
    }
}

void handlePressure()
{
    if (flowRate == INFINITY)
    {
        server.send(500, "application/json", "{\"error\":\"Invalid flow reading\"}");
        return;
    }

    float averageFlow = calculateAverageFlow();
    float threshold = averageFlow * (1.0 + (currentConfig.flowThreshold / 100.0));

    String json = "{";
    json += "\"current\":" + String(flowRate, 2) + ",";
    json += "\"average\":" + String(averageFlow, 2) + ",";
    json += "\"threshold\":" + String(threshold, 2);
    json += "}";
    server.send(200, "application/json", json);
}

void handleDownloadGPSLog()
{
    String logFilename = getFlowLogFilename();
    if (LittleFS.exists(logFilename))
    {
        File file = LittleFS.open(logFilename, "r");
        if (file)
        {
            server.sendHeader("Content-Type", "text/csv");
            server.sendHeader("Content-Disposition", "attachment; filename=gps_log_" + String(currentConfig.deviceName) + ".csv");
            server.streamFile(file, "text/csv");
            file.close();
        }
        else
        {
            server.send(500, "text/plain", "Error reading GPS log");
        }
    }
    else
    {
        server.send(404, "text/plain", "GPS log not found");
    }
}

void handleDeleteGPSLog()
{
    String logFilename = getFlowLogFilename();
    if (LittleFS.remove(logFilename))
    {
        File file = LittleFS.open(logFilename, "w");
        if (file)
        {
            file.println("DateTime,Latitude,Longitude,Flow");
            file.close();
            server.send(200, "text/plain", "GPS log reset successfully");
        }
        else
        {
            server.send(500, "text/plain", "Error creating new GPS log");
        }
    }
    else
    {
        server.send(500, "text/plain", "Failed to delete GPS log");
    }
}

void handleDownloadGPSTrack()
{
    String trackFilename = getTrackLogFilename();
    if (LittleFS.exists(trackFilename))
    {
        File file = LittleFS.open(trackFilename, "r");
        if (file)
        {
            server.sendHeader("Content-Type", "text/csv");
            server.sendHeader("Content-Disposition", "attachment; filename=gps_track_" + String(currentConfig.deviceName) + ".csv");
            server.streamFile(file, "text/csv");
            file.close();
        }
        else
        {
            server.send(500, "text/plain", "Error reading track log");
        }
    }
    else
    {
        server.send(404, "text/plain", "Track log not found");
    }
}

void handleDeleteGPSTrack()
{
    String trackFilename = getTrackLogFilename();
    if (LittleFS.remove(trackFilename))
    {
        File file = LittleFS.open(trackFilename, "w");
        if (file)
        {
            file.println("Date,Time,Latitude,Longitude,Satellites");
            file.close();
            server.send(200, "text/plain", "Track log reset successfully");
        }
        else
        {
            server.send(500, "text/plain", "Error creating new track log");
        }
    }
    else
    {
        server.send(500, "text/plain", "Failed to delete track log");
    }
}

void handleTimeTemp()
{
    if (rtcInitialized)
    {
        DateTime now = rtc.now();
        String json = "{";
        json += "\"time\":\"" + String(now.timestamp(DateTime::TIMESTAMP_TIME)) + "\"";
        json += "}";
        server.send(200, "application/json", json);
    }
    else
    {
        server.send(500, "application/json", "{\"error\":\"RTC not initialized\"}");
    }
}

void setup()
{
    Serial.begin(115200);
    delay(2000);
    serialPrintln("System starting...");

    initRTC();
    initLittleFS();
    loadHelmMAC(); // Load saved Helmet MAC from Preferences

    pinMode(FLOW_SENSOR_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(FLOW_SENSOR_PIN), pulseISR, FALLING);

    setupWiFi();
    initEspNowReceiver();

    server.on("/", handleRoot);
    server.on("/config", handleConfig);
    server.on("/datetime", handleDateTime);
    server.on("/serial", handleSerial);
    server.on("/pressure", handlePressure);
    server.on("/download", handleDownload);
    server.on("/delete", handleDelete);
    server.on("/timeTemp", handleTimeTemp);
    server.on("/download_gps_log", handleDownloadGPSLog);
    server.on("/delete_gps_log", handleDeleteGPSLog);
    server.on("/download_gps_track", handleDownloadGPSTrack);
    server.on("/delete_gps_track", handleDeleteGPSTrack);
    
    // New API endpoints
    server.on("/get_tas_mac", handleGetTasMAC);
    server.on("/get_helm_mac", handleGetHelmMAC);
    server.on("/set_helm_mac", handleSetHelmMAC);
    server.on("/scan_esp32", handleScanESP32);
    server.on("/helmet_status", handleHelmetStatus);
    
    server.begin();
    serialPrintln("Web server started");
}

void loop()
{
    static unsigned long lastTrackLog = 0;
    if (millis() - lastTrackLog >= currentConfig.trackLogInterval * 1000)
    {
        logGPSTrackData();
        lastTrackLog = millis();
    }

    server.handleClient();
    checkFlowAndLog();

    delay(100);
}
