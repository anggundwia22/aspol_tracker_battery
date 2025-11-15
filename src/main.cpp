#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <Wire.h>
#include <RTClib.h>
#include <esp_now.h>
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
constexpr uint16_t HELM_LOW_BATTERY_THRESHOLD_MV = 3500;
const uint8_t EXPECTED_HELM_MAC[6] = {0x40, 0x22, 0xD8, 0x5F, 0x26, 0x4C};

struct HelmPayload
{
    uint32_t uptime_ms;
    float latitude;
    float longitude;
    float speed_kmh;
    uint8_t satellites;
    uint16_t battery_mv;
    uint8_t status_flags;
};

struct HelmStatus
{
    HelmPayload data;
    bool hasData = false;
    bool hasFix = false;
    bool lowBattery = false;
    uint32_t lastReceiveMs = 0;
    uint8_t mac[6] = {0};
};

struct HelmSnapshot
{
    HelmPayload data;
    bool hasData = false;
    bool hasFix = false;
    bool lowBattery = false;
    uint32_t ageMs = 0;
    uint8_t mac[6] = {0};
};

portMUX_TYPE helmDataMux = portMUX_INITIALIZER_UNLOCKED;
HelmStatus helmStatus;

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
        snapshot.lowBattery = helmStatus.lowBattery;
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
    bool lowBatteryFlag = (payload.status_flags & 0x02) != 0;
    bool lowBatteryThreshold = payload.battery_mv > 0 && payload.battery_mv < HELM_LOW_BATTERY_THRESHOLD_MV;

    bool firstMessage = false;
    bool gpsStatusChanged = false;
    bool previousHasFix = false;
    bool previousLowBattery = false;

    portENTER_CRITICAL(&helmDataMux);
    if (!helmStatus.hasData)
    {
        firstMessage = true;
    }
    else
    {
        previousHasFix = helmStatus.hasFix;
        previousLowBattery = helmStatus.lowBattery;
        gpsStatusChanged = (previousHasFix != hasFix);
    }
    
    helmStatus.data = payload;
    helmStatus.hasData = true;
    helmStatus.hasFix = hasFix;
    helmStatus.lowBattery = lowBatteryFlag || lowBatteryThreshold;
    helmStatus.lastReceiveMs = millis();
    memcpy(helmStatus.mac, mac, sizeof(helmStatus.mac));
    portEXIT_CRITICAL(&helmDataMux);

    // Log first message
    if (firstMessage)
    {
        String msg = "First telemetry packet received from helm node (" + formatMac(mac) + ")";
        serialPrintln(msg.c_str());
    }
    
    // Log GPS status changes (simple)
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
    
    // Log low battery warning (only once when it first goes low)
    if ((lowBatteryFlag || lowBatteryThreshold) && !previousLowBattery)
    {
        char battMsg[60];
        snprintf(battMsg, sizeof(battMsg), "WARNING: Helmet battery low (%d mV)", payload.battery_mv);
        serialPrintln(battMsg);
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

void handleRoot()
{
    String html;
    html.reserve(4096);

    html = "<!DOCTYPE html><html><head>";
    html += "<meta charset='utf-8'>";
    html += "<title>Aspol Tracker</title>";

    html += "<style>";
    html += "body { font-family: Arial, sans-serif; max-width: 800px; margin: auto; padding: 20px; background-color: #f5f5f5; }";
    html += "h1, h2 { color: #333; border-bottom: 2px solid #ddd; padding-bottom: 10px; }";
    html += "table { width: 100%; border-collapse: collapse; margin-bottom: 20px; background-color: white; box-shadow: 0 1px 3px rgba(0,0,0,0.1); }";
    html += "th, td { border: 1px solid #ddd; padding: 12px; text-align: left; }";
    html += "th { background-color: #f8f9fa; font-weight: bold; }";
    html += "input, select { width: 100%; padding: 8px; margin: 5px 0; border: 1px solid #ddd; border-radius: 4px; box-sizing: border-box; }";
    html += "input[type='submit'] { background-color: #007bff; color: white; border: none; padding: 10px; cursor: pointer; font-weight: bold; }";
    html += "input[type='submit']:hover { background-color: #0056b3; }";
    html += "#serialMonitor { background: #f8f8f8; padding: 15px; font-family: monospace; height: 200px; overflow-y: auto; margin: 10px 0; white-space: pre; border: 1px solid #ddd; border-radius: 4px; }";
    html += "#sensorData { background: #f0f8ff; padding: 20px; margin: 20px 0; border-radius: 8px; box-shadow: 0 2px 4px rgba(0,0,0,0.1); }";
    html += ".status-card { background: white; padding: 15px; margin: 10px 0; border-radius: 8px; box-shadow: 0 2px 4px rgba(0,0,0,0.1); }";
    html += "</style>";

    html += "<script>";
    html += "function updateData() {";
    html += "    fetch('/pressure').then(response => response.json()).then(data => {";
    html += "        document.getElementById('currentValue').textContent = data.current.toFixed(2);";
    html += "        document.getElementById('avgValue').textContent = data.average.toFixed(2);";
    html += "        document.getElementById('threshold').textContent = data.threshold.toFixed(2);";
    html += "        const valueElement = document.getElementById('currentValue').parentElement;";
    html += "        valueElement.style.backgroundColor = data.current > data.threshold ? '#ffebee' : '';";
    html += "    });";
    html += "    fetch('/serial').then(response => response.text()).then(data => {";
    html += "        const monitor = document.getElementById('serialMonitor');";
    html += "        monitor.textContent = data;";
    html += "        monitor.scrollTop = monitor.scrollHeight;";
    html += "    });";
    html += "    fetch('/timeTemp').then(response => response.json()).then(data => {";
    html += "        document.getElementById('time').textContent = data.time;";
    html += "    });";
    html += "}";
    html += "setInterval(updateData, 1000);";
    html += "document.addEventListener('DOMContentLoaded', function() { updateData(); });";
    html += "</script>";
    html += "</head>";

    html += "<body>";
    html += "<h1>Aspol Tracker Status (Device: " + String(currentConfig.deviceName) + ")</h1>";

    html += "<div id='sensorData'>";
    html += "<h2>Sensor Monitoring</h2>";
    html += "<table>";
    html += "<tr><th>Current Flow Rate</th><td><span id='currentValue'>0.00</span> L/min</td></tr>";
    html += "<tr><th>Average Flow Rate</th><td><span id='avgValue'>0.00</span> L/min</td></tr>";
    html += "<tr><th>Threshold Level</th><td><span id='threshold'>0.00</span> L/min</td></tr>";
    html += "</table>";
    html += "</div>";

    html += "<div class='status-card'>";
    html += "<h2>Device Status</h2><table>";

    if (rtcInitialized)
    {
        html += "<tr><th>Current Time</th><td><span id='time'>Loading...</span></td></tr>";
    }
    else
    {
        html += "<tr><th>Time</th><td>RTC Not Initialized</td></tr>";
    }

    html += "<tr><th>GPS Status (from Helmet)</th><td>";
    HelmSnapshot snapshot = getHelmSnapshot();
    if (isHelmDataFresh(snapshot) && snapshot.hasFix)
    {
        html += "LAT: " + String(snapshot.data.latitude, 6) + " | LNG: " + String(snapshot.data.longitude, 6) + " | SAT: " + String(snapshot.data.satellites);
    }
    else if (snapshot.hasData && !snapshot.hasFix)
    {
        html += "Helmet connected, waiting for GPS fix...";
    }
    else
    {
        html += "No Helmet data received";
    }
    html += "</td></tr></table></div>";

    html += "<div class='status-card'>";
    html += "<h2>GPS Log Management</h2>";
    html += "<p>Main Log: ";
    html += "<a href='/download_gps_log'><button>Download</button></a> ";
    html += "<a href='/delete_gps_log' onclick='return confirm(\"Delete main GPS log?\")'><button>Delete</button></a>";
    html += "</p><p>Track Log: ";
    html += "<a href='/download_gps_track'><button>Download</button></a> ";
    html += "<a href='/delete_gps_track' onclick='return confirm(\"Delete GPS track log?\")'><button>Delete</button></a>";
    html += "</p></div>";

    html += "<div class='status-card'>";
    html += "<h2>Serial Monitor</h2>";
    html += "<div id='serialMonitor'></div>";
    html += "</div>";

    html += "<div class='status-card'>";
    html += getFileList();
    html += "</div>";

    html += "<div class='status-card'>";
    html += "<h2>RTC Configuration</h2>";
    html += "<form method='POST' action='/datetime'>";
    html += "<table><tr><th>Set Date & Time</th><td>";
    html += "<input type='datetime-local' name='datetime' required></td></tr>";
    html += "<tr><td colspan='2'><input type='submit' value='Update DateTime'></td></tr></table>";
    html += "</form></div>";

    html += "<div class='status-card'>";
    html += "<h2>Device Configuration</h2>";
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
    // ========================================
    // PERUBAHAN UTAMA: CEK GPS LOCK DULU!
    // ========================================
    
    // 1. Ambil snapshot GPS terbaru
    HelmSnapshot snapshot = getHelmSnapshot();
    
    // 2. Cek apakah GPS valid (fresh & locked)
    bool gpsValid = isHelmDataFresh(snapshot) && snapshot.hasFix;
    
    // 3. Jika GPS TIDAK VALID, skip pembacaan flow sensor
    if (!gpsValid)
    {
        // Reset flow rate ke 0 (sensor tidak aktif)
        flowRate = 0.0;
        
        // Buang pulse yang terakumulasi
        noInterrupts();
        pulseCount = 0;
        interrupts();
        
        return;  // ❌ SKIP PEMBACAAN FLOW
    }
    
    // ========================================
    // GPS VALID → BACA FLOW SENSOR (SEPERTI BIASA)
    // ========================================
    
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

    // Use GPS from helmet node via ESP-NOW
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

    static unsigned long lastStatusUpdate = 0;
    const unsigned long STATUS_UPDATE_INTERVAL = 10000;

    server.handleClient();
    checkFlowAndLog();

    unsigned long currentMillis = millis();
    if (currentMillis - lastStatusUpdate >= STATUS_UPDATE_INTERVAL)
    {
        lastStatusUpdate = currentMillis;

        HelmSnapshot snapshot = getHelmSnapshot();
        if (isHelmDataFresh(snapshot) && snapshot.hasFix)
        {
            // Optionally log helmet GPS status
        }
    }

    delay(100);
}
