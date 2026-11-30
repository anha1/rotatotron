#include <Arduino.h>
#include <ArduinoOTA.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ArduinoJson.h> 
#include <ESP32Ping.h>   
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <freertos/queue.h>
#include <esp_task_wdt.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_BME680.h"
#include <Adafruit_NeoPixel.h>
#include <vector>
#include <esp_sntp.h>
#include <TelnetStream.h>
#include "vfd_display.h"

#include "/home/user/git/secrets/secrets.h" // Local credentials (ignored by Git)

#ifndef ESP_FIRMWARE_PASS
#error "ESP_FIRMWARE_PASS is not defined. Did you export the environment variable?"
#endif

// a logging macro to send output to both USB and Wi-Fi simultaneously
#define LOG_PRINT(x)    { Serial.print(x); TelnetStream.print(x); }
#define LOG_PRINTLN(x)  { Serial.println(x); TelnetStream.println(x); }
#define LOG_PRINTF(...) { Serial.printf(__VA_ARGS__); TelnetStream.printf(__VA_ARGS__); }

// --- Hardware & Pin Definitions ---
#define STATUS_LED 15
#define WDT_TIMEOUT_S 120

#define VFD_CS_PIN  2   // XIAO ESP32-C6 D2
#define VFD_RST_PIN 23  // XIAO ESP32-C6 D5
#define VFD_CLK_PIN 6   // XIAO ESP32-C6 MTCK
#define VFD_DIN_PIN 7   // XIAO ESP32-C6 MTDO


const int PIN_RIGHT = 21; 
const int PIN_LEFT  = 22; 
const int BME_CS    = 17;   
const int BME_MOSI  = 18;
const int BME_SCK   = 19;  
const int BME_MISO  = 20; 

const int PIN_NEOPIXELS = 1; 
const int PIN_BUZZER    = 0; 
const int NUM_PIXELS    = 22;
const int LOGICAL_STEPS = 9;


// --- Network & Configuration ---
const char* ssid       = WIFI_SSID;
const char* wifi_password   = WIFI_PASSWORD;
const char* TZ_INFO = "GMT0BST,M3.5.0/1,M10.5.0";

const char* firmware_upload_password = ESP_FIRMWARE_PASS;  // keep in sync with platformio.ini
const char* statsd_ip  = "10.1.1.69";
const int statsd_port  = 8125;


// --- Global Objects & Variables ---
WiFiUDP udp;
WebServer server(9980);
Preferences prefs;
Adafruit_BME680 bme(BME_CS);
Adafruit_NeoPixel strip(NUM_PIXELS, PIN_NEOPIXELS, NEO_GRB + NEO_KHZ800);

SemaphoreHandle_t configMutex;
SemaphoreHandle_t buzzerMutex;
QueueHandle_t motorStateQueue;

VfdDisplay vfd(VFD_CS_PIN, VFD_RST_PIN, VFD_CLK_PIN, VFD_DIN_PIN);

unsigned long cycle = 0;

volatile float currentTemp = -100;
volatile float currentHumidity = 0;
volatile int currentSec = 0;
volatile float spikeFactor = 1.0; // 1.0 broad,  20.0 spiky
volatile bool prepareForFlash = false; // Flash-mode safety flag
volatile bool vfdTestMode = false;     // Pauses displayTask for pin/all-on testing
volatile bool isBroken = false;
bool wasBroken = false; 
volatile bool isAnyDown = false;

// LAN Core Services State (Dynamic)
std::vector<IPAddress> coreServices;
std::vector<bool> serviceStatus;
volatile bool initialScanComplete = false;

int GAMMA_NOTES_COUNT = 8;
int cMajorGamma[] = {523, 587, 659, 698, 784, 880, 988, 1047};
             //      0C   1D   2E   3F   4G   5A   6B   7C 
TimerHandle_t buzzerTimer;

enum MotorState {
    STATE_DUMMY
};

enum MotorRotate {
    ROTATE_LEFT,
    ROTATE_RIGHT,
    ROTATE_IDLE
};

struct ColorPoint { float temp; uint8_t r, g, b; };

ColorPoint palette[] = {
    {10.0, 255, 255, 255},   // White
    {15.0, 0, 255, 255},     // Cyan
    {20.0, 0, 0, 255},       // Deep Blue
    {25.0, 255, 0, 176},     // Pink
    {30.0, 255, 44, 0},      // Orange
    {35.0, 255, 255, 0},      // Yellow
    {40.0, 255, 255, 255}   // White
};

// --- DYNAMIC LUT CONFIGURATION ---
struct RGB { uint8_t r, g, b; };
RGB* tempLUT = nullptr; // Pointer for dynamic heap allocation

const float LUT_RESOLUTION = 0.1f; // Tweak this anytime
float LUT_MIN_TEMP = 0.0f;
int LUT_SIZE = 0;
float LUT_INV_RES = 0.0f; 

// The heavy interpolation function (Used ONLY during setup)
void calculateTemperatureRGB(float t, uint8_t &r, uint8_t &g, uint8_t &b) {
    int numPoints = sizeof(palette) / sizeof(palette[0]);
    if (t <= palette[0].temp) { r = palette[0].r; g = palette[0].g; b = palette[0].b; return; }
    if (t >= palette[numPoints - 1].temp) { r = palette[numPoints - 1].r; g = palette[numPoints - 1].g; b = palette[numPoints - 1].b; return; }

    for (int i = 0; i < numPoints - 1; i++) {
        if (t >= palette[i].temp && t <= palette[i+1].temp) {
            float range = palette[i+1].temp - palette[i].temp;
            float pct = (t - palette[i].temp) / range;
            r = palette[i].r + pct * (palette[i+1].r - palette[i].r);
            g = palette[i].g + pct * (palette[i+1].g - palette[i].g);
            b = palette[i].b + pct * (palette[i+1].b - palette[i].b);
            return;
        }
    }
    r = 0; g = 0; b = 0;
}

// Call this EXACTLY ONCE inside your setup() function
void prebakeLUT() {
    int numPoints = sizeof(palette) / sizeof(palette[0]);
    
    // Automatically extract boundaries from your palette array
    LUT_MIN_TEMP = palette[0].temp;
    float LUT_MAX_TEMP = palette[numPoints - 1].temp;
    
    // Calculate required array size and the inverse resolution for fast math
    LUT_SIZE = (int)((LUT_MAX_TEMP - LUT_MIN_TEMP) / LUT_RESOLUTION) + 1;
    LUT_INV_RES = 1.0f / LUT_RESOLUTION; 
    
    // Dynamically allocate contiguous RAM for the LUT
    tempLUT = new RGB[LUT_SIZE];
    
    // Bake the colors
    for (int i = 0; i < LUT_SIZE; i++) {
        float t = LUT_MIN_TEMP + (i * LUT_RESOLUTION);
        calculateTemperatureRGB(t, tempLUT[i].r, tempLUT[i].g, tempLUT[i].b);
    }
}

// The O(1) inline lookup for the main render loop
inline void getTemperatureRGB(float t, uint8_t &r, uint8_t &g, uint8_t &b) {
    // Fast multiplication using the precomputed inverse resolution
    int idx = (int)((t - LUT_MIN_TEMP) * LUT_INV_RES);
    
    // Clamp bounds
    if (idx < 0) idx = 0;
    if (idx >= LUT_SIZE) idx = LUT_SIZE - 1;
    
    r = tempLUT[idx].r;
    g = tempLUT[idx].g;
    b = tempLUT[idx].b;
}

// --- Helper Functions ---
void ledOn() { digitalWrite(STATUS_LED, LOW); }
void ledOff() { digitalWrite(STATUS_LED, HIGH); }
void buzzerStopCallback(TimerHandle_t xTimer) {
    ledcWriteTone(PIN_BUZZER, 0); 
}

void beepAsync(int freq, int durationMs) {
    if (prepareForFlash) return; 
    
    ledcWriteTone(PIN_BUZZER, freq); 
    xTimerChangePeriod(buzzerTimer, pdMS_TO_TICKS(durationMs), 0); 
}

void getSection(int cut, int &startIdx, int &endIdx) {
    if (cut < 0) cut = 0;
    if (cut >= LOGICAL_STEPS) cut = LOGICAL_STEPS - 1;
    
    startIdx = (cut * NUM_PIXELS) / LOGICAL_STEPS;
    endIdx = ((cut + 1) * NUM_PIXELS) / LOGICAL_STEPS - 1;
}

void showProgress(int cut) {
    int startIdx, endIdx;
    getSection(cut, startIdx, endIdx);

    beepAsync(cMajorGamma[cut % GAMMA_NOTES_COUNT], 100);

    for (int i = 0; i < NUM_PIXELS; i++) {
        strip.setPixelColor(NUM_PIXELS - i - 1, i <= endIdx ? strip.Color(0, 255, 0) : strip.Color(0, 0, 0));
    }            
    strip.show();
}

void waitProgress(int cut) {
    Serial.print(".");
    int startIdx, endIdx;
    getSection(cut, startIdx, endIdx);

    for(int i = startIdx; i <= endIdx; i++) {
        strip.setPixelColor(NUM_PIXELS - i - 1, strip.Color(255, 255, 0));
    }
    ledcWriteTone(PIN_BUZZER, cMajorGamma[cut % GAMMA_NOTES_COUNT]);
    strip.show();
    vTaskDelay(pdMS_TO_TICKS(100)); 
    
    for(int i = startIdx; i <= endIdx; i++) {
        strip.setPixelColor(NUM_PIXELS - i - 1, strip.Color(0, 0, 0));
    }
    strip.show();

    ledcWriteTone(PIN_BUZZER, 0);
    vTaskDelay(pdMS_TO_TICKS(2900)); 
}

void playStatusChord(bool isUp) {
    if (prepareForFlash) return; 
    
    int indicesUp[]   = {0, 2, 4};       
    int indicesDown[] = {6, 5, 4}; 
    
    for(int i = 0; i < 3; i++) {
        if (prepareForFlash) break; 
        int targetFreq = cMajorGamma[isUp ? indicesUp[i] : indicesDown[i]];
        ledcWriteTone(PIN_BUZZER, targetFreq);
        vTaskDelay(pdMS_TO_TICKS(180)); 
    }
    ledcWriteTone(PIN_BUZZER, 0);
}

void refreshSpikeFactor() {
    struct tm timeinfo;
    if (!getLocalTime(&timeinfo)) {
        return;
    }
    float hour = timeinfo.tm_hour;

    // spike at night
    spikeFactor = 20. - 19. * pow(sin(hour * PI / 24.), 2.);
}

void performHourlyAction() {
    ledcWriteTone(PIN_BUZZER, 2048);
    delay(160); 
    ledcWriteTone(PIN_BUZZER, 0);
    delay(80); 
    ledcWriteTone(PIN_BUZZER, 2048);
    delay(80); 
    ledcWriteTone(PIN_BUZZER, 0);
    LOG_PRINTLN("hourly action fired!");
}


// --- Web Server Setup ---
void setupWebServer() {
    server.on("/api/ips", HTTP_POST, []() {
        if (prepareForFlash) {
            server.send(503, "text/plain", "System is locked for flashing.");
            return;
        }
        
        if (!server.hasArg("plain")) {
            server.send(400, "text/plain", "Body not received");
            return;
        }

        JsonDocument doc; 
        DeserializationError error = deserializeJson(doc, server.arg("plain"));
        
        if (error || !doc["ips"].is<JsonArray>()) {
            server.send(400, "text/plain", "Invalid JSON format.");
            return;
        }

        JsonArray newIps = doc["ips"];
        
        xSemaphoreTake(configMutex, portMAX_DELAY);
        coreServices.clear();
        serviceStatus.clear();
        
        int validIps = 0;
        for(size_t i = 0; i < newIps.size(); i++) {
            String ipStr = newIps[i].as<String>();
            IPAddress ip;
            if (ip.fromString(ipStr)) {
                coreServices.push_back(ip);
                serviceStatus.push_back(false);
                prefs.putString(("ip" + String(validIps)).c_str(), ipStr);
                validIps++;
            }
        }
        prefs.putInt("num_ips", validIps);
        initialScanComplete = false;
        xSemaphoreGive(configMutex);

        server.send(200, "application/json", "{\"status\":\"success\", \"loaded\":" + String(validIps) + "}");
        playStatusChord(true);
    });
    
    server.on("/api/brick", HTTP_POST, []() {
        prepareForFlash = true;
        server.send(200, "application/json", "{\"status\":\"flash_mode_active\", \"message\":\"Hardware suspended. Ready for firmware upload.\"}");
        playStatusChord(true);
    });

    server.on("/api/gamma", HTTP_POST, []() {
        for (int i=0; i < LOGICAL_STEPS; i++) {
            showProgress(i);
            vTaskDelay(pdMS_TO_TICKS(120));
        }
        server.send(200, "application/json", "{\"status\":\"success\", \"message\":\"Hope you had some fun!.\"}");
    });

    server.on("/api/hourly", HTTP_POST, []() {
        performHourlyAction();
        server.send(200, "application/json", "{\"status\":\"success\", \"message\":\"Hope you had some fun!.\"}");
    });

    server.on("/api/play", HTTP_POST, []() {
        if (!server.hasArg("freq") || !server.hasArg("duration")) {
            server.send(400, "application/json", "{\"status\":\"error\", \"message\":\"Missing 'freq' or 'duration'\"}");
            return;
        }

        int freq = server.arg("freq").toInt();
        int duration = server.arg("duration").toInt();

        if (freq <= 0 || duration <= 0) {
            server.send(400, "application/json", "{\"status\":\"error\", \"message\":\"Values must be greater than 0\"}");
            return;
        }

        if (duration > 1000) {
            duration = 1000;
        }

        beepAsync(freq, duration);
        server.send(200, "application/json", "{\"status\":\"success\", \"message\":\"Hope you had some fun!.\"}");
    });

    server.on("/api/vfdtest", HTTP_POST, []() {
        if (server.hasArg("pin")) {
            String pin = server.arg("pin");
            pin.toLowerCase();
            vfdTestMode = true;
            if (pin == "cs") {
                vfd.setRawPins(false, true, true, true);
                server.send(200, "application/json", "{\"status\":\"ok\",\"low_pin\":\"CS\",\"gpio\":" + String(VFD_CS_PIN) + "}");
            } else if (pin == "rst") {
                vfd.setRawPins(true, false, true, true);
                server.send(200, "application/json", "{\"status\":\"ok\",\"low_pin\":\"RST\",\"gpio\":" + String(VFD_RST_PIN) + "}");
            } else if (pin == "clk") {
                vfd.setRawPins(true, true, false, true);
                server.send(200, "application/json", "{\"status\":\"ok\",\"low_pin\":\"CLK\",\"gpio\":" + String(VFD_CLK_PIN) + "}");
            } else if (pin == "din") {
                vfd.setRawPins(true, true, true, false);
                server.send(200, "application/json", "{\"status\":\"ok\",\"low_pin\":\"DIN\",\"gpio\":" + String(VFD_DIN_PIN) + "}");
            } else {
                server.send(400, "application/json", "{\"status\":\"error\",\"message\":\"Use pin=cs|rst|clk|din\"}");
            }
            return;
        }

        String mode = server.hasArg("mode") ? server.arg("mode") : "normal";
        mode.toLowerCase();

        if (mode == "allon") {
            vfdTestMode = true;
            vfd.begin(0xFF);
            vfd.setAllOn();
            server.send(200, "application/json", "{\"status\":\"ok\",\"mode\":\"allon\"}");
        } else {
            vfd.begin();
            vfdTestMode = false;
            server.send(200, "application/json", "{\"status\":\"ok\",\"mode\":\"normal\"}");
        }
    });

    server.begin();
}

// --- FreeRTOS Tasks ---
void serverTask(void *pvParameters) {
    for (;;) {
        server.handleClient();
        vTaskDelay(pdMS_TO_TICKS(10)); 
    }
}

void pingTask(void *pvParameters) {
    size_t currentIndex = 0;

    for (;;) {
        if (prepareForFlash) vTaskSuspend(NULL); 

        if (isBroken) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        if (WiFi.status() == WL_CONNECTED) {
            IPAddress targetIp;
            bool skip = false;
            
            xSemaphoreTake(configMutex, portMAX_DELAY);
            if (coreServices.empty()) {
                skip = true;
            } else {
                if (currentIndex >= coreServices.size()) currentIndex = 0;
                targetIp = coreServices[currentIndex];
            }
            xSemaphoreGive(configMutex);

            if (skip) {
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }

            bool isUp = Ping.ping(targetIp, 1); 
            bool triggerChord = false;
            bool chordType = false;
            
            if (!isUp) {
                LOG_PRINTF("Service %u down\n", currentIndex);
            }

            xSemaphoreTake(configMutex, portMAX_DELAY);
            if (!coreServices.empty() && currentIndex < coreServices.size() && coreServices[currentIndex] == targetIp) {
                if (isUp != serviceStatus[currentIndex]) {
                    serviceStatus[currentIndex] = isUp;
                    if (initialScanComplete) {
                        triggerChord = true;
                        chordType = isUp;
                    }
                }
                currentIndex++;
                if (currentIndex >= coreServices.size()) {
                    currentIndex = 0;
                    if (!initialScanComplete) initialScanComplete = true; 
                }
            } else {
                currentIndex = 0; 
            }
            xSemaphoreGive(configMutex);

            if (triggerChord) {
                playStatusChord(chordType);
                isAnyDown = !chordType;
            }
            vTaskDelay(pdMS_TO_TICKS(1000)); 
        } else {
            vTaskDelay(pdMS_TO_TICKS(5000));
        }
    }
}

void ledDrawServices(int serviceCount, uint32_t* failColors) {
    strip.clear();
    if (serviceCount > 0) {
        int gapSize = 2; 
        int totalGaps = serviceCount - 1;
        int sectionSize = (NUM_PIXELS - (totalGaps * gapSize)) / serviceCount;
        
        if (sectionSize < 1) { 
            sectionSize = 1; 
            gapSize = 1; 
        }

        int currentPixel = 0;
        for (int i = 0; i < serviceCount; i++) {
            for (int p = 0; p < sectionSize && currentPixel < NUM_PIXELS; p++) {
                strip.setPixelColor(NUM_PIXELS - currentPixel - 1, failColors[i]);
                currentPixel++;
            }
            currentPixel += gapSize;
        }
    }
}

float smoothTemp = -100;

void ledDrawSecond() {
    uint8_t baseR, baseG, baseB;
    getTemperatureRGB(currentTemp - 7, baseR, baseG, baseB);

    // 1. Calculate fractional seconds for smooth movement
    static int lastSec = -1;
    static uint32_t lastSecMillis = 0;

    // Detect exactly when the second ticks over to sync our sub-second timer
    if (currentSec != lastSec) {
        lastSec = currentSec;
        lastSecMillis = millis();
    }

    // Calculate milliseconds since the second started (cap at 999 just in case of lag)
    uint32_t msOffset = millis() - lastSecMillis;
    if (msOffset > 999) msOffset = 999;

    // exactSec goes smoothly from 0.000 to 59.999
    float exactSec = currentSec + (msOffset / 1000.0);

    // 2. Map time to a floating-point pixel position
    // We divide by 60.0 now because continuous time spans a full 60 seconds
    float exactPos = (NUM_PIXELS - 1) - (exactSec * (NUM_PIXELS - 1) / 60.0);

    // Determine the two adjacent integer pixels we are cross-fading between
    int pos0 = (int)exactPos; // The pixel below
    int pos1 = pos0 + 1;      // The pixel above

    // Calculate how heavily to weight the upper pixel (0.0 to 1.0)
    float fraction = exactPos - pos0; 
    
    // Safety clamp for the edge
    if (pos1 >= NUM_PIXELS) pos1 = NUM_PIXELS - 1;

    // Weighting inverted for reverse movement
    float weight0 = 1.0 - fraction;
    float weight1 = fraction;

    // 3. Additive Blending Lambda: Adds the indicator color ON TOP of the background wave
    auto blendPixel = [&](int pos, float weight) {
        // If the pixel is "too far" (contributes less than 5% brightness), skip it entirely
        if (weight < 0.05) return; 

        // Fetch whatever the background wave just drew here
        uint32_t bg = strip.getPixelColor(pos);
        uint8_t bgR = (bg >> 16) & 0xFF;
        uint8_t bgG = (bg >> 8)  & 0xFF;
        uint8_t bgB = bg         & 0xFF;

        // Add the scaled temperature color, capped at 255
        uint8_t outR = min(255, (int)(bgR + (baseR * weight)));
        uint8_t outG = min(255, (int)(bgG + (baseG * weight)));
        uint8_t outB = min(255, (int)(bgB + (baseB * weight)));

        strip.setPixelColor(pos, strip.Color(outR, outG, outB));
    };

    // Draw the two blended pixels
    blendPixel(pos0, weight0);
    blendPixel(pos1, weight1);
}

void ledDrawTemperature() {
    if (currentTemp < 0) {
        return;
    }

    if (smoothTemp < 0.0) {
        smoothTemp = currentTemp; 
    } 

    // Adjust the 0.01 multiplier if you want the scrolling to lag/catch up faster.
    smoothTemp += (currentTemp - smoothTemp) * 0.001; 

    float viewportWidthCelsius = 0.25; 

    float cameraLeftEdgeTemp = smoothTemp - (viewportWidthCelsius / 2.0);
    float degreesPerPixel = viewportWidthCelsius / (float)NUM_PIXELS;

    // Wave frequencies in Temperature Space (Radians per Degree Celsius)
    float onFreq = 47.;     


    for (int i = 0; i < NUM_PIXELS; i++) {
        
        // x = the absolute coordinate on the infinite Celsius canvas
        float x = cameraLeftEdgeTemp + ((float)i * degreesPerPixel);

        // 1. Fetch the permanent color painted at x
        uint8_t baseR, baseG, baseB;
        getTemperatureRGB(x, baseR, baseG, baseB);

        // 2. Evaluate the permanent waves molded into x
        // --- ON STATE LOGIC ---
        float sinVal = sin(x * onFreq);
        float cosVal = cos(x * onFreq);
        float valOn = (sinVal/(1. + spikeFactor * cosVal * cosVal)) - 0.95; 
        if (valOn > 1.0) valOn = 1.0;
        if (valOn < -1.0) valOn = -1.0;  
        float finalBrightness = (valOn + 1.0) / 2.0; 
        finalBrightness *= 0.66;

        float finalR = (baseR * finalBrightness);
        float finalG = (baseG * finalBrightness);
        float finalB = (baseB * finalBrightness);

        if (finalR > 255) finalR = 255;
        if (finalG > 255) finalG = 255;
        if (finalB > 255) finalB = 255;

        strip.setPixelColor(i, strip.Color((uint8_t)finalR, (uint8_t)finalG, (uint8_t)finalB));
    }

    

}

void ledTask(void *pvParameters) {

    float phase = 0.0;
    uint32_t failColors[NUM_PIXELS];


    for (;;) {
        if (prepareForFlash) vTaskSuspend(NULL); 

        if (isBroken) {
            strip.fill(strip.Color(255, 0, 0)); 
            strip.show();
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        bool allUp = true;
        bool initComplete = false;
        int serviceCount = 0;

        xSemaphoreTake(configMutex, portMAX_DELAY);
        initComplete = initialScanComplete;
        serviceCount = serviceStatus.size();
        for(int i = 0; i < serviceCount && i < NUM_PIXELS; i++) {
            failColors[i] = serviceStatus[i] ? strip.Color(0, 255, 0) : strip.Color(255, 0, 0);
            if(!serviceStatus[i]) allUp = false;
        }
        if (serviceCount == 0) allUp = true;
        xSemaphoreGive(configMutex);

        if (!initComplete && serviceCount > 0) allUp = false; 

        if (allUp) {
            ledDrawTemperature();
            ledDrawSecond();
            strip.show();
            vTaskDelay(pdMS_TO_TICKS(33)); 
        } else {
            ledDrawServices(serviceCount, failColors);
            ledDrawSecond();
            strip.show();
            vTaskDelay(pdMS_TO_TICKS(200)); 
        }    
    }
}

bool isMotorPanic() {
    return isBroken || isAnyDown;
}

void motorRegularOrPanicWait(int regularWaitMs) {
    int waitChunkMs = 500;
    //  check for panic during the wait
    int chunkCount = regularWaitMs / waitChunkMs;
    vTaskDelay(pdMS_TO_TICKS(waitChunkMs));
    while (chunkCount --> 0 && !isMotorPanic()) {
        vTaskDelay(pdMS_TO_TICKS(waitChunkMs));
    }
    
}

void motorRotate(MotorRotate mode) {
    if (mode == ROTATE_LEFT) {
        digitalWrite(PIN_RIGHT, LOW); digitalWrite(PIN_LEFT, HIGH); 
    } else if (mode == ROTATE_RIGHT) {
        digitalWrite(PIN_RIGHT, HIGH); digitalWrite(PIN_LEFT, LOW); 
    } else {
        digitalWrite(PIN_RIGHT, LOW); digitalWrite(PIN_LEFT, LOW); 
    }
}

void displayTemperature(float temperature) {
    char buf[9];
    if (temperature < -50.0f) {
        snprintf(buf, sizeof(buf), " --.-%cC ", VfdDisplay::CHAR_DEGREE);
    } else {
        snprintf(buf, sizeof(buf), "%5.1f%cC ", temperature, VfdDisplay::CHAR_DEGREE);
    }
    vfd.print(buf);
}

void displayHumidity(float humidity) {
    char buf[9];
    snprintf(buf, sizeof(buf), "%6.1f%% ", humidity);
    vfd.print(buf);
}

void displayTime(int hours, int minutes, int seconds) {
    char buf[9];
    snprintf(buf, sizeof(buf), "%02d:%02d:%02d", hours, minutes, seconds);
    vfd.print(buf);
}

void displayServiceDown(const IPAddress& ip) {
    char buf[16];
    snprintf(buf, sizeof(buf), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
    if (strlen(buf) <= VfdDisplay::DIGITS) {
        vfd.print(buf);
        return;
    }

    snprintf(buf, sizeof(buf), ".%u.%u.%u", ip[1], ip[2], ip[3]);
    if (strlen(buf) <= VfdDisplay::DIGITS) {
        vfd.print(buf);
        return;
    }

    snprintf(buf, sizeof(buf), ".%u.%u", ip[2], ip[3]);
    vfd.print(buf);
}

void displayTask(void *pvParameters) {
    struct tm timeinfo;
    std::vector<IPAddress> downServices;

    for (;;) {
        if (prepareForFlash) {
            vfd.print("FLASHING");
            vTaskSuspend(NULL);
        }

        if (vfdTestMode) {
            vTaskDelay(pdMS_TO_TICKS(250));
            continue;
        }

        if (isBroken) {
            vfd.print(" ERROR  ");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        bool hasTime = getLocalTime(&timeinfo);
        if (hasTime) {
            currentSec = timeinfo.tm_sec;
        }

        downServices.clear();
        xSemaphoreTake(configMutex, portMAX_DELAY);
        if (initialScanComplete) {
            for (size_t i = 0; i < coreServices.size() && i < serviceStatus.size(); i++) {
                if (!serviceStatus[i]) {
                    downServices.push_back(coreServices[i]);
                }
            }
        }
        xSemaphoreGive(configMutex);

        if (!downServices.empty()) {
            size_t idx = (millis() / 2000) % downServices.size();
            displayServiceDown(downServices[idx]);
            vTaskDelay(pdMS_TO_TICKS(250));
            continue;
        }

        if (!hasTime) {
            Serial.println("Failed to obtain time");
            vfd.print("NO TIME ");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        int hours = timeinfo.tm_hour;
        int minutes = timeinfo.tm_min;
        int slice = currentSec % 30;

        if (slice >= 8 && slice <= 10) {
            displayTemperature(currentTemp);
        } else if (slice >= 19 && slice <= 21) {
            displayHumidity(currentHumidity);
        } else {
            displayTime(hours, minutes, currentSec);
        }

        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

void motorTask(void *pvParameters) {
    MotorState currentState = STATE_DUMMY; 
    MotorState incomingState;
  
    for (;;) {
        if (prepareForFlash) vTaskSuspend(NULL); 

        motorRotate(ROTATE_LEFT);
        vTaskDelay(pdMS_TO_TICKS(26000));
        motorRotate(ROTATE_IDLE);
        vTaskDelay(pdMS_TO_TICKS(120000));

        motorRotate(ROTATE_RIGHT);
        vTaskDelay(pdMS_TO_TICKS(26000));
        motorRotate(ROTATE_IDLE);
        vTaskDelay(pdMS_TO_TICKS(120000));
    }
}

void otaTask(void *pvParameters) {
    for (;;) {
        if (WiFi.status() == WL_CONNECTED) {
            ArduinoOTA.handle();
        }
        vTaskDelay(pdMS_TO_TICKS(1000)); 
    }
}

void hourlyTask(void *pvParameters) {
  vTaskDelay(10000 / portTICK_PERIOD_MS);
  refreshSpikeFactor();
  for(;;) {
    struct tm timeinfo;
    
    if (!getLocalTime(&timeinfo)) {
      vTaskDelay(1000 / portTICK_PERIOD_MS);
      LOG_PRINTLN("HA: Can't get time on tick");
      continue;
    }

    uint32_t seconds_until_next = ((59 - timeinfo.tm_min) * 60) + (60 - timeinfo.tm_sec);

    if (timeinfo.tm_min == 0 &&  timeinfo.tm_sec == 0) {
      performHourlyAction();
      refreshSpikeFactor();
      vTaskDelay(2000 / portTICK_PERIOD_MS); 
    } else {
      uint32_t sleep_time_ms = 20; 
      
      if (seconds_until_next > 180) {
        seconds_until_next = 180;
      }

      if (seconds_until_next > 2) {
        sleep_time_ms = (seconds_until_next - 2) * 1000;
      }
      
      vTaskDelay(sleep_time_ms / portTICK_PERIOD_MS);
    }
  }
}

// --- Initialization Block ---
void initHardware() {
    Serial.begin(115200);
    strip.begin();
    strip.clear();
    strip.show();

    buzzerTimer = xTimerCreate("BuzzerTimer", pdMS_TO_TICKS(180), pdFALSE, (void *)0, buzzerStopCallback);
    
    pinMode(PIN_RIGHT, OUTPUT);
    pinMode(PIN_LEFT, OUTPUT);

    digitalWrite(PIN_RIGHT, LOW);
    digitalWrite(PIN_LEFT, LOW);
    
    ledcAttach(PIN_BUZZER, 2000, 8); 
    ledcWriteTone(PIN_BUZZER, 0);
    
    pinMode(STATUS_LED, OUTPUT);
    ledOn();

    vfd.begin();
    vfd.print("  BOOT  ");

    showProgress(0);
    
    esp_task_wdt_config_t twdt_config = {
        .timeout_ms = WDT_TIMEOUT_S * 1000,
        .idle_core_mask = 0,
        .trigger_panic = true 
    };
    esp_task_wdt_reconfigure(&twdt_config);
    esp_task_wdt_add(NULL);
    
    vfd.print("HW READY");
    showProgress(1);
}

void initWiFi() {
    vfd.print("WIFI ...");
    WiFi.begin(ssid, wifi_password);
    while (WiFi.status() != WL_CONNECTED) {
        waitProgress(2);
    }
    Serial.printf("\nWiFi Connected. IP: %s\n", WiFi.localIP().toString().c_str());
    TelnetStream.begin();
    esp_task_wdt_reset(); 
    vfd.print("WIFI OK ");
    showProgress(2);
}

void initOTA() {
    vfd.print("OTA INIT");
    ArduinoOTA.setHostname("esp32-rotatotron");
    ArduinoOTA.setPort(1725);
    ArduinoOTA.setPassword(firmware_upload_password); 

    ArduinoOTA.onStart([]() {
        digitalWrite(PIN_RIGHT, LOW);
        digitalWrite(PIN_LEFT, LOW);
        ledcWriteTone(PIN_BUZZER, 0);
        strip.clear();
        strip.show();
        vfd.print("  OTA   ");
        ledOn(); 
        prepareForFlash = true;
        Serial.println("\nOTA Update Started...");
    });
    
    ArduinoOTA.onEnd([]() {
        playStatusChord(true);
        Serial.println("\nOTA Update Finished. Rebooting...");
    });
    
    ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
        Serial.printf("Progress: %u%%\r", (progress / (total / 100)));
    });
    
    ArduinoOTA.onError([](ota_error_t error) {
        Serial.printf("Error[%u]: ", error);
        if (error == OTA_AUTH_ERROR) Serial.println("Auth Failed");
        else if (error == OTA_BEGIN_ERROR) Serial.println("Begin Failed");
        else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
        else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
        else if (error == OTA_END_ERROR) Serial.println("End Failed");
    });

    ArduinoOTA.begin();
    xTaskCreate(otaTask, "OTATask", 4096, NULL, 1, NULL);
    vfd.print("OTA  OK ");
    showProgress(3);
}

void initServices() {
    vfd.print("SERVICES");
    motorStateQueue = xQueueCreate(2, sizeof(MotorState));
    configMutex = xSemaphoreCreateMutex();
    buzzerMutex = xSemaphoreCreateMutex();

    prefs.begin("netconf", false);
    xSemaphoreTake(configMutex, portMAX_DELAY);
    
    int numIps = prefs.getInt("num_ips", 0);
    if (numIps == 0) {
        coreServices.push_back(IPAddress(10, 1, 1, 1));
        coreServices.push_back(IPAddress(10, 1, 1, 8));
        coreServices.push_back(IPAddress(10, 1, 1, 7));
        coreServices.push_back(IPAddress(10, 1, 1, 9));
        serviceStatus.assign(4, false);
    } else {
        for(int i = 0; i < numIps; i++) {
            String savedIp = prefs.getString(("ip" + String(i)).c_str(), "");
            IPAddress ip;
            if (ip.fromString(savedIp)) {
                coreServices.push_back(ip);
                serviceStatus.push_back(false);
            }
        }
    }
    xSemaphoreGive(configMutex);

    sntp_set_sync_interval(900 * 1000);
    configTzTime(TZ_INFO, "pool.ntp.org", "time.nist.gov");
    struct tm timeinfo;
    LOG_PRINTLN("Waiting for NTP sync");
    vfd.print("NTP SYNC");
    while (!getLocalTime(&timeinfo)) {
        waitProgress(4);
    }

    esp_task_wdt_reset();
    vfd.print("NTP  OK ");
    showProgress(4);
}

void initSensors() {
    vfd.print("BME INIT");
    SPI.begin(BME_SCK, BME_MISO, BME_MOSI, BME_CS);
    if (!bme.begin()) {
        vfd.print("BME FAIL");
        playStatusChord(false);
        delay(500); 
        while(true) {
            waitProgress(5);
        }
    }

    bme.setTemperatureOversampling(BME680_OS_8X);
    bme.setHumidityOversampling(BME680_OS_2X);
    bme.setPressureOversampling(BME680_OS_4X);
    bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
    bme.setGasHeater(320, 150); 
    vfd.print("BME  OK ");
    showProgress(5);
}

void initTasks() {
    vfd.print("STARTING");
    xTaskCreate(motorTask,   "MotorTask",    2048, NULL, 1, NULL);
    xTaskCreate(pingTask,    "PingTask",     4096, NULL, 1, NULL);
    xTaskCreate(ledTask,     "LEDTask",      4096, NULL, 1, NULL);
    xTaskCreate(serverTask,  "ServerTask",   4096, NULL, 1, NULL);
    xTaskCreate(hourlyTask,  "HourlyTask",   4096, NULL, 1, NULL);

    ledOn();
    esp_task_wdt_reset();
    showProgress(7);
    
    setupWebServer();
    vfd.print(" READY  ");
    showProgress(8);
    xTaskCreate(displayTask, "DisplayTask",  4096, NULL, 1, NULL);
}

// --- Main Setup ---
void setup() {
    initHardware();
    initWiFi();
    initOTA();

    prebakeLUT();
    initServices();
    initSensors();
    initTasks();
}

// --- Main Loop ---
void loop() {
    if (prepareForFlash) {
        static bool shutdownComplete = false;
        if (!shutdownComplete) {
            vTaskDelay(pdMS_TO_TICKS(300)); 
            
            digitalWrite(PIN_RIGHT, LOW);
            digitalWrite(PIN_LEFT, LOW);
            ledcWriteTone(PIN_BUZZER, 0);
            
            strip.clear();
            strip.show();
            
            ledOn(); 
            
            shutdownComplete = true;
            Serial.println("System Locked. Hardware secured. Ready for Flash.");
        }
        
        esp_task_wdt_reset();
        vTaskDelay(pdMS_TO_TICKS(1000));
        return;
    }

    ledOn();
    bool isWifiConnected = (WiFi.status() == WL_CONNECTED);

    if(! isWifiConnected) {
        isBroken = true;
    } else if (!bme.performReading()) {
        isBroken = true;
    } else {
        isBroken =  bme.temperature < 1;
    }

    if (isBroken != wasBroken) {
        wasBroken = isBroken;
        playStatusChord(!isBroken);
    }

    if (isBroken) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        return;
    }

    currentTemp = bme.temperature;
    currentHumidity = bme.humidity;


    if (millis() > 60000) {
        String tags = "|#family:esp32";
        char packet[512];
        
        snprintf(packet, sizeof(packet), 
                "esp32.rotatotron.wifi_rssi:%d|g%s\n"
                "esp32.cycle:%lu|g%s\n"
                "esp32.uptime:%.4f|g%s\n"
                "esp32.temperature:%.4f|g%s\n"
                "esp32.humidity:%.4f|g%s\n"
                "esp32.pressure:%.4f|g%s\n"
                "esp32.gas:%.4f|g%s",
                abs(WiFi.RSSI()), tags.c_str(),
                ++cycle, tags.c_str(),
                log(cycle) * 10000.0, tags.c_str(),
                bme.temperature, tags.c_str(),
                bme.humidity, tags.c_str(),
                bme.pressure / 133.322, tags.c_str(),
                bme.gas_resistance / 1000.0, tags.c_str());

        udp.beginPacket(statsd_ip, statsd_port);
        udp.print(packet);
        udp.endPacket();
    }
    
    ledOff();
    LOG_PRINTF("tick %lu temp: %f\n", cycle, bme.temperature);
    esp_task_wdt_reset(); 
 
    vTaskDelay(pdMS_TO_TICKS(3000)); 
}