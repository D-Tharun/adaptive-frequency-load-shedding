/*
 * Adaptive Under-Frequency Load Shedding (AUFLS) - Supervisory Controller Firmware
 * Course: 21ECC301P / Microprocessor, Microcontroller, and Interfacing Techniques
 * Authors: J VISHVA (RA2411004020107) & THARUN D (RA2411004020112)
 * Institution: SRM Institute of Science and Technology, Ramapuram Campus, Chennai
 * Source: Listing 7.3 of Adaptive Frequency Load Shedding Comprehensive Report
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// Pin Allocations
#define PIN_OPTO_INPUT   18  // H11D1 Optocoupler Zero-Crossing Pulse
#define PIN_RELAY_STAGE1 26  // Stage 1 Non-Critical Deferrable Load
#define PIN_RELAY_STAGE2 27  // Stage 2 Semi-Critical Flexible Load
#define PIN_RELAY_STAGE3 14  // Stage 3 Emergency Auxiliary Load
#define PIN_LED_STAGE1   32  // Red Trip LED 1
#define PIN_LED_STAGE2   33  // Red Trip LED 2
#define PIN_LED_STAGE3   15  // Red Trip LED 3

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// Volatile ISR Timing Variables
volatile uint32_t lastEdgeTime = 0;
volatile uint32_t periodMicros = 20000; // Nominal 50.0 Hz = 20,000 us
volatile bool newSampleReady = false;

// Filter and Telemetry Buffers
#define WINDOW_SIZE 5
float freqHistory[WINDOW_SIZE] = {50.0, 50.0, 50.0, 50.0, 50.0};
int historyIndex = 0;
float currentFreq = 50.0;
float currentROCOF = 0.0;
uint32_t lastROCOFCalcTime = 0;
uint32_t restoreTimerStart = 0;
bool stage1Tripped = false, stage2Tripped = false, stage3Tripped = false;

// Hardware Zero-Crossing Interrupt Service Routine
void IRAM_ATTR opto_zero_crossing_isr() {
    uint32_t now = micros();
    uint32_t delta = now - lastEdgeTime;
    if (delta >= 15000 && delta <= 25000) { // Valid period window [40 Hz - 66.6 Hz]
        periodMicros = delta;
        newSampleReady = true;
    }
    lastEdgeTime = now;
}

void setup() {
    Serial.begin(115200);
    Wire.begin(21, 22); // SDA=21, SCL=22

    pinMode(PIN_OPTO_INPUT, INPUT_PULLUP);
    pinMode(PIN_RELAY_STAGE1, OUTPUT);
    pinMode(PIN_RELAY_STAGE2, OUTPUT);
    pinMode(PIN_RELAY_STAGE3, OUTPUT);
    pinMode(PIN_LED_STAGE1, OUTPUT);
    pinMode(PIN_LED_STAGE2, OUTPUT);
    pinMode(PIN_LED_STAGE3, OUTPUT);

    // Relays Active-LOW: Initialize HIGH (De-energized = Feeder Online)
    digitalWrite(PIN_RELAY_STAGE1, HIGH);
    digitalWrite(PIN_RELAY_STAGE2, HIGH);
    digitalWrite(PIN_RELAY_STAGE3, HIGH);
    digitalWrite(PIN_LED_STAGE1, LOW);
    digitalWrite(PIN_LED_STAGE2, LOW);
    digitalWrite(PIN_LED_STAGE3, LOW);

    attachInterrupt(digitalPinToInterrupt(PIN_OPTO_INPUT), opto_zero_crossing_isr, FALLING);

    display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(10, 20);
    display.print("ADAPTIVE UFLS v3.2");
    display.setCursor(10, 35);
    display.print("SRM ECE 21ECC301P");
    display.display();
    delay(1500);
}

void loop() {
    // Step 1: Ingest Zero-Crossing Measurements & Median Filter
    if (newSampleReady) {
        newSampleReady = false;
        float rawFreq = 1000000.0f / (float)periodMicros;
        freqHistory[historyIndex] = rawFreq;
        historyIndex = (historyIndex + 1) % WINDOW_SIZE;

        // Compute 5-point median
        float temp[WINDOW_SIZE];
        memcpy(temp, freqHistory, sizeof(temp));
        for (int i = 0; i < WINDOW_SIZE - 1; i++) {
            for (int j = i + 1; j < WINDOW_SIZE; j++) {
                if (temp[i] > temp[j]) {
                    float s = temp[i];
                    temp[i] = temp[j];
                    temp[j] = s;
                }
            }
        }
        currentFreq = temp[WINDOW_SIZE / 2];
    }

    // Step 2: Compute ROCOF over 100 ms Sliding Window
    uint32_t nowMs = millis();
    if (nowMs - lastROCOFCalcTime >= 100) {
        static float lastF = 50.0;
        currentROCOF = (currentFreq - lastF) / ((nowMs - lastROCOFCalcTime) / 1000.0f);
        lastF = currentFreq;
        lastROCOFCalcTime = nowMs;

        // Step 3: Composite Priority Shedding Decision Logic
        if (currentFreq <= 48.50 || currentROCOF < -1.50) {
            stage1Tripped = stage2Tripped = stage3Tripped = true;
        } else if (currentFreq <= 49.00 || currentROCOF < -1.00) {
            stage1Tripped = stage2Tripped = true;
        } else if (currentFreq <= 49.50 || currentROCOF < -0.50) {
            stage1Tripped = true;
        }

        // Step 4: Anti-Chattering Hysteresis Restoration (15.0 s deadband)
        if (currentFreq >= 49.80 && currentROCOF >= 0.0) {
            if (restoreTimerStart == 0) restoreTimerStart = nowMs;
            if (nowMs - restoreTimerStart >= 15000) {
                stage1Tripped = stage2Tripped = stage3Tripped = false;
                restoreTimerStart = 0;
            }
        } else {
            restoreTimerStart = 0;
        }

        // Step 5: Actuate Physical Relays & Indicators
        digitalWrite(PIN_RELAY_STAGE1, stage1Tripped ? LOW : HIGH);
        digitalWrite(PIN_RELAY_STAGE2, stage2Tripped ? LOW : HIGH);
        digitalWrite(PIN_RELAY_STAGE3, stage3Tripped ? LOW : HIGH);
        digitalWrite(PIN_LED_STAGE1, stage1Tripped ? HIGH : LOW);
        digitalWrite(PIN_LED_STAGE2, stage2Tripped ? HIGH : LOW);
        digitalWrite(PIN_LED_STAGE3, stage3Tripped ? HIGH : LOW);

        // Step 6: Render Local OLED Display Diagnostics
        display.clearDisplay();
        display.setCursor(0, 0);
        display.printf("F: %5.2f Hz ROCOF:%+4.1f", currentFreq, currentROCOF);
        display.drawLine(0, 11, 127, 11, SSD1306_WHITE);
        display.setCursor(0, 16);
        display.printf("S1 (Def): %s", stage1Tripped ? "TRIPPED" : "ONLINE ");
        display.setCursor(0, 28);
        display.printf("S2 (Flx): %s", stage2Tripped ? "TRIPPED" : "ONLINE ");
        display.setCursor(0, 40);
        display.printf("S3 (Aux): %s", stage3Tripped ? "TRIPPED" : "ONLINE ");
        display.setCursor(0, 52);
        display.print("CRIT: 100% ONLINE [LOCK]");
        display.display();

        // Step 7: Stream UART Telemetry Packet to Python Ground Station
        Serial.printf("$UFLS,%.2f,%.2f,%d,%d,%d,1,%s*\n",
            currentFreq, currentROCOF,
            !stage1Tripped, !stage2Tripped, !stage3Tripped,
            stage3Tripped ? "EMERGENCY" : (stage1Tripped ? "DEFICIT" : "NORMAL"));
    }
}
