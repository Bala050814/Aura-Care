#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include "MAX30105.h"
#include "heartRate.h"

// WiFi credentials
char ssid[] = "test";
char pass[] = "Y12345678";

// Blynk Auth Token
char auth[] = "8xQZ9KmP3vL2nX7yW5tR4bN6jH1gF0sA";

// GSM Module (SIM800L) - Using HardwareSerial
#define GSM_RX 16
#define GSM_TX 17
HardwareSerial gsmSerial(2);

// Emergency contact number
const char* emergencyNumber = "+91934567890";

// Virtual Pins for Blynk
#define VPIN_HEARTRATE V0
#define VPIN_SPO2 V1
#define VPIN_TEMP V2
#define VPIN_FALL_STATUS V3
#define VPIN_ALERT V4

// Sensors
MAX30105 particleSensor;
Adafruit_MPU6050 mpu;

// Heart rate calculation
const byte RATE_SIZE = 4;
byte rates[RATE_SIZE];
byte rateSpot = 0;
long lastBeat = 0;
float beatsPerMinute;
int beatAvg;

// SPO2 calculation variables
double avered = 0;
double aveir = 0;
double sumirrms = 0;
double sumredrms = 0;
int spo2 = 0;
double SpO2 = 0;
double ESpO2 = 90.0;
double FSpO2 = 0.7;
double frate = 0.95;
int i = 0;

// Fall detection variables
float accelMagnitude;
bool fallDetected = false;
unsigned long fallDetectTime = 0;
const unsigned long fallConfirmDelay = 3000;
bool alertSent = false;

// Heart attack detection
bool heartAttackDetected = false;
unsigned long lastHeartRateCheck = 0;
const unsigned long heartRateCheckInterval = 5000;
int consecutiveAbnormalReadings = 0;

// Timing variables
unsigned long lastBlynkUpdate = 0;
const unsigned long blynkUpdateInterval = 2000;
unsigned long lastSensorRead = 0;
const unsigned long sensorReadInterval = 100;
unsigned long lastGSMCheck = 0;
const unsigned long gsmCheckInterval = 30000;

// System status
bool gsmReady = false;
bool sensorsReady = false;
bool wifiConnected = false;
int sensorErrorCount = 0;
const int maxSensorErrors = 10;

// Data validity flags
bool validHeartRate = false;
bool validSpO2 = false;

void setup() {
  Serial.begin(115200);
  Serial.println("Health Monitor Initializing...");

  // Initialize I2C
  Wire.begin(21, 22);
  
  // Initialize MAX30105 sensor
  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("MAX30105 not found!");
    sensorsReady = false;
  } else {
    Serial.println("MAX30105 initialized");
    particleSensor.setup();
    particleSensor.setPulseAmplitudeRed(0x0A);
    particleSensor.setPulseAmplitudeGreen(0);
    sensorsReady = true;
  }

  // Initialize MPU6050
  if (!mpu.begin()) {
    Serial.println("MPU6050 not found!");
    sensorsReady = false;
  } else {
    Serial.println("MPU6050 initialized");
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    sensorsReady = true;
  }

  // Initialize GSM module
  gsmSerial.begin(9600, SERIAL_8N1, GSM_RX, GSM_TX);
  initGSM();

  // Connect to WiFi and Blynk
  connectWiFi();
  
  Serial.println("Setup complete!");
}

void loop() {
  unsigned long currentMillis = millis();

  // Run Blynk if connected
  if (wifiConnected) {
    Blynk.run();
  }

  // Read sensors at regular intervals
  if (currentMillis - lastSensorRead >= sensorReadInterval) {
    lastSensorRead = currentMillis;
    readSensors();
  }

  // Update Blynk at regular intervals
  if (wifiConnected && (currentMillis - lastBlynkUpdate >= blynkUpdateInterval)) {
    lastBlynkUpdate = currentMillis;
    updateBlynk();
  }

  // Check heart rate for abnormalities
  if (currentMillis - lastHeartRateCheck >= heartRateCheckInterval) {
    lastHeartRateCheck = currentMillis;
    checkHeartAttack();
  }

  // Check GSM connection periodically
  if (currentMillis - lastGSMCheck >= gsmCheckInterval) {
    lastGSMCheck = currentMillis;
    if (!gsmReady) {
      initGSM();
    }
  }

  // Handle fall detection confirmation
  if (fallDetected && !alertSent) {
    if (currentMillis - fallDetectTime >= fallConfirmDelay) {
      sendFallAlert();
      alertSent = true;
    }
  }

  // Handle heart attack alert
  if (heartAttackDetected && !alertSent) {
    sendHeartAttackAlert();
    alertSent = true;
  }

  // Reset alert flag if conditions normalize
  if (alertSent && !fallDetected && !heartAttackDetected) {
    delay(10000);
    alertSent = false;
  }
}

void connectWiFi() {
  Serial.print("Connecting to WiFi");
  WiFi.begin(ssid, pass);
  
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 20) {
    delay(500);
    Serial.print(".");
    attempts++;
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi connected");
    wifiConnected = true;
    Blynk.config(auth);
    Blynk.connect();
  } else {
    Serial.println("\nWiFi connection failed");
    wifiConnected = false;
  }
}

void initGSM() {
  Serial.println("Initializing GSM...");
  
  gsmSerial.println("AT");
  delay(1000);
  if (waitForResponse("OK", 2000)) {
    Serial.println("GSM module responding");
    
    gsmSerial.println("AT+CMGF=1");
    delay(1000);
    
    if (waitForResponse("OK", 2000)) {
      Serial.println("GSM ready for SMS");
      gsmReady = true;
    }
  } else {
    Serial.println("GSM module not responding");
    gsmReady = false;
  }
}

bool waitForResponse(String expected, unsigned long timeout) {
  unsigned long startTime = millis();
  String response = "";
  
  while (millis() - startTime < timeout) {
    if (gsmSerial.available()) {
      char c = gsmSerial.read();
      response += c;
      if (response.indexOf(expected) != -1) {
        return true;
      }
    }
  }
  return false;
}

void readSensors() {
  // Read heart rate and SpO2
  long irValue = particleSensor.getIR();
  
  if (irValue > 50000) {
    // Valid finger detection
    if (checkForBeat(irValue)) {
      long delta = millis() - lastBeat;
      lastBeat = millis();
      
      beatsPerMinitude = 60 / (delta / 1000.0);
      
      if (beatsPerMinute < 255 && beatsPerMinute > 20) {
        rates[rateSpot++] = (byte)beatsPerMinute;
        rateSpot %= RATE_SIZE;
        
        beatAvg = 0;
        for (byte x = 0; x < RATE_SIZE; x++) {
          beatAvg += rates[x];
        }
        beatAvg /= RATE_SIZE;
        validHeartRate = true;
      }
    }
    
    // Calculate SpO2
    uint32_t red = particleSensor.getRed();
    uint32_t ir = particleSensor.getIR();
    
    if (red > 10000 && ir > 10000) {
      avered += red;
      aveir += ir;
      
      if (i == 100) {
        avered = avered / 100.0;
        aveir = aveir / 100.0;
        
        double R = (avered / aveir);
        SpO2 = -45.060 * R * R + 30.354 * R + 94.845;
        
        if (SpO2 >= 70 && SpO2 <= 100) {
          spo2 = (int)SpO2;
          validSpO2 = true;
        }
        
        avered = 0;
        aveir = 0;
        i = 0;
      }
      i++;
    }
    sensorErrorCount = 0;
  } else {
    validHeartRate = false;
    sensorErrorCount++;
    
    if (sensorErrorCount > maxSensorErrors) {
      Serial.println("Sensor placement issue - please adjust device");
    }
  }
  
  // Read accelerometer for fall detection
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  
  // Calculate acceleration magnitude
  accelMagnitude = sqrt(a.acceleration.x * a.acceleration.x + 
                        a.acceleration.y * a.acceleration.y + 
                        a.acceleration.z * a.acceleration.z);
  
  // Fall detection: sudden drop (low G) or high impact
  if (accelMagnitude < 2.0 || accelMagnitude > 25.0) {
    if (!fallDetected) {
      fallDetected = true;
      fallDetectTime = millis();
      Serial.println("Potential fall detected!");
    }
  } else {
    // Reset fall detection if movement normalizes
    if (fallDetected && (millis() - fallDetectTime > 1000) && (millis() - fallDetectTime < fallConfirmDelay)) {
      fallDetected = false;
      Serial.println("False alarm - movement normalized");
    }
  }
}

void checkHeartAttack() {
  if (!validHeartRate) {
    return;
  }
  
  // Abnormal heart rate conditions
  bool isAbnormal = false;
  String condition = "";
  
  if (beatAvg > 120) {
    isAbnormal = true;
    condition = "Tachycardia";
  } else if (beatAvg < 50 && beatAvg > 0) {
    isAbnormal = true;
    condition = "Bradycardia";
  } else if (beatAvg == 0) {
    isAbnormal = true;
    condition = "No pulse detected";
  }
  
  // Check SpO2 levels
  if (validSpO2 && spo2 < 90) {
    isAbnormal = true;
    condition += " + Low SpO2";
  }
  
  if (isAbnormal) {
    consecutiveAbnormalReadings++;
    Serial.print("Abnormal reading detected: ");
    Serial.println(condition);
    
    if (consecutiveAbnormalReadings >= 3) {
      heartAttackDetected = true;
      Serial.println("CRITICAL: Possible cardiac event!");
    }
  } else {
    consecutiveAbnormalReadings = 0;
    heartAttackDetected = false;
  }
}

void updateBlynk() {
  if (validHeartRate) {
    Blynk.virtualWrite(VPIN_HEARTRATE, beatAvg);
  }
  
  if (validSpO2) {
    Blynk.virtualWrite(VPIN_SPO2, spo2);
  }
  
  Blynk.virtualWrite(VPIN_FALL_STATUS, fallDetected ? 1 : 0);
  
  if (fallDetected || heartAttackDetected) {
    Blynk.virtualWrite(VPIN_ALERT, 1);
    Blynk.logEvent("emergency_alert", "Emergency detected!");
  } else {
    Blynk.virtualWrite(VPIN_ALERT, 0);
  }
  
  // Send terminal logs
  if (!validHeartRate && !validSpO2) {
    Blynk.virtualWrite(V5, "Warning: No valid sensor readings\n");
  }
}

void sendFallAlert() {
  if (!gsmReady) {
    Serial.println("GSM not ready, cannot send SMS");
    return;
  }
  
  Serial.println("Sending fall alert SMS...");
  
  gsmSerial.println("AT+CMGS=\"" + String(emergencyNumber) + "\"");
  delay(1000);
  
  String message = "EMERGENCY ALERT!\n";
  message += "Fall detected for patient.\n";
  message += "Acceleration: " + String(accelMagnitude) + " m/s^2\n";
  message += "Heart Rate: " + String(beatAvg) + " BPM\n";
  message += "SpO2: " + String(spo2) + "%\n";
  message += "Immediate assistance required!";
  
  gsmSerial.print(message);
  delay(100);
  gsmSerial.write(26);
  delay(5000);
  
  Serial.println("Fall alert SMS sent");
  
  if (wifiConnected) {
    Blynk.logEvent("fall_detected", "Fall detected! SMS sent.");
  }
}

void sendHeartAttackAlert() {
  if (!gsmReady) {
    Serial.println("GSM not ready, cannot send SMS");
    return;
  }
  
  Serial.println("Sending cardiac alert SMS...");
  
  gsmSerial.println("AT+CMGS=\"" + String(emergencyNumber) + "\"");
  delay(1000);
  
  String message = "CRITICAL MEDICAL ALERT!\n";
  message += "Abnormal cardiac activity detected.\n";
  message += "Heart Rate: " + String(beatAvg) + " BPM\n";
  message += "SpO2: " + String(spo2) + "%\n";
  message += "URGENT medical attention needed!";
  
  gsmSerial.print(message);
  delay(100);
  gsmSerial.write(26);
  delay(5000);
  
  Serial.println("Cardiac alert SMS sent");
  
  if (wifiConnected) {
    Blynk.logEvent("cardiac_alert", "Cardiac emergency! SMS sent.");
  }
}

// Blynk button to reset alerts (optional)
BLYNK_WRITE(V6) {
  int value = param.asInt();
  if (value == 1) {
    fallDetected = false;
    heartAttackDetected = false;
    alertSent = false;
    consecutiveAbnormalReadings = 0;
    Serial.println("Alerts reset by user");
  }
}
