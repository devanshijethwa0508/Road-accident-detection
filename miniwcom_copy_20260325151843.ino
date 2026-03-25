#include <Wire.h>
#include <ESP8266WiFi.h>
#include <ESP8266HTTPClient.h>
#include <TinyGPSPlus.h>
#include <SoftwareSerial.h>

// --- Configuration ---

// WiFi credentials (Update with your actual network details)
const char* ssid = "Devanshi's M35";
const char* pass = "Devanshi";

// ThingSpeak API Key (Write Key)
const char* apiKey = "X2SKEFBB4PBFSVSJ";

// GPS pins (D7 = GPIO13, D6 = GPIO12)
#define GPS_RX D7 // Connects to GPS TX
#define GPS_TX D6 // Connects to GPS RX

SoftwareSerial gpsSerial(GPS_RX, GPS_TX);
TinyGPSPlus gps;

// MPU6050 settings
const uint8_t MPU_ADDR = 0x68; // I2C address

// Ultrasonic pins (D5 = GPIO14, D4 = GPIO2)
#define TRIG_PIN D5
#define ECHO_PIN D4

// Buzzer pin (D3 = GPIO0)
#define BUZZER_PIN D3

// Accident threshold (1.5 g is a common starting point)
const float ACCIDENT_THRESHOLD = 1.5;

// --- Setup ---

void setup() {
  Serial.begin(115200);
  Serial.println("--- Vehicle Monitoring System Starting ---");

  // GPS Setup
  gpsSerial.begin(9600);

  // MPU6050 Setup (I2C)
  Wire.begin(D2, D1); // D2=SDA (GPIO4), D1=SCL (GPIO5)

  // Ultrasonic Setup
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // Buzzer Setup
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  setupMPU6050(); // Initialize and wake up MPU6050

  connectWiFi();
}

// --- Main Loop ---

void loop() {
  updateGPS();

  float ax=0, ay=0, az=0;
  // Read acceleration and check for accident
  if (readAccel(ax, ay, az)) {
    // Calculate the magnitude of the acceleration vector
    float mag = sqrt(ax*ax + ay*ay + az*az);
    Serial.print("Accel Magnitude (g): "); Serial.println(mag, 3);

    // Accident Detection
    if (mag > ACCIDENT_THRESHOLD) {
      Serial.println("!!! ACCIDENT DETECTED !!!");
      // Send immediate alert (Accident Flag = 1)
      sendToThingSpeak(1, mag, getDistance());
    }
  }

  // Obstacle Avoidance / Parking Assist
  long distance = getDistance();
  Serial.print("Distance (cm): "); Serial.println(distance);
  
  if (distance > 0 && distance < 5) {
    // Distance less than 5cm, activate buzzer
    digitalWrite(BUZZER_PIN, HIGH);
  } else {
    digitalWrite(BUZZER_PIN, LOW);
  }

  // Send regular (no accident) update every 30 sec
  static unsigned long lastUpdate = 0;
  if (millis() - lastUpdate > 30000) {
    lastUpdate = millis();
    // Send status update (Accident Flag = 0 if no accident occurred during the read cycle)
    // Note: If an accident occurred, it was already sent immediately above.
    sendToThingSpeak(0, 0, distance); 
  }

  delay(250); // Small delay to stabilize readings and avoid unnecessary loops
}

// --- Component Functions ---

void setupMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1 register
  Wire.write(0);    // Set to zero to wake up the MPU6050
  Wire.endTransmission(true);
}

void connectWiFi() {
  Serial.print("Connecting to WiFi...");
  WiFi.begin(ssid, pass);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nConnected! IP address: ");
  Serial.println(WiFi.localIP());
}

void updateGPS() {
  while (gpsSerial.available()) {
    gps.encode(gpsSerial.read());
  }
  if (gps.location.isValid()) {
    Serial.print("Lat/Lon: "); 
    Serial.print(gps.location.lat(), 6);
    Serial.print(", ");
    Serial.println(gps.location.lng(), 6);
  } else {
    Serial.println("Waiting for GPS fix...");
  }
}

// Read accelerometer data in g's (assuming +/- 2g FSR)
bool readAccel(float &ax, float &ay, float &az) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // Start reading from ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 6, true);
  
  if (Wire.available() < 6) return false;
  
  // Read 6 bytes (X_H, X_L, Y_H, Y_L, Z_H, Z_L)
  int16_t x = (Wire.read() << 8) | Wire.read();
  int16_t y = (Wire.read() << 8) | Wire.read();
  int16_t z = (Wire.read() << 8) | Wire.read();
  
  // Convert raw 16-bit value to acceleration in g's (Scale factor for +/- 2g FSR)
  ax = x / 16384.0;
  ay = y / 16384.0;
  az = z / 16384.0;
  
  return true;
}

// Get ultrasonic distance in cm
long getDistance() {
  // Clear the TRIG pin
  digitalWrite(TRIG_PIN, LOW); delayMicroseconds(2);
  // Send 10µs pulse to TRIG pin
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Measure the duration of the ECHO pulse (timeout after 25ms)
  long duration = pulseIn(ECHO_PIN, HIGH, 25000); 

  // Calculate distance: Time * Speed of Sound / 2
  long distance = (duration * 0.034) / 2;

  // Return -1 if measurement is invalid
  if (duration == 0 || distance <= 0 || distance > 400) return -1;
  return distance;
}

// Send data to ThingSpeak
void sendToThingSpeak(int accident, float accelMag, long distance) {
  float lat = gps.location.isValid() ? gps.location.lat() : 0.0;
  float lon = gps.location.isValid() ? gps.location.lng() : 0.0;
  
  // Construct the URL string
  String url = "http://api.thingspeak.com/update?api_key=";
  url += apiKey;
  url += "&field1=" + String(lat, 6);        // Field 1: Latitude
  url += "&field2=" + String(lon, 6);        // Field 2: Longitude
  url += "&field3=" + String(accelMag, 3);   // Field 3: Acceleration Magnitude
  url += "&field4=" + String(accident);      // Field 4: Accident Flag (1 or 0)
  url += "&field5=" + String(distance);      // Field 5: Ultrasonic Distance
  
  WiFiClient client;
  HTTPClient http;
  
  Serial.print("Sending: "); Serial.println(url);

  http.begin(client, url);
  int httpCode = http.GET(); // Send the request
  
  if (httpCode > 0) {
    Serial.print("HTTP response code: ");
    Serial.println(httpCode);
  } else {
    Serial.print("HTTP error: ");
    Serial.println(http.errorToString(httpCode));
  }
  
  http.end(); // Close the connection
  Serial.println("Data sent to ThingSpeak.");
}