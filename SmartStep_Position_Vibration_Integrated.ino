#define ENABLE_USER_AUTH
#define ENABLE_DATABASE

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <FirebaseClient.h>


#include <Wire.h>
#include <math.h>
#include "MAX30105.h"
#include "heartRate.h"
#include "spo2_algorithm.h"

// =====================================================
// FIREBASE CONFIGURATION
// Fill these values on your own computer. Do not share
// Wi-Fi passwords or Firebase account passwords.
// =====================================================

#define WIFI_SSID       "anjula"
#define WIFI_PASSWORD   "11111111"
#define FIREBASE_API_KEY "AIzaSyDpxWfSbygv7kcrW2aPCk2lQxgF6dzlTCc"
#define FIREBASE_USER_EMAIL "mshehan.contact@gmail.com"
#define FIREBASE_USER_PASSWORD "smartstep123"

#define FIREBASE_DATABASE_URL "https://smart-step-aad74-default-rtdb.asia-southeast1.firebasedatabase.app/"
#define DEVICE_ID "smartstep-esp32-01"
#define FIREBASE_LATEST_PATH "/devices/smartstep-esp32-01/latest"

// Upload latest sensor snapshot every 3 seconds.
#define FIREBASE_UPLOAD_INTERVAL 3000


// =====================================================
// SMARTSTEP IoT - THREE SENSOR INTEGRATED SYSTEM
//
// ESP32-WROOM-32S
// MPU6050 - Foot movement and position
// MAX30102 - Heart rate and SpO2 estimates
// FSR402 - Foot pressure
// =====================================================

// ---------------- PIN CONFIGURATION ------------------

#define SDA_PIN 21
#define SCL_PIN 22

#define FSR_PIN 34
#define MOTOR_PIN 25  // ESP32 GPIO25 -> IRF520 SIG (motor output disabled initially)

#define MPU6050_ADDRESS 0x68

// ---------------- DISPLAY CONFIGURATION --------------

#define DISPLAY_INTERVAL 3000

// ---------------- MPU6050 CONFIGURATION --------------

#define MPU_SAMPLE_INTERVAL 50

// ---------------- FSR402 CONFIGURATION ---------------

#define FSR_READ_INTERVAL 50

#define FSR_PRESSURE_ON 500
#define FSR_PRESSURE_OFF 350

// ---------------- POSITION / VIBRATION LOGIC ----------------
// Stage 1 keeps the physical motor output disabled so the position
// logic can be verified before applying motor power. Set to 1 only
// after the motor supply, diode, common ground and driver are checked.
#define ENABLE_MOTOR_OUTPUT 0 
#define PRESSURE_CONFIRM_MS 250
#define FOOT_SETTLE_TIME_MS 1000
#define REQUIRED_STABLE_TIME_MS 5000
#define ANGLE_TOLERANCE_DEG 5.0f
#define GYRO_STABILITY_LIMIT_DPS 8.0f
#define MOTOR_PULSE_TIME_MS 1000

// ---------------- MAX30102 CONFIGURATION -------------

#define SENSOR_SAMPLE_RATE 400
#define SENSOR_SAMPLE_AVERAGE 4

#define SPO2_BUFFER_LENGTH 100
#define SPO2_DECIMATION 4

#define FINGER_ON_THRESHOLD 50000
#define FINGER_OFF_THRESHOLD 35000

#define FINGER_CONFIRM_SAMPLES 5

// ---------------- HEART RATE CONFIGURATION -----------

#define RATE_SIZE 4

#define MIN_HEART_RATE 40
#define MAX_HEART_RATE 200

#define HEARTBEAT_TIMEOUT 5000

// ---------------- SPO2 CONFIGURATION -----------------

#define MIN_SPO2 70
#define MAX_SPO2 100

// =====================================================
// SENSOR OBJECT
// =====================================================

MAX30105 particleSensor;

// =====================================================
// FIREBASE OBJECTS
// This follows the same FirebaseClient setup used by the
// successful SmartStep_Firebase_Test sketch.
// =====================================================

WiFiClientSecure ssl_client;
using AsyncClient = AsyncClientClass;
AsyncClient firebaseClient(ssl_client);

UserAuth user_auth(
  FIREBASE_API_KEY,
  FIREBASE_USER_EMAIL,
  FIREBASE_USER_PASSWORD
);

FirebaseApp app;
RealtimeDatabase Database;

bool firebaseStarted = false;
bool firebaseReadyMessageShown = false;
unsigned long lastFirebaseUpload = 0;
unsigned long lastWifiReconnectAttempt = 0;

void processFirebaseResult(AsyncResult &result);
void initializeFirebase();
void uploadSensorDataToFirebase();

// =====================================================
// MAX30102 VARIABLES
// =====================================================

// SpO2 buffers
uint32_t irBuffer[SPO2_BUFFER_LENGTH];
uint32_t redBuffer[SPO2_BUFFER_LENGTH];

int spo2BufferCount = 0;
int samplesSinceSpO2 = 0;

byte sampleDivider = 0;

int32_t spo2 = -999;
int8_t validSPO2 = 0;

bool spo2Calculated = false;
bool spo2Valid = false;

bool max30102Ready = false;

// Heart rate variables
byte rates[RATE_SIZE];

byte rateSpot = 0;
byte rateCount = 0;

float beatsPerMinute = 0;
int beatAvg = 0;

unsigned long lastBeatTime = 0;

// Finger detection
bool fingerPresent = false;

byte fingerOnCount = 0;
byte fingerOffCount = 0;

// =====================================================
// MPU6050 VARIABLES
// =====================================================

bool mpuReady = false;
bool mpuDataAvailable = false;

int16_t rawAX, rawAY, rawAZ;
int16_t rawGX, rawGY, rawGZ;

float accelX, accelY, accelZ;
float gyroX, gyroY, gyroZ;

unsigned long lastMPURead = 0;

// =====================================================
// FSR402 VARIABLES
// =====================================================

int fsrValue = 0;

bool pressureDetected = false;

unsigned long lastFSRRead = 0;

// =====================================================
// GENERAL VARIABLES
// =====================================================

unsigned long lastDisplayTime = 0;

// =====================================================
// AUTOMATIC FOOT POSITION / VIBRATION STATE
// =====================================================

enum PositionState {
  POSITION_WAITING,
  POSITION_WAITING_FOR_MPU,
  POSITION_SETTLING,
  POSITION_STABILIZING,
  POSITION_VIBRATION_READY,
  POSITION_VIBRATING,
  POSITION_VIBRATION_COMPLETE,
  POSITION_SENSOR_ERROR
};

PositionState positionState = POSITION_WAITING;
bool pressureConfirmed = false;
unsigned long pressureCandidateSince = 0;
unsigned long settleStartMs = 0;
unsigned long stableStartMs = 0;
unsigned long stableDurationMs = 0;
unsigned long motorStartMs = 0;
unsigned long lastPositionLogicSample = 0;
bool motorActive = false;

float footRollDeg = 0.0f;
float footPitchDeg = 0.0f;
float referenceRollDeg = 0.0f;
float referencePitchDeg = 0.0f;
float angleDeltaRollDeg = 0.0f;
float angleDeltaPitchDeg = 0.0f;
bool referencePositionCaptured = false;

float settleRollSum = 0.0f;
float settlePitchSum = 0.0f;
uint16_t settleSampleCount = 0;

// =====================================================
// MPU6050 I2C REGISTER WRITE
// =====================================================

bool writeMPURegister(byte reg, byte value)
{
  Wire.beginTransmission(MPU6050_ADDRESS);

  Wire.write(reg);
  Wire.write(value);

  return Wire.endTransmission() == 0;
}

// =====================================================
// READ 16-BIT MPU6050 VALUE
// =====================================================

int16_t readMPUInt16()
{
  uint16_t highByte = (uint16_t)Wire.read();

  uint16_t lowByte = (uint16_t)Wire.read();

  return (int16_t)((highByte << 8) | lowByte);
}

// =====================================================
// INITIALIZE MPU6050
// =====================================================

bool initializeMPU6050()
{
  Wire.beginTransmission(MPU6050_ADDRESS);

  if (Wire.endTransmission() != 0)
  {
    return false;
  }

  // Wake up the MPU6050
  if (!writeMPURegister(0x6B, 0x00))
  {
    return false;
  }

  delay(100);

  // Accelerometer range: +/- 2g
  if (!writeMPURegister(0x1C, 0x00))
  {
    return false;
  }

  // Gyroscope range: +/- 250 deg/s
  if (!writeMPURegister(0x1B, 0x00))
  {
    return false;
  }

  return true;
}

// =====================================================
// READ MPU6050 SENSOR DATA
// =====================================================

void readMPU6050()
{
  Wire.beginTransmission(MPU6050_ADDRESS);

  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0)
  {
    mpuDataAvailable = false;
    return;
  }

  uint8_t received =
    Wire.requestFrom(
      (uint8_t)MPU6050_ADDRESS,
      (uint8_t)14
    );

  if (received != 14)
  {
    while (Wire.available())
    {
      Wire.read();
    }

    mpuDataAvailable = false;
    return;
  }

  rawAX = readMPUInt16();
  rawAY = readMPUInt16();
  rawAZ = readMPUInt16();

  // Temperature register (not used)
  readMPUInt16();

  rawGX = readMPUInt16();
  rawGY = readMPUInt16();
  rawGZ = readMPUInt16();

  // Accelerometer conversion
  accelX = rawAX / 16384.0;
  accelY = rawAY / 16384.0;
  accelZ = rawAZ / 16384.0;

  // Gyroscope conversion
  gyroX = rawGX / 131.0;
  gyroY = rawGY / 131.0;
  gyroZ = rawGZ / 131.0;

  mpuDataAvailable = true;
}

// =====================================================
// READ FSR402
// =====================================================

int readFSR402()
{
  long total = 0;

  for (int i = 0; i < 10; i++)
  {
    total += analogRead(FSR_PIN);
  }

  return total / 10;
}

// =====================================================
// UPDATE PRESSURE STATUS
// =====================================================

void updatePressureStatus()
{
  if (millis() - lastFSRRead < FSR_READ_INTERVAL)
  {
    return;
  }

  lastFSRRead = millis();

  fsrValue = readFSR402();

  // Pressure detected
  if (!pressureDetected &&
      fsrValue >= FSR_PRESSURE_ON)
  {
    pressureDetected = true;
  }

  // Pressure released
  else if (pressureDetected &&
           fsrValue <= FSR_PRESSURE_OFF)
  {
    pressureDetected = false;
  }
}
// =====================================================
// POSITION ANGLES FROM MPU6050 ACCELEROMETER
// These are relative tilt estimates for this prototype.
// =====================================================

void calculateFootAngles()
{
  footRollDeg = atan2f(accelY, accelZ) * 180.0f / PI;

  float yzMagnitude = sqrtf(
    accelY * accelY + accelZ * accelZ
  );

  footPitchDeg = atan2f(-accelX, yzMagnitude) * 180.0f / PI;
}

float angleDifference(float currentAngle, float referenceAngle)
{
  float difference = currentAngle - referenceAngle;

  while (difference > 180.0f) difference -= 360.0f;
  while (difference < -180.0f) difference += 360.0f;

  return difference;
}

bool footIsNotMoving()
{
  return (
    fabsf(gyroX) <= GYRO_STABILITY_LIMIT_DPS &&
    fabsf(gyroY) <= GYRO_STABILITY_LIMIT_DPS &&
    fabsf(gyroZ) <= GYRO_STABILITY_LIMIT_DPS
  );
}

bool footWithinReferencePosition()
{
  if (!referencePositionCaptured)
  {
    return false;
  }

  angleDeltaRollDeg = angleDifference(
    footRollDeg, referenceRollDeg
  );

  angleDeltaPitchDeg = angleDifference(
    footPitchDeg, referencePitchDeg
  );

  return (
    fabsf(angleDeltaRollDeg) <= ANGLE_TOLERANCE_DEG &&
    fabsf(angleDeltaPitchDeg) <= ANGLE_TOLERANCE_DEG &&
    footIsNotMoving()
  );
}

const char *positionStateText()
{
  switch (positionState)
  {
    case POSITION_WAITING:
      return "WAITING";

    case POSITION_WAITING_FOR_MPU:
      return "WAITING_FOR_MPU";

    case POSITION_SETTLING:
      return "SETTLING";

    case POSITION_STABILIZING:
      return "STABILIZING";

    case POSITION_VIBRATION_READY:
      return "VIBRATION_READY";

    case POSITION_VIBRATING:
      return "VIBRATING";

    case POSITION_VIBRATION_COMPLETE:
      return "VIBRATION_COMPLETE";

    case POSITION_SENSOR_ERROR:
      return "SENSOR_ERROR";

    default:
      return "WAITING";
  }
}

void clearPositionReference()
{
  settleStartMs = 0;
  stableStartMs = 0;
  stableDurationMs = 0;
  settleRollSum = 0.0f;
  settlePitchSum = 0.0f;
  settleSampleCount = 0;
  referencePositionCaptured = false;
  angleDeltaRollDeg = 0.0f;
  angleDeltaPitchDeg = 0.0f;
}

void stopMotorOutput()
{
  digitalWrite(MOTOR_PIN, LOW);
  motorActive = false;
}

void startMotorPulse()
{
#if ENABLE_MOTOR_OUTPUT
  digitalWrite(MOTOR_PIN, HIGH);
  motorActive = true;
  motorStartMs = millis();
  positionState = POSITION_VIBRATING;
  Serial.println("*** VIBRATION OUTPUT ON ***");
#else
  // Logic is verified, but physical motor output remains disabled
  // until the IRF520 / motor power circuit is checked.
  motorActive = false;
  positionState = POSITION_VIBRATION_READY;
  Serial.println("*** STABLE FOR 5 SECONDS: MOTOR OUTPUT DISABLED FOR TEST ***");
#endif
}

void updateMotorPulse()
{
#if ENABLE_MOTOR_OUTPUT
  if (motorActive &&
      millis() - motorStartMs >= MOTOR_PULSE_TIME_MS)
  {
    stopMotorOutput();
    positionState = POSITION_VIBRATION_COMPLETE;
    Serial.println("*** VIBRATION OUTPUT OFF ***");
  }
#endif
}

// Call this after each fresh MPU6050 sample.
void updateFootPositionLogic()
{
  unsigned long now = millis();

  // Require pressure to remain present for a short confirmation period.
  if (pressureDetected)
  {
    if (pressureCandidateSince == 0)
    {
      pressureCandidateSince = now;
    }

    if (now - pressureCandidateSince >= PRESSURE_CONFIRM_MS)
    {
      pressureConfirmed = true;
    }
  }
  else
  {
    pressureCandidateSince = 0;
    pressureConfirmed = false;
  }

  // Removing pressure resets the complete detection cycle and motor.
  if (!pressureConfirmed)
  {
    if (motorActive) stopMotorOutput();

    positionState = POSITION_WAITING;
    clearPositionReference();
    return;
  }

  if (!mpuReady)
  {
    if (motorActive) stopMotorOutput();
    positionState = POSITION_SENSOR_ERROR;
    clearPositionReference();
    return;
  }

  if (!mpuDataAvailable)
  {
    if (motorActive) stopMotorOutput();
    positionState = POSITION_WAITING_FOR_MPU;
    clearPositionReference();
    return;
  }

  calculateFootAngles();

  // The vibration pulse is timed independently in updateMotorPulse().
  if (positionState == POSITION_VIBRATING ||
      positionState == POSITION_VIBRATION_COMPLETE)
  {
    return;
  }

  if (positionState == POSITION_WAITING ||
      positionState == POSITION_WAITING_FOR_MPU ||
      positionState == POSITION_SENSOR_ERROR)
  {
    positionState = POSITION_SETTLING;
    clearPositionReference();
  }

  // First wait until gyroscope movement has remained low for 1 second.
  if (positionState == POSITION_SETTLING)
  {
    if (footIsNotMoving())
    {
      if (settleStartMs == 0)
      {
        settleStartMs = now;
        settleRollSum = 0.0f;
        settlePitchSum = 0.0f;
        settleSampleCount = 0;
      }

      settleRollSum += footRollDeg;
      settlePitchSum += footPitchDeg;
      settleSampleCount++;

      if (now - settleStartMs >= FOOT_SETTLE_TIME_MS &&
          settleSampleCount >= 10)
      {
        referenceRollDeg = settleRollSum / settleSampleCount;
        referencePitchDeg = settlePitchSum / settleSampleCount;
        referencePositionCaptured = true;

        stableStartMs = now;
        stableDurationMs = 0;
        positionState = POSITION_STABILIZING;

        Serial.println("Foot settled. Five-second stability timer started.");
      }
    }
    else
    {
      // Any movement restarts the 1-second settling period.
      settleStartMs = 0;
      settleRollSum = 0.0f;
      settlePitchSum = 0.0f;
      settleSampleCount = 0;
    }

    return;
  }

  // Then require 5 continuous seconds within the reference angle
  // and low gyroscope rates. Any movement resets and re-settles.
  if (positionState == POSITION_STABILIZING ||
      positionState == POSITION_VIBRATION_READY)
  {
    if (!footWithinReferencePosition())
    {
      positionState = POSITION_SETTLING;
      clearPositionReference();
      Serial.println("Foot movement detected. Stability timer reset.");
      return;
    }

    if (stableStartMs == 0)
    {
      stableStartMs = now;
    }

    stableDurationMs = now - stableStartMs;

    if (stableDurationMs >= REQUIRED_STABLE_TIME_MS &&
        positionState != POSITION_VIBRATION_READY)
    {
      startMotorPulse();
    }
  }
}

// =====================================================
// RESET HEART RATE VARIABLES
// =====================================================

void resetHeartRate()
{
  beatsPerMinute = 0;

  beatAvg = 0;

  rateSpot = 0;

  rateCount = 0;

  lastBeatTime = 0;

  for (byte i = 0; i < RATE_SIZE; i++)
  {
    rates[i] = 0;
  }
}

// =====================================================
// RESET SPO2 VARIABLES
// =====================================================

void resetSpO2()
{
  spo2 = -999;

  validSPO2 = 0;

  spo2Calculated = false;

  spo2Valid = false;

  spo2BufferCount = 0;

  samplesSinceSpO2 = 0;

  sampleDivider = 0;

  for (int i = 0; i < SPO2_BUFFER_LENGTH; i++)
  {
    irBuffer[i] = 0;

    redBuffer[i] = 0;
  }
}

// =====================================================
// RESET MAX30102 MEASUREMENTS
// =====================================================

void resetMAXMeasurements()
{
  resetHeartRate();

  resetSpO2();
}

// =====================================================
// STORE HEART RATE READING
// =====================================================

void storeHeartRate(float bpm)
{
  rates[rateSpot] = (byte)(bpm + 0.5);

  rateSpot++;

  rateSpot %= RATE_SIZE;

  if (rateCount < RATE_SIZE)
  {
    rateCount++;
  }

  int total = 0;

  for (byte i = 0; i < rateCount; i++)
  {
    total += rates[i];
  }

  beatAvg = total / rateCount;
}

// =====================================================
// PROCESS HEART RATE - PBA ALGORITHM
// =====================================================

void processHeartRate(uint32_t irValue)
{
  if (checkForBeat((long)irValue))
  {
    unsigned long currentTime = millis();

    if (lastBeatTime != 0)
    {
      unsigned long delta = currentTime - lastBeatTime;

      if (delta > 0)
      {
        beatsPerMinute = 60000.0 / delta;

        if (beatsPerMinute >= MIN_HEART_RATE &&
            beatsPerMinute <= MAX_HEART_RATE)
        {
          storeHeartRate(beatsPerMinute);
        }
      }
    }

    lastBeatTime = currentTime;
  }
}

// =====================================================
// CALCULATE SPO2 - MAXIM ALGORITHM
// =====================================================

void calculateSpO2()
{
  int32_t calculatedSpO2 = -999;

  int32_t calculatedHR = -999;

  int8_t calculatedValidSpO2 = 0;

  int8_t calculatedValidHR = 0;

  maxim_heart_rate_and_oxygen_saturation(
    irBuffer,
    SPO2_BUFFER_LENGTH,
    redBuffer,
    &calculatedSpO2,
    &calculatedValidSpO2,
    &calculatedHR,
    &calculatedValidHR
  );

  spo2Calculated = true;

  spo2Valid =
    calculatedValidSpO2 &&
    calculatedSpO2 >= MIN_SPO2 &&
    calculatedSpO2 <= MAX_SPO2;

  validSPO2 = calculatedValidSpO2;

  if (spo2Valid)
  {
    spo2 = calculatedSpO2;
  }
  else
  {
    spo2 = -999;
  }
}

// =====================================================
// ADD SAMPLE TO SPO2 BUFFER
// =====================================================

void addSpO2Sample(
  uint32_t irValue,
  uint32_t redValue
)
{
  // Fill initial buffer
  if (spo2BufferCount < SPO2_BUFFER_LENGTH)
  {
    irBuffer[spo2BufferCount] = irValue;

    redBuffer[spo2BufferCount] = redValue;

    spo2BufferCount++;

    if (spo2BufferCount == SPO2_BUFFER_LENGTH)
    {
      calculateSpO2();

      samplesSinceSpO2 = 0;
    }

    return;
  }

  // Shift previous samples
  for (int i = 1; i < SPO2_BUFFER_LENGTH; i++)
  {
    irBuffer[i - 1] = irBuffer[i];

    redBuffer[i - 1] = redBuffer[i];
  }

  // Add newest sample
  irBuffer[SPO2_BUFFER_LENGTH - 1] = irValue;

  redBuffer[SPO2_BUFFER_LENGTH - 1] = redValue;

  samplesSinceSpO2++;

  // Calculate every 25 samples
  if (samplesSinceSpO2 >= 25)
  {
    samplesSinceSpO2 = 0;

    calculateSpO2();
  }
}

// =====================================================
// UPDATE FINGER DETECTION
// =====================================================

void updateFingerDetection(uint32_t irValue)
{
  if (!fingerPresent)
  {
    if (irValue >= FINGER_ON_THRESHOLD)
    {
      if (fingerOnCount < FINGER_CONFIRM_SAMPLES)
      {
        fingerOnCount++;
      }
    }
    else
    {
      fingerOnCount = 0;
    }

    if (fingerOnCount >= FINGER_CONFIRM_SAMPLES)
    {
      fingerPresent = true;

      fingerOnCount = 0;

      fingerOffCount = 0;

      resetMAXMeasurements();
    }
  }

  else
  {
    if (irValue < FINGER_OFF_THRESHOLD)
    {
      if (fingerOffCount < FINGER_CONFIRM_SAMPLES)
      {
        fingerOffCount++;
      }
    }
    else
    {
      fingerOffCount = 0;
    }

    if (fingerOffCount >= FINGER_CONFIRM_SAMPLES)
    {
      fingerPresent = false;

      fingerOnCount = 0;

      fingerOffCount = 0;

      resetMAXMeasurements();
    }
  }
}

// =====================================================
// FIREBASE RESULT CALLBACK
// =====================================================

void processFirebaseResult(AsyncResult &result)
{
  if (!result.isResult())
  {
    return;
  }

  if (result.isError())
  {
    Serial.printf(
      "[FIREBASE ERROR] %s (code %d)\n",
      result.error().message().c_str(),
      result.error().code()
    );
  }

  if (result.available())
  {
    Serial.printf(
      "[FIREBASE RESPONSE] %s\n",
      result.c_str()
    );
  }
}

// =====================================================
// INITIALIZE WIFI AND FIREBASE
// =====================================================

void initializeFirebase()
{
  Serial.println();
  Serial.println("====================================");
  Serial.println(" SMARTSTEP FIREBASE INITIALIZATION");
  Serial.println("====================================");

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.print("Connecting to Wi-Fi");

  unsigned long wifiStart = millis();

  while (WiFi.status() != WL_CONNECTED &&
         millis() - wifiStart < 20000)
  {
    Serial.print(".");
    delay(300);
  }

  Serial.println();

  if (WiFi.status() != WL_CONNECTED)
  {
    Serial.println("Wi-Fi connection not available.");
    Serial.println("Sensor monitoring will continue locally.");
    return;
  }

  Serial.println("Wi-Fi connected successfully.");
  Serial.print("ESP32 IP address: ");
  Serial.println(WiFi.localIP());

  // IMPORTANT:
  // This matches the temporary TLS setup used in the
  // successful connection test. It skips certificate
  // verification and is for bench testing only.
  // Configure certificate validation before deployment.
  ssl_client.setInsecure();
  ssl_client.setConnectionTimeout(1000);
  ssl_client.setHandshakeTimeout(5);

  Serial.println("Initializing Firebase authentication...");

  initializeApp(
    firebaseClient,
    app,
    getAuth(user_auth),
    processFirebaseResult,
    "SmartStep_Firebase_Authentication"
  );

  app.getApp<RealtimeDatabase>(Database);
  Database.url(FIREBASE_DATABASE_URL);

  firebaseStarted = true;
  Serial.println("Firebase initialization requested.");
}

// =====================================================
// BUILD AND UPLOAD REAL SENSOR SNAPSHOT
// =====================================================

void uploadSensorDataToFirebase()
{
  if (!app.ready())
  {
    return;
  }

  // --- Pressure object ---
  object_t pressureAdcField;
  object_t pressureDetectedField;
  object_t pressureObject;

  // --- MPU accelerometer object ---
  object_t axField, ayField, azField;
  object_t accelObject;

  // --- MPU gyroscope object ---
  object_t gxField, gyField, gzField;
  object_t gyroObject;

  // --- MPU main object ---
  object_t accelField, gyroField, mpuReadyField;
  object_t mpuObject;

  // --- MAX30102 object ---
  object_t fingerField;
  object_t heartRateField;
  object_t heartRateValidField;
  object_t spo2Field;
  object_t spo2ValidField;
  object_t maxObject;

  // --- System status object ---
  object_t connectedField;
  object_t uptimeField;
  object_t rssiField;
  object_t positionStatusField;
  object_t stableSecondsField;
  object_t vibrationField;
  object_t motorOutputEnabledField;
  object_t pressureConfirmedField;
  object_t rollField;
  object_t pitchField;
  object_t referenceRollField;
  object_t referencePitchField;
  object_t deltaRollField;
  object_t deltaPitchField;
  object_t systemObject;

  // --- Top-level payload ---
  object_t pressureRoot;
  object_t mpuRoot;
  object_t maxRoot;
  object_t systemRoot;
  object_t payload;

  JsonWriter writer;

  // Pressure readings
  writer.create(pressureAdcField, "adc", fsrValue);
  writer.create(
    pressureDetectedField,
    "detected",
    boolean_t(pressureDetected)
  );
  writer.join(pressureObject, 2,
              pressureAdcField,
              pressureDetectedField);

  // Acceleration readings
  writer.create(axField, "x", number_t(accelX, 3));
  writer.create(ayField, "y", number_t(accelY, 3));
  writer.create(azField, "z", number_t(accelZ, 3));
  writer.join(accelObject, 3, axField, ayField, azField);

  // Gyroscope readings
  writer.create(gxField, "x", number_t(gyroX, 3));
  writer.create(gyField, "y", number_t(gyroY, 3));
  writer.create(gzField, "z", number_t(gyroZ, 3));
  writer.join(gyroObject, 3, gxField, gyField, gzField);

  // MPU6050 state
  writer.create(accelField, "accel", accelObject);
  writer.create(gyroField, "gyro", gyroObject);
  writer.create(mpuReadyField, "ready",
                boolean_t(mpuReady && mpuDataAvailable));
  writer.join(mpuObject, 3,
              accelField, gyroField, mpuReadyField);

  // MAX30102 validity checks
  bool heartRateValid =
    fingerPresent &&
    rateCount >= RATE_SIZE &&
    lastBeatTime != 0 &&
    millis() - lastBeatTime <= HEARTBEAT_TIMEOUT;

  int heartRateToSend = heartRateValid ? beatAvg : -1;
  int spo2ToSend = (fingerPresent && spo2Valid) ? spo2 : -1;
  bool spo2IsValid = fingerPresent && spo2Valid;

  writer.create(fingerField, "fingerDetected",
                boolean_t(fingerPresent));
  writer.create(heartRateField, "heartRateBpm", heartRateToSend);
  writer.create(heartRateValidField, "heartRateValid",
                boolean_t(heartRateValid));
  writer.create(spo2Field, "spo2Percent", spo2ToSend);
  writer.create(spo2ValidField, "spo2Valid",
                boolean_t(spo2IsValid));

  writer.join(maxObject, 5,
              fingerField,
              heartRateField,
              heartRateValidField,
              spo2Field,
              spo2ValidField);

  // System/device status
  writer.create(connectedField, "connected",
                boolean_t(WiFi.status() == WL_CONNECTED));
  writer.create(uptimeField, "uptimeMs",
                number_t((double)millis(), 0));
  writer.create(rssiField, "wifiRssi",
                WiFi.RSSI());
  writer.create(positionStatusField, "positionStatus",
                string_t(positionStateText()));
  writer.create(stableSecondsField, "stableSeconds",
                number_t(stableDurationMs / 1000.0, 2));
  writer.create(vibrationField, "vibrationActive",
                boolean_t(motorActive));
  writer.create(motorOutputEnabledField, "motorOutputEnabled",
                boolean_t(ENABLE_MOTOR_OUTPUT == 1));
  writer.create(pressureConfirmedField, "pressureConfirmed",
                boolean_t(pressureConfirmed));
  writer.create(rollField, "rollDeg", number_t(footRollDeg, 2));
  writer.create(pitchField, "pitchDeg", number_t(footPitchDeg, 2));
  writer.create(referenceRollField, "referenceRollDeg",
                number_t(referenceRollDeg, 2));
  writer.create(referencePitchField, "referencePitchDeg",
                number_t(referencePitchDeg, 2));
  writer.create(deltaRollField, "rollDifferenceDeg",
                number_t(angleDeltaRollDeg, 2));
  writer.create(deltaPitchField, "pitchDifferenceDeg",
                number_t(angleDeltaPitchDeg, 2));

  writer.join(systemObject, 14,
              connectedField,
              uptimeField,
              rssiField,
              positionStatusField,
              stableSecondsField,
              vibrationField,
              motorOutputEnabledField,
              pressureConfirmedField,
              rollField,
              pitchField,
              referenceRollField,
              referencePitchField,
              deltaRollField,
              deltaPitchField);

  // Build complete JSON payload
  writer.create(pressureRoot, "pressure", pressureObject);
  writer.create(mpuRoot, "mpu6050", mpuObject);
  writer.create(maxRoot, "max30102", maxObject);
  writer.create(systemRoot, "system", systemObject);

  writer.join(payload, 4,
              pressureRoot,
              mpuRoot,
              maxRoot,
              systemRoot);

  Serial.println("Uploading live sensor snapshot to Firebase...");

  Database.set<object_t>(
    firebaseClient,
    FIREBASE_LATEST_PATH,
    payload,
    processFirebaseResult,
    "SmartStep_Live_Sensor_Data"
  );
}

// =====================================================
// INITIALIZE ALL SENSORS
// =====================================================

void setup()
{
  Serial.begin(115200);

  // Keep motor output LOW at boot. Physical motor output is
  // disabled by default until the driver/power circuit is verified.
  pinMode(MOTOR_PIN, OUTPUT);
  digitalWrite(MOTOR_PIN, LOW);

  delay(1000);

  Serial.println();

  Serial.println("====================================");

  Serial.println(" SMARTSTEP SENSOR + POSITION INTEGRATION");

  Serial.println("====================================");

  // Initialize I2C bus
  Wire.begin(SDA_PIN, SCL_PIN);

  Wire.setClock(100000);

  // Initialize ESP32 ADC
  analogReadResolution(12);

  analogSetPinAttenuation(FSR_PIN, ADC_11db);

  // --------------------------------------
  // MPU6050 INITIALIZATION
  // --------------------------------------

  Serial.println();

  Serial.println("Initializing MPU6050...");

  mpuReady = initializeMPU6050();

  if (mpuReady)
  {
    Serial.println("MPU6050 initialized successfully.");
  }
  else
  {
    Serial.println("WARNING: MPU6050 not detected.");
  }

  // --------------------------------------
  // MAX30102 INITIALIZATION
  // --------------------------------------

  Serial.println();

  Serial.println("Initializing MAX30102...");

  max30102Ready =
    particleSensor.begin(Wire, I2C_SPEED_STANDARD);

  if (max30102Ready)
  {
    Serial.println("MAX30102 detected successfully.");

    particleSensor.setup(
      20,     // LED brightness
      4,      // Sample average
      2,      // Red + IR
      400,    // Sensor sample rate
      411,    // Pulse width
      4096    // ADC range
    );

    particleSensor.setPulseAmplitudeRed(0x0A);

    particleSensor.setPulseAmplitudeIR(20);

    particleSensor.setPulseAmplitudeGreen(0);

    particleSensor.clearFIFO();

    resetMAXMeasurements();

    Serial.println("MAX30102 configured successfully.");
  }
  else
  {
    Serial.println("WARNING: MAX30102 not detected.");
  }

  // --------------------------------------
  // FSR402 INITIALIZATION
  // --------------------------------------

  Serial.println();

  Serial.println("Initializing FSR402...");

  fsrValue = readFSR402();

  Serial.print("Initial FSR reading: ");

  Serial.println(fsrValue);

  Serial.println();

  Serial.println("====================================");

  Serial.println("SMARTSTEP INITIALIZATION COMPLETE");

  Serial.println("====================================");

  Serial.println("MPU6050: Movement monitoring");

  Serial.println("MAX30102: HR and SpO2 estimates");

  Serial.println("FSR402: Pressure monitoring");
  Serial.println("MPU6050: 1-second settling + 5-second stability check");
  Serial.println("Angle tolerance: +/-5 degrees");
  Serial.println("Gyroscope limit: +/-8 degrees/second");

#if ENABLE_MOTOR_OUTPUT
  Serial.println("Motor output: ENABLED (verify wiring and supply first)");
#else
  Serial.println("Motor output: DISABLED for position-logic test");
#endif

  Serial.println();

  Serial.println("All sensor monitoring started.");

  // Start cloud connection after local sensors are initialized.
  // If Wi-Fi is unavailable, local sensor monitoring continues.
  initializeFirebase();
}

// =====================================================
// DISPLAY ALL SENSOR DATA
// =====================================================

void displayAllSensors()
{
  Serial.println();

  Serial.println("====================================");

  Serial.println("       SMARTSTEP LIVE DATA");

  Serial.println("====================================");

  // --------------------------------------
  // FSR402
  // --------------------------------------

  Serial.println();

  Serial.println("----- FSR402 PRESSURE -----");

  Serial.print("Pressure ADC: ");

  Serial.println(fsrValue);

  Serial.print("Pressure Status: ");

  if (pressureDetected)
  {
    Serial.println("PRESSURE DETECTED");
  }
  else
  {
    Serial.println("NO PRESSURE");
  }

  // --------------------------------------
  // MPU6050
  // --------------------------------------

  Serial.println();

  Serial.println("----- MPU6050 MOVEMENT -----");

  if (mpuReady && mpuDataAvailable)
  {
    Serial.print("Accel X: ");

    Serial.print(accelX, 2);

    Serial.println(" g");

    Serial.print("Accel Y: ");

    Serial.print(accelY, 2);

    Serial.println(" g");

    Serial.print("Accel Z: ");

    Serial.print(accelZ, 2);

    Serial.println(" g");

    Serial.print("Gyro X: ");

    Serial.print(gyroX, 2);

    Serial.println(" deg/s");

    Serial.print("Gyro Y: ");

    Serial.print(gyroY, 2);

    Serial.println(" deg/s");

    Serial.print("Gyro Z: ");

    Serial.print(gyroZ, 2);

    Serial.println(" deg/s");
  }
  else
  {
    Serial.println("MPU6050 data unavailable.");
  }

  // --------------------------------------
  // MAX30102
  // --------------------------------------

  Serial.println();

  Serial.println("----- MAX30102 HEALTH DATA -----");

  if (!max30102Ready)
  {
    Serial.println("MAX30102 unavailable.");
  }

  else if (!fingerPresent)
  {
    Serial.println("Finger Status: NO FINGER");

    Serial.println("Heart Rate: --");

    Serial.println("SpO2: --");
  }

  else
  {
    Serial.println("Finger Status: DETECTED");

    // Heart rate
    Serial.print("Heart Rate: ");

    if (lastBeatTime != 0 &&
        millis() - lastBeatTime <= HEARTBEAT_TIMEOUT)
    {
      if (rateCount >= RATE_SIZE)
      {
        Serial.print(beatAvg);

        Serial.println(" BPM");
      }
      else
      {
        Serial.print("Collecting readings (");

        Serial.print(rateCount);

        Serial.println("/4)");
      }
    }
    else
    {
      Serial.println("Detecting heartbeat...");
    }

    // SpO2
    Serial.print("SpO2: ");

    if (!spo2Calculated)
    {
      Serial.print("Collecting samples (");

      Serial.print(spo2BufferCount);

      Serial.println("/100)");
    }

    else if (spo2Valid)
    {
      Serial.print(spo2);

      Serial.println(" %");
    }

    else
    {
      Serial.println("Invalid / Unstable");
    }
  }

  // --------------------------------------
  // FOOT POSITION / VIBRATION LOGIC
  // --------------------------------------

  Serial.println();
  Serial.println("----- POSITION / VIBRATION LOGIC -----");
  Serial.print("Pressure confirmed: ");
  Serial.println(pressureConfirmed ? "YES" : "NO");
  Serial.print("Position status: ");
  Serial.println(positionStateText());
  Serial.print("Roll: ");
  Serial.print(footRollDeg, 2);
  Serial.println(" deg");
  Serial.print("Pitch: ");
  Serial.print(footPitchDeg, 2);
  Serial.println(" deg");
  Serial.print("Stable duration: ");
  Serial.print(stableDurationMs / 1000.0, 1);
  Serial.println(" seconds");
  Serial.print("Motor output enabled: ");
  Serial.println(ENABLE_MOTOR_OUTPUT ? "YES" : "NO - LOGIC TEST ONLY");
  Serial.print("Motor command: ");
  Serial.println(motorActive ? "ON" : "OFF");

  Serial.println();

  Serial.println("====================================");
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop()
{
  // Keep Firebase authentication and queued network tasks running.
  if (firebaseStarted)
  {
    app.loop();

    // Attempt Wi-Fi reconnection periodically if connection is lost.
    if (WiFi.status() != WL_CONNECTED &&
        millis() - lastWifiReconnectAttempt >= 10000)
    {
      lastWifiReconnectAttempt = millis();
      WiFi.reconnect();
    }

    // Upload one complete sensor snapshot every 3 seconds.
    if (app.ready() &&
        millis() - lastFirebaseUpload >= FIREBASE_UPLOAD_INTERVAL)
    {
      lastFirebaseUpload = millis();
      uploadSensorDataToFirebase();
    }
  }

  // --------------------------------------
  // PROCESS MAX30102 DATA
  // --------------------------------------

  if (max30102Ready)
  {
    particleSensor.check();

    while (particleSensor.available())
    {
      uint32_t irValue = particleSensor.getIR();

      uint32_t redValue = particleSensor.getRed();

      particleSensor.nextSample();

      // Detect finger
      updateFingerDetection(irValue);

      if (fingerPresent)
      {
        // PBA algorithm: every effective 100 Hz sample
        processHeartRate(irValue);

        // Maxim algorithm: every fourth sample (25 Hz)
        sampleDivider++;

        if (sampleDivider >= SPO2_DECIMATION)
        {
          sampleDivider = 0;

          addSpO2Sample(irValue, redValue);
        }
      }
    }
  }

  // --------------------------------------
  // HEART RATE TIMEOUT
  // --------------------------------------

  if (fingerPresent &&
      lastBeatTime != 0 &&
      millis() - lastBeatTime > HEARTBEAT_TIMEOUT)
  {
    resetHeartRate();
  }

  // --------------------------------------
  // READ MPU6050 EVERY 50 ms
  // --------------------------------------

  if (mpuReady &&
      millis() - lastMPURead >= MPU_SAMPLE_INTERVAL)
  {
    lastMPURead = millis();

    readMPU6050();
  }

  // --------------------------------------
  // READ FSR402 EVERY 50 ms
  // --------------------------------------

  updatePressureStatus();

  // --------------------------------------
  // UPDATE POSITION / VIBRATION LOGIC
  // Run once for each fresh MPU6050 sample.
  // --------------------------------------

  if (millis() - lastPositionLogicSample >= MPU_SAMPLE_INTERVAL)
  {
    lastPositionLogicSample = millis();
    updateFootPositionLogic();
  }

  // End the one-second motor pulse without blocking sensor sampling.
  updateMotorPulse();

  // --------------------------------------
  // DISPLAY EVERY 3 SECONDS
  // --------------------------------------

  if (millis() - lastDisplayTime >= DISPLAY_INTERVAL)
  {
    lastDisplayTime = millis();

    displayAllSensors();
  }

  delay(1);
}
