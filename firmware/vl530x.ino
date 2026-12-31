#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>

#if __has_include(<esp_arduino_version.h>)
  #include <esp_arduino_version.h>
#else
  #define ESP_ARDUINO_VERSION_MAJOR 2
#endif

// =====================================================
// 1. KONFIGURASI PIN AOD4184
// =====================================================

#define PIN_SDA          21
#define PIN_SCL          22
#define PIN_FAN_PWM      26   // Ke pin TRIG / PWM modul AOD4184

// =====================================================
// 2. KONFIGURASI PWM 12-BIT @ 1000 Hz
// =====================================================

#define PWM_FREQ         1000
#define PWM_RESOLUTION   12
#define PWM_CHANNEL      0

const uint32_t PWM_MAX = (1UL << PWM_RESOLUTION) - 1; // 4095

// =====================================================
// 3. BATAS DUTY KIPAS (PRESISI DESIMAL)
// =====================================================

// Rentang aktif San Ace di AOD4184 1000 Hz (Adaptor 12 V):
// dead-zone <=85%, aktif 85.0-88.0%, bias melayang ~86.0%.
// Bisa diubah live dari Serial Monitor: min 83.0 / max 88.5
float fanMinDuty = 83.0f;
float fanMaxDuty = 88.5f;

float fanDuty    = 0.0f;
bool  fanEnabled = false;

// =====================================================
// 4. KONFIGURASI SENSOR VL53L0X (CEPAT: 50 ms / 20 Hz)
// =====================================================

Adafruit_VL53L0X sensor;

// Filter Median 3 sampel + EMA (sesuai Bab 2.2 laporan)
const int FILTER_SIZE = 3;
uint16_t samples[FILTER_SIZE];
int sampleIndex = 0;
int sampleCount = 0;

const float EMA_ALPHA = 0.40f;
float filteredDistance = 0.0f;
uint16_t lastRawDistance = 0;
bool filterReady = false;

const uint16_t TUBE_MIN_MM = 20;
const uint16_t TUBE_MAX_MM = 600;

const unsigned long SENSOR_INTERVAL = 50; // ms (20 Hz)
unsigned long lastSensorRead = 0;

int invalidCount = 0;
const int INVALID_LIMIT = 15; // ~0.75 detik gagal berturut-turut -> failsafe

// =====================================================
// 5. KONFIGURASI PID
// =====================================================

// Sensor di ATAS tabung menghadap ke bawah:
//   jarak besar  = bola terlalu rendah -> naikkan duty
//   jarak kecil  = bola terlalu tinggi -> turunkan duty

float setpoint = 200.0f; // mm dari sensor ke bola

// Nilai PID Optimal hasil pengujian 12 V (SKM_Data_12V, sp = 200 mm / 38.0 cm)
float Kp = 0.006f;
float Ki = 0.002f;
float Kd = 0.005f;

float pidBias = 86.0f;   // duty melayang awal (%) pada adaptor 12 V

float pidIntegral     = 0.0f;
float prevMeasurement = 0.0f;
float filteredDeriv   = 0.0f;
const float DERIV_TF  = 0.05f; // konstanta filter derivatif (detik)

bool hasPrevMeas = false;
bool autoMode    = false;
bool csvMode     = false;

unsigned long lastPIDTime = 0;
unsigned long startTimeMs = 0;

// =====================================================
// 6. DRIVER PWM AOD4184
// =====================================================

bool beginFanPWM() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcAttach(PIN_FAN_PWM, PWM_FREQ, PWM_RESOLUTION);
#else
  double freq = ledcSetup(PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(PIN_FAN_PWM, PWM_CHANNEL);
  return freq > 0;
#endif
}

void writeRawPWM(uint32_t raw) {
  raw = constrain(raw, 0, PWM_MAX);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_FAN_PWM, raw);
#else
  ledcWrite(PWM_CHANNEL, raw);
#endif
}

void setFanPWM(float requestedDuty) {
  requestedDuty = constrain(requestedDuty, 0.0f, 100.0f);
  fanDuty = requestedDuty;

  if (!fanEnabled || requestedDuty <= 0.0f) {
    writeRawPWM(0);
    return;
  }

  uint32_t raw = (uint32_t)round((requestedDuty * PWM_MAX) / 100.0f);
  writeRawPWM(raw);
}

void fanON(float duty) {
  fanEnabled = true;
  setFanPWM(constrain(duty, 0.0f, 100.0f));
}

void fanOFF() {
  fanEnabled = false;
  fanDuty = 0.0f;
  writeRawPWM(0);
  Serial.println("KIPAS: OFF");
}

// =====================================================
// 7. FILTER MEDIAN 3 SAMPEL
// =====================================================

uint16_t medianFilter() {
  uint16_t sorted[FILTER_SIZE];
  for (int i = 0; i < sampleCount; i++) {
    sorted[i] = samples[i];
  }
  for (int i = 0; i < sampleCount - 1; i++) {
    for (int j = i + 1; j < sampleCount; j++) {
      if (sorted[j] < sorted[i]) {
        uint16_t tmp = sorted[i];
        sorted[i] = sorted[j];
        sorted[j] = tmp;
      }
    }
  }
  return sorted[sampleCount / 2];
}

// =====================================================
// 8. FAILSAFE SENSOR
// =====================================================

void sensorFailure() {
  invalidCount++;
  if (autoMode && invalidCount >= INVALID_LIMIT) {
    Serial.println("\nFAILSAFE: SENSOR TIDAK VALID. PID STOP, KIPAS OFF.");
    autoMode = false;
    fanOFF();
  }
}

// =====================================================
// 9. KONTROL PID
// =====================================================

void runPID() {
  if (!filterReady) return;

  unsigned long now = millis();
  float dt = (now - lastPIDTime) / 1000.0f;
  if (dt <= 0.0f) return;
  lastPIDTime = now;

  // Sensor di atas: jarak > setpoint berarti bola terlalu rendah
  float error = filteredDistance - setpoint;

  // Derivative-on-measurement (tanpa lonjakan saat setpoint berubah)
  if (hasPrevMeas) {
    float rawDeriv = (filteredDistance - prevMeasurement) / dt;
    float alphaD = DERIV_TF / (DERIV_TF + dt);
    filteredDeriv = alphaD * filteredDeriv + (1.0f - alphaD) * rawDeriv;
  } else {
    filteredDeriv = 0.0f;
    hasPrevMeas = true;
  }
  prevMeasurement = filteredDistance;

  // Hitung kandidat integral
  float candidateIntegral = pidIntegral + error * dt;
  candidateIntegral = constrain(candidateIntegral, -500.0f, 500.0f);

  float proposed =
      pidBias +
      (Kp * error) +
      (Ki * candidateIntegral) +
      (Kd * filteredDeriv);

  // Anti-windup (conditional integration)
  bool satHigh = (proposed > fanMaxDuty) && (error > 0.0f);
  bool satLow  = (proposed < fanMinDuty) && (error < 0.0f);

  if (!satHigh && !satLow) {
    pidIntegral = candidateIntegral;
  }

  float output =
      pidBias +
      (Kp * error) +
      (Ki * pidIntegral) +
      (Kd * filteredDeriv);

  output = constrain(output, fanMinDuty, fanMaxDuty);

  fanEnabled = true;
  setFanPWM(output);
}

// =====================================================
// 10. PEMBACAAN SENSOR VL53L0X
// =====================================================

void readSensor() {
  VL53L0X_RangingMeasurementData_t measurement = {};
  VL53L0X_Error apiError = sensor.rangingTest(&measurement, false);

  if (apiError != VL53L0X_ERROR_NONE) {
    if (!csvMode) {
      Serial.print("API ERROR: ");
      Serial.println((int)apiError);
    }
    sensorFailure();
    return;
  }

  if (measurement.RangeStatus != 0) {
    if (!csvMode) {
      Serial.print("JARAK TIDAK VALID | STATUS: ");
      Serial.println(measurement.RangeStatus);
    }
    sensorFailure();
    return;
  }

  uint16_t rawDistance = measurement.RangeMilliMeter;
  if (rawDistance < TUBE_MIN_MM || rawDistance > TUBE_MAX_MM) {
    if (!csvMode) {
      Serial.print("JARAK DI LUAR TABUNG: ");
      Serial.println(rawDistance);
    }
    sensorFailure();
    return;
  }

  invalidCount = 0;
  lastRawDistance = rawDistance;

  // Masukkan ke buffer median
  samples[sampleIndex] = rawDistance;
  sampleIndex = (sampleIndex + 1) % FILTER_SIZE;
  if (sampleCount < FILTER_SIZE) sampleCount++;

  if (sampleCount < FILTER_SIZE) {
    if (!csvMode) {
      Serial.print("Mengumpulkan sampel: ");
      Serial.print(sampleCount);
      Serial.print("/");
      Serial.println(FILTER_SIZE);
    }
    return;
  }

  float med = (float)medianFilter();
  if (!filterReady) {
    filteredDistance = med;
    filterReady = true;
  } else {
    filteredDistance = EMA_ALPHA * med + (1.0f - EMA_ALPHA) * filteredDistance;
  }

  if (autoMode) {
    runPID();
  }

  float error = filteredDistance - setpoint;
  if (csvMode) {
    Serial.print(millis() - startTimeMs);
    Serial.print(",");
    Serial.print(rawDistance);
    Serial.print(",");
    Serial.print(filteredDistance, 1);
    Serial.print(",");
    Serial.print(setpoint, 1);
    Serial.print(",");
    Serial.print(fanDuty, 2);
    Serial.print(",");
    Serial.println(error, 1);
  } else {
    Serial.print("RAW: ");
    Serial.print(rawDistance);
    Serial.print(" mm | FILT: ");
    Serial.print(filteredDistance, 1);
    Serial.print(" mm | SP: ");
    Serial.print(setpoint, 0);
    Serial.print(" | DUTY: ");
    Serial.print(fanDuty, 2);
    Serial.print("% | ");
    Serial.println(autoMode ? "AUTO" : "MANUAL");
  }
}

// =====================================================
// 11. PERINTAH SERIAL MONITOR
// =====================================================

void printHelp() {
  Serial.println("\n===== DAFTAR PERINTAH =====");
  Serial.println("on            : Nyalakan kipas di pidBias");
  Serial.println("off           : Matikan kipas");
  Serial.println("duty 91.5     : Set PWM manual (desimal bebas, 0-100)");
  Serial.println("manual        : Mode manual");
  Serial.println("auto          : Mode PID otomatis");
  Serial.println("sp 200        : Setpoint (mm dari sensor)");
  Serial.println("bias 91.5     : Duty melayang dasar (%)");
  Serial.println("min 90.0      : Batas bawah duty PID (%)");
  Serial.println("max 93.0      : Batas atas duty PID (%)");
  Serial.println("kp 0.010      : Atur Kp");
  Serial.println("ki 0.002      : Atur Ki");
  Serial.println("kd 0.003      : Atur Kd");
  Serial.println("csv           : On/off format CSV (untuk Excel/MATLAB)");
  Serial.println("status        : Lihat status & parameter");
  Serial.println("help          : Tampilkan bantuan ini");
  Serial.println("===========================");
}

void printStatus() {
  Serial.println("\n===== STATUS SISTEM =====");
  Serial.print("Sensor  : "); Serial.println(filterReady ? "READY" : "BELUM READY");
  Serial.print("Mode    : "); Serial.println(autoMode ? "AUTO PID" : "MANUAL");
  Serial.print("Kipas   : "); Serial.println(fanEnabled ? "ON" : "OFF");
  Serial.print("PWM     : AOD4184 GPIO26 | 1000 Hz | 12-bit (0-4095)");
  Serial.println();
  Serial.print("Jarak   : "); Serial.print(filteredDistance, 1); Serial.println(" mm");
  Serial.print("Setpoint: "); Serial.print(setpoint, 1); Serial.println(" mm");
  Serial.print("Duty    : "); Serial.print(fanDuty, 2); Serial.println("%");
  Serial.print("Bias    : "); Serial.print(pidBias, 2); Serial.println("%");
  Serial.print("Min/Max : "); Serial.print(fanMinDuty, 2); Serial.print("% / ");
  Serial.print(fanMaxDuty, 2); Serial.println("%");
  Serial.print("Kp / Ki / Kd : ");
  Serial.print(Kp, 4); Serial.print(" / ");
  Serial.print(Ki, 4); Serial.print(" / ");
  Serial.println(Kd, 4);
  Serial.println("=========================");
}

void processCommand() {
  if (!Serial.available()) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() == 0) return;

  if (cmd == "help") {
    printHelp();
  } else if (cmd == "status") {
    printStatus();
  } else if (cmd == "csv") {
    csvMode = !csvMode;
    if (csvMode) {
      startTimeMs = millis();
      Serial.println("t_ms,raw_mm,filt_mm,sp_mm,duty_pct,error_mm");
    } else {
      Serial.println("CSV MODE: OFF");
    }
  } else if (cmd == "on") {
    autoMode = false;
    fanON(pidBias);
    Serial.print("KIPAS: ON @ ");
    Serial.print(fanDuty, 2);
    Serial.println("%");
  } else if (cmd == "off") {
    autoMode = false;
    fanOFF();
  } else if (cmd == "manual") {
    autoMode = false;
    Serial.println("MODE MANUAL AKTIF");
  } else if (cmd.startsWith("duty ")) {
    autoMode = false;
    float d = constrain(cmd.substring(5).toFloat(), 0.0f, 100.0f);
    if (d <= 0.0f) {
      fanOFF();
    } else {
      fanON(d);
      Serial.print("DUTY MANUAL: ");
      Serial.print(fanDuty, 2);
      Serial.println("%");
    }
  } else if (cmd == "auto") {
    if (!filterReady) {
      Serial.println("AUTO DITOLAK: tunggu 3 sampel sensor valid.");
      return;
    }
    autoMode = true;
    pidIntegral = 0.0f;
    filteredDeriv = 0.0f;
    prevMeasurement = filteredDistance;
    hasPrevMeas = true;
    lastPIDTime = millis();
    fanON(constrain(pidBias, fanMinDuty, fanMaxDuty));
    Serial.println("MODE AUTO PID AKTIF");
  } else if (cmd.startsWith("sp ")) {
    float v = cmd.substring(3).toFloat();
    if (v >= TUBE_MIN_MM && v <= TUBE_MAX_MM) {
      setpoint = v;
      Serial.print("SETPOINT: "); Serial.print(setpoint, 1); Serial.println(" mm");
    } else {
      Serial.println("Setpoint harus 20 - 600 mm.");
    }
  } else if (cmd.startsWith("bias ")) {
    pidBias = constrain(cmd.substring(5).toFloat(), 0.0f, 100.0f);
    Serial.print("PID BIAS: "); Serial.print(pidBias, 2); Serial.println("%");
  } else if (cmd.startsWith("min ")) {
    float v = constrain(cmd.substring(4).toFloat(), 0.0f, 100.0f);
    if (v < fanMaxDuty) {
      fanMinDuty = v;
      Serial.print("FAN MIN: "); Serial.print(fanMinDuty, 2); Serial.println("%");
    } else {
      Serial.println("Min harus < Max.");
    }
  } else if (cmd.startsWith("max ")) {
    float v = constrain(cmd.substring(4).toFloat(), 0.0f, 100.0f);
    if (v > fanMinDuty) {
      fanMaxDuty = v;
      Serial.print("FAN MAX: "); Serial.print(fanMaxDuty, 2); Serial.println("%");
    } else {
      Serial.println("Max harus > Min.");
    }
  } else if (cmd.startsWith("kp ")) {
    Kp = cmd.substring(3).toFloat();
    Serial.print("Kp: "); Serial.println(Kp, 4);
  } else if (cmd.startsWith("ki ")) {
    Ki = cmd.substring(3).toFloat();
    Serial.print("Ki: "); Serial.println(Ki, 4);
  } else if (cmd.startsWith("kd ")) {
    Kd = cmd.substring(3).toFloat();
    Serial.print("Kd: "); Serial.println(Kd, 4);
  } else {
    Serial.println("Perintah tidak dikenal. Ketik help.");
  }
}

// =====================================================
// 12. SETUP & LOOP
// =====================================================

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  delay(500);

  Serial.println("\n=================================");
  Serial.println(" BALL & TUBE PID CONTROL SYSTEM");
  Serial.println(" ESP32 + VL53L0X + AOD4184");
  Serial.println(" PWM: 1000 Hz | 12-bit (0-4095)");
  Serial.println("=================================");

  if (!beginFanPWM()) {
    Serial.println("ERROR: PWM GAGAL!");
    while (true) delay(1000);
  }
  fanOFF();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);

  Serial.println("Memulai VL53L0X...");
  if (!sensor.begin(0x29, false, &Wire, Adafruit_VL53L0X::VL53L0X_SENSE_DEFAULT)) {
    Serial.println("ERROR: VL53L0X TIDAK TERDETEKSI!");
    while (true) delay(1000);
  }

  Serial.println("VL53L0X BERHASIL DIINISIALISASI!");
  printHelp();
}

void loop() {
  processCommand();

  unsigned long now = millis();
  if (now - lastSensorRead >= SENSOR_INTERVAL) {
    lastSensorRead = now;
    readSensor();
  }
}
