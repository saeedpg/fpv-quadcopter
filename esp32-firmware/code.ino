#include "esp_camera.h"
#include <WiFi.h>
#include <Wire.h>
#include <math.h>

#define CAMERA_MODEL_AI_THINKER

#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22
#define LED_GPIO_NUM      33

// پین‌های I2C برای MPU-6500 پس از آپلود (در زمان فلش کردن جدا شوند)
#define MPU_SDA_PIN        3
#define MPU_SCL_PIN        1
#define MPU_ADDR        0x68

const char* ssid = "FPV Quadcopter";
const char* password = "maximagination";

// پین‌های خروجی PWM تک‌پایه برای ۴ موتور کوادکوپتر (چیدمان X)
int gpM1_FL = 12; // جلو-چپ  (CW)
int gpM2_FR = 13; // جلو-راست (CCW)
int gpM3_RL = 14; // عقب-چپ   (CCW)
int gpM4_RR = 15; // عقب-راست  (CW)

String WiFiAddr = "";

// وضعیت مشترک بین سرور HTTP و حلقه PID
volatile int targetThrottle = 0;  // 0..255
volatile int targetYawCmd   = 0;  // -100..+100
volatile int targetPitchCmd = 0;  // -100..+100
volatile int targetRollCmd  = 0;  // -100..+100
volatile int motorPwmOut[4] = {0, 0, 0, 0};
volatile bool imuHealthy    = false;

static float gyroBiasX = 0.0f;
static float gyroBiasY = 0.0f;
static float gyroBiasZ = 0.0f;

static float estRollDeg  = 0.0f;
static float estPitchDeg = 0.0f;

static float pidRollInteg  = 0.0f;
static float pidPitchInteg = 0.0f;
static float pidYawInteg   = 0.0f;

void startCameraServer();

static bool mpuWriteByte(uint8_t reg, uint8_t data) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(data);
  return (Wire.endTransmission(true) == 0);
}

static bool mpuReadBytes(uint8_t startReg, uint8_t count, uint8_t* dest) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(startReg);
  if (Wire.endTransmission(false) != 0) return false;

  uint8_t readCount = Wire.requestFrom(MPU_ADDR, count, (uint8_t)true);
  if (readCount != count) return false;

  for (uint8_t i = 0; i < count; i++) {
    dest[i] = Wire.read();
  }
  return true;
}

static bool initMPU6500() {
  Wire.begin(MPU_SDA_PIN, MPU_SCL_PIN, 400000);
  delay(50);

  uint8_t whoAmI = 0;
  if (!mpuReadBytes(0x75, 1, &whoAmI)) {
    return false;
  }
  Serial.printf("MPU WHO_AM_I: 0x%02X\n", whoAmI);

  // خروج از Sleep و انتخاب کلاک خودکار
  if (!mpuWriteByte(0x6B, 0x01)) return false;
  delay(20);

  // تنظیم ژیروسکوپ روی ±500 dps => حساسیت 65.5 LSB/(deg/s)
  if (!mpuWriteByte(0x1B, 0x08)) return false;

  // تنظیم شتاب‌سنج روی ±4g => حساسیت 8192 LSB/g
  if (!mpuWriteByte(0x1C, 0x08)) return false;

  // فیلتر پایین‌گذر داخلی DLPF
  mpuWriteByte(0x1A, 0x03);
  mpuWriteByte(0x1D, 0x03);
  delay(50);

  // کالیبراسیون اولیه آفست ژیروسکوپ در حالت سکون
  const int samples = 250;
  long sumGx = 0, sumGy = 0, sumGz = 0;
  int validSamples = 0;
  uint8_t buf[14];

  for (int i = 0; i < samples; i++) {
    if (mpuReadBytes(0x3B, 14, buf)) {
      int16_t gx = (int16_t)((buf[8] << 8) | buf[9]);
      int16_t gy = (int16_t)((buf[10] << 8) | buf[11]);
      int16_t gz = (int16_t)((buf[12] << 8) | buf[13]);
      sumGx += gx;
      sumGy += gy;
      sumGz += gz;
      validSamples++;
    }
    delay(4);
  }

  if (validSamples < 50) return false;

  gyroBiasX = (float)sumGx / (float)validSamples;
  gyroBiasY = (float)sumGy / (float)validSamples;
  gyroBiasZ = (float)sumGz / (float)validSamples;

  if (mpuReadBytes(0x3B, 14, buf)) {
    float ax = ((int16_t)((buf[0] << 8) | buf[1])) / 8192.0f;
    float ay = ((int16_t)((buf[2] << 8) | buf[3])) / 8192.0f;
    float az = ((int16_t)((buf[4] << 8) | buf[5])) / 8192.0f;
    estRollDeg  = atan2f(ay, sqrtf(ax * ax + az * az)) * 57.29578f;
    estPitchDeg = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;
  }

  return true;
}

static float clampFloat(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static int clampInt(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static void applyMotorPwm(int m0, int m1, int m2, int m3) {
  motorPwmOut[0] = clampInt(m0, 0, 255);
  motorPwmOut[1] = clampInt(m1, 0, 255);
  motorPwmOut[2] = clampInt(m2, 0, 255);
  motorPwmOut[3] = clampInt(m3, 0, 255);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(gpM1_FL, motorPwmOut[0]);
  ledcWrite(gpM2_FR, motorPwmOut[1]);
  ledcWrite(gpM3_RL, motorPwmOut[2]);
  ledcWrite(gpM4_RR, motorPwmOut[3]);
#else
  analogWrite(gpM1_FL, motorPwmOut[0]);
  analogWrite(gpM2_FR, motorPwmOut[1]);
  analogWrite(gpM3_RL, motorPwmOut[2]);
  analogWrite(gpM4_RR, motorPwmOut[3]);
#endif
}

// تسک حلقه کنترل PID روی Core 0
static void pidControlTask(void* pvParameters) {
  (void)pvParameters;

  const float kpAngle = 1.4f;
  const float kiAngle = 0.05f;
  const float kdRate  = 0.22f;

  const float kpYawRate = 0.35f;
  const float kiYawRate = 0.02f;

  const float maxTargetAngleDeg = 25.0f;
  const float maxYawRateDps     = 120.0f;
  const float gyroScaleDps      = 65.5f;
  const float accelScaleG       = 8192.0f;
  const float alphaComplementary = 0.98f;

  TickType_t lastWake = xTaskGetTickCount();
  uint32_t lastMicros = micros();
  uint8_t imuBuf[14];

  while (true) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(5)); // ~200 Hz

    uint32_t nowMicros = micros();
    float dt = (nowMicros - lastMicros) / 1000000.0f;
    lastMicros = nowMicros;
    if (dt <= 0.0005f || dt > 0.05f) {
      dt = 0.005f;
    }

    int thr = clampInt(targetThrottle, 0, 255);
    int rCmd = clampInt(targetRollCmd, -100, 100);
    int pCmd = clampInt(targetPitchCmd, -100, 100);
    int yCmd = clampInt(targetYawCmd, -100, 100);

    if (thr < 10) {
      pidRollInteg  = 0.0f;
      pidPitchInteg = 0.0f;
      pidYawInteg   = 0.0f;
      applyMotorPwm(0, 0, 0, 0);
      continue;
    }

    if (!imuHealthy || !mpuReadBytes(0x3B, 14, imuBuf)) {
      int pMix = (int)(pCmd * 0.35f);
      int rMix = (int)(rCmd * 0.35f);
      int yMix = (int)(yCmd * 0.35f);
      applyMotorPwm(
        thr + pMix + rMix - yMix,
        thr + pMix - rMix + yMix,
        thr - pMix + rMix + yMix,
        thr - pMix - rMix - yMix
      );
      continue;
    }

    float ax = ((int16_t)((imuBuf[0] << 8) | imuBuf[1])) / accelScaleG;
    float ay = ((int16_t)((imuBuf[2] << 8) | imuBuf[3])) / accelScaleG;
    float az = ((int16_t)((imuBuf[4] << 8) | imuBuf[5])) / accelScaleG;

    float gxDps = (((int16_t)((imuBuf[8] << 8)  | imuBuf[9]))  - gyroBiasX) / gyroScaleDps;
    float gyDps = (((int16_t)((imuBuf[10] << 8) | imuBuf[11])) - gyroBiasY) / gyroScaleDps;
    float gzDps = (((int16_t)((imuBuf[12] << 8) | imuBuf[13])) - gyroBiasZ) / gyroScaleDps;

    float accelRollDeg  = atan2f(ay, sqrtf(ax * ax + az * az)) * 57.29578f;
    float accelPitchDeg = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;

    estRollDeg  = alphaComplementary * (estRollDeg  + gxDps * dt) + (1.0f - alphaComplementary) * accelRollDeg;
    estPitchDeg = alphaComplementary * (estPitchDeg + gyDps * dt) + (1.0f - alphaComplementary) * accelPitchDeg;

    float desiredRollDeg  = (rCmd / 100.0f) * maxTargetAngleDeg;
    float desiredPitchDeg = (pCmd / 100.0f) * maxTargetAngleDeg;
    float desiredYawRate  = (yCmd / 100.0f) * maxYawRateDps;

    float rollErr  = desiredRollDeg  - estRollDeg;
    float pitchErr = desiredPitchDeg - estPitchDeg;
    float yawErr   = desiredYawRate  - gzDps;

    pidRollInteg  = clampFloat(pidRollInteg  + rollErr  * dt, -40.0f, 40.0f);
    pidPitchInteg = clampFloat(pidPitchInteg + pitchErr * dt, -40.0f, 40.0f);
    pidYawInteg   = clampFloat(pidYawInteg   + yawErr   * dt, -40.0f, 40.0f);

    float rollOut  = kpAngle * rollErr  + kiAngle * pidRollInteg  - kdRate * gxDps;
    float pitchOut = kpAngle * pitchErr + kiAngle * pidPitchInteg - kdRate * gyDps;
    float yawOut   = kpYawRate * yawErr + kiYawRate * pidYawInteg;

    rollOut  = clampFloat(rollOut,  -70.0f, 70.0f);
    pitchOut = clampFloat(pitchOut, -70.0f, 70.0f);
    yawOut   = clampFloat(yawOut,   -60.0f, 60.0f);

    int pInt = (int)roundf(pitchOut);
    int rInt = (int)roundf(rollOut);
    int yInt = (int)roundf(yawOut);

    applyMotorPwm(
      thr + pInt + rInt - yInt,
      thr + pInt - rInt + yInt,
      thr - pInt + rInt + yInt,
      thr - pInt - rInt - yInt
    );
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(true);
  Serial.println();

  int motorPins[4] = {gpM1_FL, gpM2_FR, gpM3_RL, gpM4_RR};
  for (int i = 0; i < 4; i++) {
    pinMode(motorPins[i], OUTPUT);
    digitalWrite(motorPins[i], LOW);
  }

  imuHealthy = initMPU6500();
  Serial.printf("MPU-6500 ready: %s\n", imuHealthy ? "YES" : "NO");

  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size   = FRAMESIZE_CIF;
    config.jpeg_quality = 14;
    config.fb_count     = 2;
  } else {
    config.frame_size   = FRAMESIZE_QVGA;
    config.jpeg_quality = 15;
    config.fb_count     = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    return;
  }

  WiFi.softAP(ssid, password);
  IPAddress ip = WiFi.softAPIP();
  WiFiAddr = ip.toString();
  Serial.print("SoftAP URL: http://");
  Serial.println(WiFiAddr);

  startCameraServer();

  xTaskCreatePinnedToCore(
    pidControlTask,
    "pidControlTask",
    4096,
    NULL,
    configMAX_PRIORITIES - 1,
    NULL,
    0
  );
}

void loop() {
  delay(100);
}
