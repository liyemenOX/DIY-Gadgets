#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include "esp_sleep.h"

#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
#define SDA_PIN       6
#define SCL_PIN       7
#define ROTATE_180    false  


#define SWAP_XY       false
#define INVERT_X      false
#define INVERT_Y      false


#define IDLE_SLEEPY_MS         8000    
#define IDLE_SLEEP_MS          12000  
#define SLEEP_CHECK_US         250000ULL 

#define MOVE_ACCEL_THRESH      0.45f   
#define MOVE_GYRO_THRESH       0.25f   
#define VIBRATION_ACCEL_THRESH 5.20f   
#define SHAKE_GYRO_THRESH      2.80f   
#define SPIN_DIZZY_THRESH      5.80f   
#define ANGRY_JOLT_COUNT       4      
#define WAKE_ACCEL_THRESH      0.80f   
#define WAKE_GYRO_THRESH       0.55f   

enum FaceState {
  FACE_AWAKE = 0,
  FACE_BLINK,
  FACE_WINK,
  FACE_SURPRISED,
  FACE_ANGRY,
  FACE_DIZZY,
  FACE_HAPPY,
  FACE_DROWSY,
  FACE_ASLEEP
};

Adafruit_SH1106G display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

byte mpuAddr = 0;


float baseAx = 0.0f, baseAy = 0.0f;
float baseGx = 0.0f, baseGy = 0.0f, baseGz = 0.0f;


float smoothX = 0.0f;
float smoothY = 0.0f;


float prevAx = 0.0f, prevAy = 0.0f, prevAz = 0.0f;


unsigned long lastMoveTime    = 0;
unsigned long nextBlinkTime   = 0;
unsigned long blinkEndTime    = 0;
unsigned long surpriseEndTime = 0;
unsigned long angryEndTime    = 0;
unsigned long dizzyEndTime    = 0;
unsigned long happyEndTime    = 0;
unsigned long lastJoltTime    = 0;
int vibrationCount            = 0;
int blinkCounter              = 0;
bool isBlinking               = false;
bool blinkIsWink              = false;

byte findI2CAddress(byte addr1, byte addr2) {
  byte addrs[2] = {addr1, addr2};
  for (int i = 0; i < 2; i++) {
    Wire.beginTransmission(addrs[i]);
    if (Wire.endTransmission() == 0) return addrs[i];
  }
  return 0;
}

void writeMpuReg(byte reg, byte val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

byte readMpuReg(byte reg) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)mpuAddr, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0xFF;
}

bool initMpuRaw() {
  mpuAddr = findI2CAddress(0x68, 0x69);
  if (mpuAddr == 0) return false;

  
  writeMpuReg(0x6B, 0x00); 
  delay(50);
  writeMpuReg(0x1A, 0x04); 
  writeMpuReg(0x1B, 0x08); 
  writeMpuReg(0x1C, 0x08); 

  Serial.print("MPU found at 0x");
  Serial.print(mpuAddr, HEX);
  Serial.print(" WHO_AM_I=0x");
  Serial.println(readMpuReg(0x75), HEX);
  return true;
}

bool readMpu(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;

  if (Wire.requestFrom((uint8_t)mpuAddr, (uint8_t)14) != 14) {
    return false;
  }

  uint8_t buf[14];
  for (int i = 0; i < 14; i++) {
    buf[i] = Wire.read();
  }

  int16_t rawAx = (int16_t)((buf[0] << 8) | buf[1]);
  int16_t rawAy = (int16_t)((buf[2] << 8) | buf[3]);
  int16_t rawAz = (int16_t)((buf[4] << 8) | buf[5]);
 
  int16_t rawGx = (int16_t)((buf[8] << 8) | buf[9]);
  int16_t rawGy = (int16_t)((buf[10] << 8) | buf[11]);
  int16_t rawGz = (int16_t)((buf[12] << 8) | buf[13]);

  const float accelScale = 9.80665f / 8192.0f;
  const float gyroScale  = 0.01745329f / 65.5f;

  ax = rawAx * accelScale;
  ay = rawAy * accelScale;
  az = rawAz * accelScale;
  gx = rawGx * gyroScale;
  gy = rawGy * gyroScale;
  gz = rawGz * gyroScale;
  return true;
}

void showI2CDebugScreen() {
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SH110X_WHITE);
  display.setCursor(8, 4);
  display.println("NO GYRO!");

  display.setTextSize(1);
  display.setCursor(8, 28);
  display.print("I2C found: ");

  int found = 0;
  for (byte a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      if (found > 0) display.print(",");
      display.print("0x");
      if (a < 16) display.print("0");
      display.print(a, HEX);
      found++;
    }
  }
  if (found == 0) display.print("NONE");

  display.setCursor(8, 44);
  display.println("Check MPU SDA->6 SCL->7");
  display.display();
}

void calibrateSensor() {
  float sumAx = 0, sumAy = 0;
  float sumGx = 0, sumGy = 0, sumGz = 0;
  float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
  const int samples = 25;

  for (int i = 0; i < samples; i++) {
    readMpu(ax, ay, az, gx, gy, gz);
    sumAx += ax;
    sumAy += ay;
    sumGx += gx;
    sumGy += gy;
    sumGz += gz;
    delay(15);
  }

  baseAx = sumAx / samples;
  baseAy = sumAy / samples;
  baseGx = sumGx / samples;
  baseGy = sumGy / samples;
  baseGz = sumGz / samples;

  readMpu(prevAx, prevAy, prevAz, gx, gy, gz);
}

void drawThickLine(int x0, int y0, int x1, int y1, uint16_t color) {
  display.drawLine(x0, y0, x1, y1, color);
  display.drawLine(x0, y0 + 1, x1, y1 + 1, color);
  display.drawLine(x0 + 1, y0, x1 + 1, y1, color);
}

void drawHappyEye(int cx, int cy) {
  
  for (int t = 0; t < 3; t++) {
    display.drawLine(cx - 11, cy + 4 - t, cx, cy - 6 - t, SH110X_WHITE);
    display.drawLine(cx, cy - 6 - t, cx + 11, cy + 4 - t, SH110X_WHITE);
  }
}

void drawDizzyEye(int cx, int cy) {
 
  drawThickLine(cx - 9, cy - 9, cx + 9, cy + 9, SH110X_WHITE);
  drawThickLine(cx - 9, cy + 9, cx + 9, cy - 9, SH110X_WHITE);
}

void drawAngerMark(int x, int y) {
 
  display.drawLine(x,     y + 3, x + 3, y + 3, SH110X_WHITE);
  display.drawLine(x + 3, y,     x + 3, y + 3, SH110X_WHITE);
  display.drawLine(x + 6, y,     x + 6, y + 3, SH110X_WHITE);
  display.drawLine(x + 6, y + 3, x + 9, y + 3, SH110X_WHITE);
  display.drawLine(x,     y + 6, x + 3, y + 6, SH110X_WHITE);
  display.drawLine(x + 3, y + 6, x + 3, y + 9, SH110X_WHITE);
  display.drawLine(x + 6, y + 6, x + 9, y + 6, SH110X_WHITE);
  display.drawLine(x + 6, y + 6, x + 6, y + 9, SH110X_WHITE);
}

void drawMouth(int mx, int my, int state) {
  if (state == FACE_AWAKE || state == FACE_WINK) {
    
    drawThickLine(mx - 6, my - 1, mx - 3, my + 2, SH110X_WHITE);
    drawThickLine(mx - 3, my + 2, mx + 3, my + 2, SH110X_WHITE);
    drawThickLine(mx + 3, my + 2, mx + 6, my - 1, SH110X_WHITE);
  } else if (state == FACE_HAPPY) {
    
    display.fillRoundRect(mx - 8, my - 2, 16, 8, 4, SH110X_WHITE);
    display.fillRect(mx - 8, my - 2, 16, 3, SH110X_BLACK);
  } else if (state == FACE_SURPRISED) {
    
    display.drawCircle(mx, my + 1, 4, SH110X_WHITE);
    display.drawCircle(mx, my + 1, 3, SH110X_WHITE);
  } else if (state == FACE_ANGRY) {
    
    drawThickLine(mx - 7, my + 3, mx - 3, my - 1, SH110X_WHITE);
    drawThickLine(mx - 3, my - 1, mx + 3, my - 1, SH110X_WHITE);
    drawThickLine(mx + 3, my - 1, mx + 7, my + 3, SH110X_WHITE);
  } else if (state == FACE_DIZZY) {
   
    display.drawLine(mx - 8, my + 1, mx - 4, my - 2, SH110X_WHITE);
    display.drawLine(mx - 4, my - 2, mx,     my + 2, SH110X_WHITE);
    display.drawLine(mx,     my + 2, mx + 4, my - 2, SH110X_WHITE);
    display.drawLine(mx + 4, my - 2, mx + 8, my + 1, SH110X_WHITE);
  } else if (state == FACE_DROWSY || state == FACE_ASLEEP) {
    
    display.drawCircle(mx, my + 1, 2, SH110X_WHITE);
  } else {

    display.drawLine(mx - 4, my + 1, mx + 4, my + 1, SH110X_WHITE);
  }
}

void drawFace(int dx, int dy, int state) {
  display.clearDisplay();


  if (state == FACE_ANGRY) {
    dx += random(-2, 3);
    dy += random(-1, 2);
  } else if (state == FACE_DIZZY) {
    dx += random(-1, 2);
  }

  int lx = 40 + dx;
  int rx = 88 + dx;
  int ey = 25 + dy;

  
  int mx = 64 + (int)(dx * 0.55f);
  int my = 50 + (int)(dy * 0.45f);

  switch (state) {
    case FACE_BLINK:
      display.fillRoundRect(lx - 13, ey - 2, 26, 4, 2, SH110X_WHITE);
      display.fillRoundRect(rx - 13, ey - 2, 26, 4, 2, SH110X_WHITE);
      break;

    case FACE_WINK:
      display.fillRoundRect(lx - 12, ey - 14, 24, 28, 7, SH110X_WHITE);
      drawHappyEye(rx, ey);
      break;

    case FACE_SURPRISED:
      display.fillRoundRect(lx - 13, ey - 16, 26, 32, 11, SH110X_WHITE);
      display.fillRoundRect(rx - 13, ey - 16, 26, 32, 11, SH110X_WHITE);
      display.fillCircle(lx, ey, 3, SH110X_BLACK);
      display.fillCircle(rx, ey, 3, SH110X_BLACK);
      break;

    case FACE_ANGRY:
      display.fillRoundRect(lx - 12, ey - 12, 24, 24, 6, SH110X_WHITE);
      display.fillRoundRect(rx - 12, ey - 12, 24, 24, 6, SH110X_WHITE);
      
      display.fillTriangle(lx - 13, ey - 13, lx + 13, ey - 13, lx + 13, ey - 1, SH110X_BLACK);
      display.fillTriangle(rx - 13, ey - 13, rx + 13, ey - 13, rx - 13, ey - 1, SH110X_BLACK);
     
      if ((millis() / 200) % 2 == 0) {
        drawAngerMark(112, 4);
      }
      break;

    case FACE_DIZZY:
      drawDizzyEye(lx, ey);
      drawDizzyEye(rx, ey);
      break;

    case FACE_HAPPY:
      drawHappyEye(lx, ey);
      drawHappyEye(rx, ey);
      break;

    case FACE_DROWSY:
      display.fillRoundRect(lx - 13, ey - 4, 26, 10, 4, SH110X_WHITE);
      display.fillRoundRect(rx - 13, ey - 4, 26, 10, 4, SH110X_WHITE);
      break;

    case FACE_ASLEEP: {
      display.fillRoundRect(lx - 13, ey - 2, 26, 4, 2, SH110X_WHITE);
      display.fillRoundRect(rx - 13, ey - 2, 26, 4, 2, SH110X_WHITE);
      int phase = (millis() / 350) % 3;
      display.setTextSize(1);
      display.setTextColor(SH110X_WHITE);
      display.setCursor(102, 12 - phase * 3);
      display.print(phase == 0 ? "z" : (phase == 1 ? "zZ" : "zZz"));
      break;
    }

    case FACE_AWAKE:
    default:
      display.fillRoundRect(lx - 12, ey - 14, 24, 28, 7, SH110X_WHITE);
      display.fillRoundRect(rx - 12, ey - 14, 24, 28, 7, SH110X_WHITE);
      break;
  }

  drawMouth(mx, my, state);
  display.display();
}

void playBootAnimation() {

  drawFace(0, 0, FACE_BLINK);
  delay(220);

  drawFace(0, 0, FACE_DROWSY);
  delay(180);

  for (int i = 0; i < 2; i++) {
    drawFace(0, 0, FACE_AWAKE);
    delay(160);
    drawFace(0, 0, FACE_BLINK);
    delay(110);
  }

  
  drawFace(-8, 0, FACE_AWAKE);
  delay(220);
  drawFace(8, 0, FACE_AWAKE);
  delay(220);

 
  drawFace(0, 0, FACE_HAPPY);
  delay(450);
  drawFace(0, 0, FACE_AWAKE);
}

void enterSleepMode() {
  
  for (int i = 0; i < 4; i++) {
    drawFace(0, 2, FACE_ASLEEP);
    delay(320);
  }

  display.clearDisplay();
  display.display();
  display.oled_command(SH110X_DISPLAYOFF);

  float restAx = 0, restAy = 0, restAz = 0, gx = 0, gy = 0, gz = 0;
  readMpu(restAx, restAy, restAz, gx, gy, gz);

  while (true) {
    esp_sleep_enable_timer_wakeup(SLEEP_CHECK_US);
    esp_light_sleep_start();

    float ax = 0, ay = 0, az = 0;
    if (!readMpu(ax, ay, az, gx, gy, gz)) {
      Wire.begin(SDA_PIN, SCL_PIN);
      continue;
    }
    float dAccel = fabsf(ax - restAx) + fabsf(ay - restAy) + fabsf(az - restAz);
    float gyroMag = fabsf(gx - baseGx) + fabsf(gy - baseGy) + fabsf(gz - baseGz);
    if (dAccel > WAKE_ACCEL_THRESH || gyroMag > WAKE_GYRO_THRESH) {
      prevAx = ax;
      prevAy = ay;
      prevAz = az;
      break;
    }
  }

  display.oled_command(SH110X_DISPLAYON);
  smoothX = 0.0f;
  smoothY = 0.0f;
  vibrationCount = 0;
  lastMoveTime = millis();
  nextBlinkTime = lastMoveTime + random(2000, 4000);

  
  drawFace(0, 0, FACE_BLINK);
  delay(120);
  happyEndTime = millis() + 900;
}

void setup() {
  Serial.begin(115200);
  delay(1200);

  Wire.begin(SDA_PIN, SCL_PIN);

  byte oledAddr = findI2CAddress(0x3C, 0x3D);
  if (oledAddr == 0) {
    Serial.println("OLED NOT FOUND!");
    while (true) delay(1000);
  }

  display.begin(oledAddr, true);
  if (ROTATE_180) display.setRotation(2);
  delay(100);
  display.clearDisplay();
  display.display();

  if (!initMpuRaw()) {
    Serial.println("MPU NOT FOUND on 0x68 or 0x69!");
    showI2CDebugScreen();
    while (true) delay(1000);
  }

  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SH110X_WHITE);
  display.setCursor(10, 24);
  display.println("READY...");
  display.display();

  calibrateSensor();
  playBootAnimation();

  lastMoveTime = millis();
  nextBlinkTime = lastMoveTime + 2500;
}

void loop() {
  float ax = 0, ay = 0, az = 0, rawGx = 0, rawGy = 0, rawGz = 0;
  if (!readMpu(ax, ay, az, rawGx, rawGy, rawGz)) {
    delay(25);
    return;
  }

  unsigned long now = millis();

  
  float dAccel = fabsf(ax - prevAx) + fabsf(ay - prevAy) + fabsf(az - prevAz);
  prevAx = ax;
  prevAy = ay;
  prevAz = az;

  float gx = rawGx - baseGx;
  float gy = rawGy - baseGy;
  float gz = rawGz - baseGz;
  float gyroMag = fabsf(gx) + fabsf(gy) + fabsf(gz);

  if (dAccel > MOVE_ACCEL_THRESH || gyroMag > MOVE_GYRO_THRESH) {
    lastMoveTime = now;
  }

  if (gyroMag > SPIN_DIZZY_THRESH) {
    dizzyEndTime = now + 1800;
  } else if ((dAccel > VIBRATION_ACCEL_THRESH || gyroMag > SHAKE_GYRO_THRESH) &&
             (now - lastJoltTime > 220)) {
    if (now - lastJoltTime < 2500) {
      vibrationCount++;
    } else {
      vibrationCount = 1;
    }
    lastJoltTime = now;

    if (vibrationCount >= ANGRY_JOLT_COUNT) {
      angryEndTime = now + 3500;
      vibrationCount = 0;
    } else {
      surpriseEndTime = now + 750;
    }
  }


  if (vibrationCount > 0 && (now - lastJoltTime > 3000)) {
    vibrationCount = 0;
  }

  
  unsigned long idleTime = now - lastMoveTime;
  if (idleTime >= IDLE_SLEEP_MS) {
    enterSleepMode();
    return;
  }


  float tiltX = (ax - baseAx);
  float tiltY = (ay - baseAy);

  float rawX = tiltX * 1.8f + gz * 3.5f;
  float rawY = tiltY * 1.4f + gx * 3.0f;

  if (SWAP_XY) {
    float tmp = rawX;
    rawX = rawY;
    rawY = tmp;
  }
  if (INVERT_X) rawX = -rawX;
  if (INVERT_Y) rawY = -rawY;

  float targetX = constrain(rawX, -14.0f, 14.0f);
  float targetY = constrain(rawY, -9.0f, 9.0f);

  smoothX += (targetX - smoothX) * 0.30f;
  smoothY += (targetY - smoothY) * 0.30f;

  
  if (!isBlinking && now >= nextBlinkTime) {
    isBlinking = true;
    blinkCounter++;
    blinkIsWink = (blinkCounter % 4 == 0); 
    blinkEndTime = now + (blinkIsWink ? 240 : 110);
  }
  if (isBlinking && now >= blinkEndTime) {
    isBlinking = false;
    nextBlinkTime = now + random(2200, 4400);
  }

 
  int state = FACE_AWAKE;
  if (idleTime >= IDLE_SLEEPY_MS) {
    state = FACE_DROWSY;
  } else if (now < angryEndTime) {
    state = FACE_ANGRY;
  } else if (now < dizzyEndTime) {
    state = FACE_DIZZY;
  } else if (now < surpriseEndTime) {
    state = FACE_SURPRISED;
  } else if (now < happyEndTime) {
    state = FACE_HAPPY;
  } else if (isBlinking) {
    state = blinkIsWink ? FACE_WINK : FACE_BLINK;
  }

  drawFace((int)roundf(smoothX), (int)roundf(smoothY), state);
  delay(25);
}
