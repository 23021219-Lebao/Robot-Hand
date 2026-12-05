#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// ==========================================
// 1. THÔNG SỐ THUẬT TOÁN, DUY TRÌ LỰC & CHỐNG SỤT ÁP
// ==========================================
const int PALM_PIN = 39;
const int PALM_DETECT_THRESHOLD  = 1000;  // Lực lòng bàn tay phải > 1000 mới tự nắm
const int PALM_RELEASE_THRESHOLD = 900;   // Cao hơn nền nhiễu (700-800) để sẵn sàng lần nắm mới
const uint32_t PALM_STABILIZE_MS = 500;

// Chống nhiễu công tắc hành trình & thứ tự ngón cái
const uint32_t LIMIT_DEBOUNCE_MS = 30;
const uint32_t THUMB_MAX_WAIT_MS = 4000;

// Thông số mở tuần tự an toàn chống sụt áp
const uint32_t ALLO_GAP_MS     = 100;     // Nghỉ 100ms giữa các ngón để nguồn hồi áp
const uint32_t OPEN_RAMP_MS    = 150;     // Khởi động mềm tăng dần xung mở trong 150ms
const float OPEN_SPEED_RATIO   = 1.0f;    // Mở từng ngón 1 nên chạy đủ 100% openUs

const int MIN_FINGER_FSR = 200;
const int MAX_FINGER_FSR = 3500;
const uint32_t DATA_INTERVAL_MS = 100;

// Thông số vòng lặp PI duy trì lực (50Hz)
const uint32_t CTRL_UPDATE_MS = 20;
const int FORCE_DEADBAND      = 80;
const float HOLD_KP           = 0.25f;
const float HOLD_KI           = 0.60f;
const float HOLD_INIT_OFFSET  = 80.0f;
const float HOLD_MAX_RATIO    = 0.60f;

const int MG90_STEP_US = 5;
const uint32_t MG90_DELAY_MS = 15;
const float ALPHA = 0.35f;

float totalForceGain = 1.0f;
int defaultManualFsr = 1500;
bool autoGraspEnabled = false;
bool fsrStopEnabled   = true;

// ==========================================
// 2. CẤU TRÚC DỮ LIỆU 5 NGÓN (G -> Y -> R -> B -> O)
// ==========================================
enum FingerState { ST_IDLE, ST_GRASPING, ST_GRASPED, ST_OPENING };

struct Finger {
  char key;
  uint8_t fsrPin;
  uint8_t limitPin;
  uint8_t mg996Ch;
  uint8_t mg90Ch;
  int closeUs;
  int stopUs;
  int openUs;
  uint32_t closeTime;
  uint32_t openTime;
  float weight;

  FingerState state;
  uint32_t startTime;
  int targetForce;
  float fsrFiltered;
  float holdIntegral;
  uint32_t limitLowStart;
  int mg90CurrentUs;
  int mg90TargetUs;
  uint32_t mg90LastUpdate;
};

const int NUM_FINGERS = 5;
// Index 0: Cái (G) | Index 1..4: 4 ngón chính (Y, R, B, O)
Finger fingers[NUM_FINGERS] = {
  {'G', 36, 13, 2, 10, 1300, 1700, 2200, 1000, 1000, 0.12f, ST_IDLE, 0, 1500, 0.0f, 0.0f, 0, 1500, 1500, 0},
  {'Y', 33, 25, 0,  6,  850, 1675, 2500,  500, 1500, 0.22f, ST_IDLE, 0, 1500, 0.0f, 0.0f, 0, 1500, 1500, 0},
  {'R', 32, 26, 1,  9, 2100, 1650, 1225, 2000, 2000, 0.22f, ST_IDLE, 0, 1500, 0.0f, 0.0f, 0, 1500, 1500, 0},
  {'B', 35, 27, 4, 12, 2300, 1700,  800, 3000, 2000, 0.22f, ST_IDLE, 0, 1500, 0.0f, 0.0f, 0, 1500, 1500, 0},
  {'O', 34, 14, 3, 11, 2500, 1700,  700, 2000, 1500, 0.22f, ST_IDLE, 0, 1500, 0.0f, 0.0f, 0, 1500, 1500, 0}
};

Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

float palmFiltered = 0.0f;
bool palmReady = false;
bool palmStabilizing = false;
uint32_t palmDetectStart = 0;
long palmSampleSum = 0;
int palmSampleCount = 0;

// Hàng đợi mở tuần tự từng ngón cho ALLO
bool allOpenActive = false;
bool allOpenFingerStarted = false;
int allOpenIndex = 0;
uint32_t allOpenNextTime = 0;

// Biến điều khiển ngón cái (G) nắm sau 4 ngón chính
bool thumbWaiting = false;
uint32_t thumbWaitStart = 0;

int latchedPalmRef = 0;
int totalTargetForce = 0;
uint32_t lastDataTime = 0;
uint32_t lastCtrlTime = 0;
String serialBuf = "";

// ==========================================
// 3. HÀM HỖ TRỢ PHẦN CỨNG & TRẠNG THÁI
// ==========================================
void setPulse(uint8_t channel, int us) {
  uint32_t duty16 = (uint32_t)us * 65535UL / 20000UL;
  uint16_t tick = (uint16_t)constrain((long)(duty16 >> 4), 0L, 4095L);
  pca.setPWM(channel, 0, tick);
}

int findFinger(char key) {
  for (int i = 0; i < NUM_FINGERS; i++) {
    if (fingers[i].key == key) return i;
  }
  return -1;
}

const char* stateToStr(FingerState st) {
  switch (st) {
    case ST_GRASPING: return "GRASPING";
    case ST_GRASPED:  return "GRASPED";
    case ST_OPENING:  return "OPENING";
    default:          return "IDLE";
  }
}

void startAdaptiveGrasp(int refForce, uint32_t nowMs) {
  allOpenActive = false;
  latchedPalmRef = refForce;
  totalTargetForce = (int)(refForce * totalForceGain);

  for (int i = 0; i < NUM_FINGERS; i++) {
    int tVal = (int)(totalTargetForce * fingers[i].weight);
    fingers[i].targetForce = constrain(tVal, MIN_FINGER_FSR, MAX_FINGER_FSR);
  }

  // 4 ngón chính (Y, R, B, O) nắm trước
  for (int i = 1; i < NUM_FINGERS; i++) {
    if (fingers[i].state == ST_IDLE) {
      fingers[i].state = ST_GRASPING;
      fingers[i].startTime = nowMs;
      fingers[i].holdIntegral = 0.0f;
      setPulse(fingers[i].mg996Ch, fingers[i].closeUs);
    }
  }

  // Ngón cái (G) chờ nắm sau cùng
  thumbWaiting = true;
  thumbWaitStart = nowMs;

  Serial.printf("MSG:CHOT MOC=%d | K=%.2f | Tong=%d -> 4 NGON CHINH NAM TRUOC\n",
                latchedPalmRef, totalForceGain, totalTargetForce);
}

void commandServo(int idx, char action, uint32_t nowMs) {
  if (idx < 0 || idx >= NUM_FINGERS) return;
  Finger &f = fingers[idx];

  if (action == 'C') {
    if (idx == 0) thumbWaiting = false;
    if (latchedPalmRef == 0) f.targetForce = defaultManualFsr;
    f.state = ST_GRASPING;
    f.startTime = nowMs;
    f.holdIntegral = 0.0f;
    setPulse(f.mg996Ch, f.closeUs);
    Serial.printf("MSG:[%c] GAP VAO (Dich=%d)\n", f.key, f.targetForce);
  } else if (action == 'O') {
    if (idx == 0) thumbWaiting = false;
    f.state = ST_OPENING;
    f.startTime = nowMs;
    f.holdIntegral = 0.0f;
    f.limitLowStart = 0;
    setPulse(f.mg996Ch, f.stopUs);
    Serial.printf("MSG:[%c] DANG MO...\n", f.key);
  } else if (action == 'S') {
    if (idx == 0) thumbWaiting = false;
    f.state = ST_IDLE;
    f.holdIntegral = 0.0f;
    f.limitLowStart = 0;
    setPulse(f.mg996Ch, f.stopUs);
    Serial.printf("MSG:[%c] DUNG\n", f.key);
  }
}

// ==========================================
// 4. XỬ LÝ LỆNH TỪ DK.PY QUA SERIAL
// ==========================================
void processCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.length() == 0) return;

  uint32_t nowMs = millis();

  if (cmd == "ALLC") {
    allOpenActive = false;
    thumbWaiting = false;
    for (int i = 0; i < NUM_FINGERS; i++) commandServo(i, 'C', nowMs);
  } else if (cmd == "ALLO") {
    thumbWaiting = false;
    palmStabilizing = false;
    latchedPalmRef = 0;
    totalTargetForce = 0;

    // 1. Cắt ngay lực ghìm toàn bộ 5 servo về stopUs
    for (int i = 0; i < NUM_FINGERS; i++) {
      fingers[i].state = ST_IDLE;
      fingers[i].holdIntegral = 0.0f;
      fingers[i].limitLowStart = 0;
      setPulse(fingers[i].mg996Ch, fingers[i].stopUs);
    }

    // 2. Mở tuần tự từng ngón 1 (G -> Y -> R -> B -> O)
    allOpenActive = true;
    allOpenFingerStarted = false;
    allOpenIndex = 0;
    allOpenNextTime = millis() + ALLO_GAP_MS;
    Serial.println("MSG:ALLO -> MO TUAN TU TUNG NGON");
  } else if (cmd == "ALLS") {
    allOpenActive = false;
    thumbWaiting = false;
    palmStabilizing = false;
    autoGraspEnabled = false;
    palmReady = false;
    for (int i = 0; i < NUM_FINGERS; i++) commandServo(i, 'S', nowMs);
    Serial.println("MSG:DUNG KHAN CAP -> DA TAT TU DONG NAM");
  } else if (cmd.startsWith("AUTO ")) {
    autoGraspEnabled = (cmd.substring(5).toInt() == 1);
    palmStabilizing = false;
    thumbWaiting = false;
    palmReady = autoGraspEnabled;
    Serial.printf("MSG:Tu dong nam=%s\n", autoGraspEnabled ? "BAT" : "TAT");
  } else if (cmd.startsWith("FSRSTOP ")) {
    fsrStopEnabled = (cmd.substring(8).toInt() == 1);
    if (!fsrStopEnabled) {
      for (int i = 0; i < NUM_FINGERS; i++) {
        if (fingers[i].state == ST_GRASPED) {
          fingers[i].state = ST_IDLE;
          fingers[i].holdIntegral = 0.0f;
          setPulse(fingers[i].mg996Ch, fingers[i].stopUs);
        }
      }
    }
    Serial.printf("MSG:Giu luc theo FSR=%s\n", fsrStopEnabled ? "BAT" : "TAT");
  } else if (cmd.startsWith("K ")) {
    float val = cmd.substring(2).toFloat();
    if (val > 0.0f) {
      totalForceGain = val;
      Serial.printf("MSG:Cap nhat K=%.2f\n", totalForceGain);
    }
  } else if (cmd.startsWith("THR ")) {
    int val = cmd.substring(4).toInt();
    if (val > 0) {
      defaultManualFsr = val;
      for (int i = 0; i < NUM_FINGERS; i++) {
        if (latchedPalmRef == 0) fingers[i].targetForce = defaultManualFsr;
      }
      Serial.printf("MSG:Nguong FSR thu cong=%d\n", defaultManualFsr);
    }
  } else if (cmd.startsWith("W ")) {
    float v[NUM_FINGERS];
    if (sscanf(cmd.c_str(), "W %f %f %f %f %f", &v[0], &v[1], &v[2], &v[3], &v[4]) == 5) {
      float sum = v[0] + v[1] + v[2] + v[3] + v[4];
      if (sum > 0.0f) {
        for (int i = 0; i < NUM_FINGERS; i++) fingers[i].weight = v[i] / sum;
        Serial.println("MSG:Cap nhat trong so W thanh cong");
      }
    }
  } else if (cmd.startsWith("ALLA") && cmd.length() > 4) {
    int target = constrain(cmd.substring(4).toInt(), 70, 110);
    int targetUs = 500 + (target * 2000) / 180;
    for (int i = 0; i < NUM_FINGERS; i++) fingers[i].mg90TargetUs = targetUs;
  } else if (cmd.length() >= 3 && cmd.charAt(1) == 'A') {
    int idx = findFinger(cmd.charAt(0));
    if (idx >= 0) {
      int minAng = (idx == 0) ? 0 : 70;     // Ngón cái (G): 0° - 180°
      int maxAng = (idx == 0) ? 180 : 110;  // 4 ngón còn lại: 70° - 110°
      int target = constrain(cmd.substring(2).toInt(), minAng, maxAng);
      fingers[idx].mg90TargetUs = 500 + (target * 2000) / 180;
    }
  } else if (cmd.length() == 2) {
    int idx = findFinger(cmd.charAt(0));
    char act = cmd.charAt(1);
    if (idx >= 0 && (act == 'C' || act == 'O' || act == 'S')) {
      allOpenActive = false;
      commandServo(idx, act, nowMs);
    }
  }
}

// ==========================================
// 5. SETUP & LOOP
// ==========================================
void setup() {
  Serial.begin(115200);
  serialBuf.reserve(64);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  Wire.begin(21, 22);
  pca.begin();
  pca.setOscillatorFrequency(25000000);
  pca.setPWMFreq(50);
  Wire.setClock(400000);
  delay(10);

  palmFiltered = (float)analogRead(PALM_PIN);
  for (int i = 0; i < NUM_FINGERS; i++) {
    pinMode(fingers[i].limitPin, INPUT_PULLUP);
    fingers[i].fsrFiltered = (float)analogRead(fingers[i].fsrPin);
    setPulse(fingers[i].mg996Ch, fingers[i].stopUs);
    setPulse(fingers[i].mg90Ch, fingers[i].mg90CurrentUs);
  }

  Serial.println("MSG:ESP32 SAN SANG (PALM > 1000 | G: 0-180)");
}

void loop() {
  // 1. Đọc lệnh Serial không chặn
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialBuf.length() > 0) {
        processCommand(serialBuf);
        serialBuf = "";
      }
    } else if (c >= 32 && c <= 126) {
      if (serialBuf.length() < 60) serialBuf += c;
    }
  }

  // 2. Đọc & lọc mượt 6 cảm biến FSR
  palmFiltered = ALPHA * (float)analogRead(PALM_PIN) + (1.0f - ALPHA) * palmFiltered;
  int palmVal = (int)palmFiltered;

  int fVals[NUM_FINGERS];
  for (int i = 0; i < NUM_FINGERS; i++) {
    fingers[i].fsrFiltered = ALPHA * (float)analogRead(fingers[i].fsrPin) + (1.0f - ALPHA) * fingers[i].fsrFiltered;
    fVals[i] = (int)fingers[i].fsrFiltered;
  }

  uint32_t now = millis();

  // 3. Tự động chốt mốc & nắm (yêu cầu lực lòng bàn tay > 1000)
  if (autoGraspEnabled && !allOpenActive) {
    if (palmVal <= PALM_RELEASE_THRESHOLD) {
      palmReady = true;
      palmStabilizing = false;
    } else if (palmReady && palmVal > PALM_DETECT_THRESHOLD) {
      bool allIdle = true;
      for (int i = 0; i < NUM_FINGERS; i++) {
        if (fingers[i].state != ST_IDLE) {
          allIdle = false;
          break;
        }
      }
      if (allIdle) {
        if (!palmStabilizing) {
          palmStabilizing = true;
          palmDetectStart = now;
          palmSampleSum = palmVal;
          palmSampleCount = 1;
        } else {
          palmSampleSum += palmVal;
          palmSampleCount++;
          if ((int32_t)(now - palmDetectStart) >= (int32_t)PALM_STABILIZE_MS) {
            int avgRef = (int)(palmSampleSum / palmSampleCount);
            palmStabilizing = false;
            palmReady = false;
            startAdaptiveGrasp(avgRef, now);
          }
        }
      }
    } else {
      palmStabilizing = false;
    }
  }

  // 4. Quản lý hàng đợi mở tuần tự từng ngón (ALLO)
  if (allOpenActive) {
    if (!allOpenFingerStarted) {
      if ((int32_t)(now - allOpenNextTime) >= 0) {
        commandServo(allOpenIndex, 'O', now);
        allOpenFingerStarted = true;
      }
    } else {
      if (fingers[allOpenIndex].state != ST_OPENING) {
        allOpenIndex++;
        allOpenFingerStarted = false;
        allOpenNextTime = now + ALLO_GAP_MS;
        if (allOpenIndex >= NUM_FINGERS) {
          allOpenActive = false;
          Serial.println("MSG:HOAN THANH MO TAT CA 5 NGON");
        }
      }
    }
  }

  // Cập nhật lại now để đảm bảo luôn >= startTime
  now = millis();

  // 5. Chuyển trạng thái 5 servo gốc (MG996R)
  for (int i = 0; i < NUM_FINGERS; i++) {
    Finger &f = fingers[i];
    if (f.state == ST_GRASPING) {
      if (fsrStopEnabled && fVals[i] >= f.targetForce) {
        f.state = ST_GRASPED;
        f.holdIntegral = HOLD_INIT_OFFSET;
        Serial.printf("MSG:[%c] DAT LUC (%d/%d) -> GIU LUC\n", f.key, fVals[i], f.targetForce);
      }
    } else if (f.state == ST_OPENING) {
      if (digitalRead(f.limitPin) == LOW) {
        if (f.limitLowStart == 0) f.limitLowStart = now;
        if ((int32_t)(now - f.limitLowStart) >= (int32_t)LIMIT_DEBOUNCE_MS) {
          f.state = ST_IDLE;
          f.holdIntegral = 0.0f;
          f.limitLowStart = 0;
          setPulse(f.mg996Ch, f.stopUs);
          Serial.printf("MSG:[%c] CHAM LIMIT SWITCH -> DUNG MO\n", f.key);
        }
      } else {
        f.limitLowStart = 0;
      }

      if (f.state == ST_OPENING && (int32_t)(now - f.startTime) >= (int32_t)(f.openTime + 2500UL)) {
        f.state = ST_IDLE;
        f.holdIntegral = 0.0f;
        f.limitLowStart = 0;
        setPulse(f.mg996Ch, f.stopUs);
        Serial.printf("MSG:[%c] DUNG MO (TIMEOUT)\n", f.key);
      }
    }
  }

  // 5.5. Kích hoạt ngón cái (G) nắm cuối cùng sau khi 4 ngón chính đã nắm xong
  if (thumbWaiting) {
    bool fourMainGrasped = true;
    for (int i = 1; i < NUM_FINGERS; i++) {
      if (fingers[i].state != ST_GRASPED) {
        fourMainGrasped = false;
        break;
      }
    }
    bool waitTimeout = (THUMB_MAX_WAIT_MS > 0) && ((int32_t)(now - thumbWaitStart) >= (int32_t)THUMB_MAX_WAIT_MS);
    if (fourMainGrasped || waitTimeout) {
      thumbWaiting = false;
      if (fingers[0].state == ST_IDLE) {
        fingers[0].state = ST_GRASPING;
        fingers[0].startTime = now;
        fingers[0].holdIntegral = 0.0f;
        setPulse(fingers[0].mg996Ch, fingers[0].closeUs);
        Serial.println(fourMainGrasped ? "MSG:[G] 4 NGON DA NAM -> NGON CAI BAT DAU NAM"
                                       : "MSG:[G] HET THOI GIAN CHO -> NGON CAI BAT DAU NAM");
      }
    }
  }

  // 6. Vòng điều khiển 50Hz: PI duy trì lực (GRASPED) + Khởi động mềm khi mở (OPENING)
  if ((int32_t)(now - lastCtrlTime) >= (int32_t)CTRL_UPDATE_MS) {
    lastCtrlTime = now;
    float dt = CTRL_UPDATE_MS / 1000.0f;

    for (int i = 0; i < NUM_FINGERS; i++) {
      Finger &f = fingers[i];

      if (f.state == ST_GRASPED && fsrStopEnabled) {
        int err = f.targetForce - fVals[i];
        int deltaClose = f.closeUs - f.stopUs;
        int dir = (deltaClose >= 0) ? 1 : -1;
        float maxOffset = abs(deltaClose) * HOLD_MAX_RATIO;

        float pTerm = 0.0f;
        if (abs(err) > FORCE_DEADBAND) {
          pTerm = err * HOLD_KP;
          f.holdIntegral += err * HOLD_KI * dt;
          f.holdIntegral = constrain(f.holdIntegral, 0.0f, maxOffset);
        }

        float totalOffset = constrain(pTerm + f.holdIntegral, 0.0f, maxOffset);
        setPulse(f.mg996Ch, f.stopUs + dir * (int)totalOffset);

      } else if (f.state == ST_OPENING) {
        int32_t elapsed = (int32_t)(now - f.startTime);
        if (elapsed < 0) elapsed = 0;
        float ramp = (elapsed >= (int32_t)OPEN_RAMP_MS) ? 1.0f : ((float)elapsed / (float)OPEN_RAMP_MS);
        int openPulse = f.stopUs + (int)((f.openUs - f.stopUs) * OPEN_SPEED_RATIO * ramp);
        setPulse(f.mg996Ch, openPulse);
      }
    }
  }

  // 7. Quét mịn 5 servo đầu ngón (MG90)
  for (int i = 0; i < NUM_FINGERS; i++) {
    Finger &f = fingers[i];
    if (f.mg90CurrentUs != f.mg90TargetUs) {
      if ((int32_t)(now - f.mg90LastUpdate) >= (int32_t)MG90_DELAY_MS) {
        int diff = f.mg90TargetUs - f.mg90CurrentUs;
        if (abs(diff) <= MG90_STEP_US) {
          f.mg90CurrentUs = f.mg90TargetUs;
        } else {
          f.mg90CurrentUs += (diff > 0) ? MG90_STEP_US : -MG90_STEP_US;
        }
        setPulse(f.mg90Ch, f.mg90CurrentUs);
        f.mg90LastUpdate = now;
      }
    }
  }

  // 8. Gửi gói dữ liệu 24 trường lên DK.py mỗi 100ms
  if ((int32_t)(now - lastDataTime) >= (int32_t)DATA_INTERVAL_MS) {
    lastDataTime = now;
    Serial.printf("DATA,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%s,%s,%s,%s,%s\n",
      palmVal, latchedPalmRef, totalTargetForce,
      fVals[0], fVals[1], fVals[2], fVals[3], fVals[4],
      fingers[0].targetForce, fingers[1].targetForce, fingers[2].targetForce, fingers[3].targetForce, fingers[4].targetForce,
      digitalRead(fingers[0].limitPin) == LOW ? 1 : 0,
      digitalRead(fingers[1].limitPin) == LOW ? 1 : 0,
      digitalRead(fingers[2].limitPin) == LOW ? 1 : 0,
      digitalRead(fingers[3].limitPin) == LOW ? 1 : 0,
      digitalRead(fingers[4].limitPin) == LOW ? 1 : 0,
      stateToStr(fingers[0].state), stateToStr(fingers[1].state), stateToStr(fingers[2].state),
      stateToStr(fingers[3].state), stateToStr(fingers[4].state)
    );
  }

  delay(1);
}