#include <ESP32Servo.h>
#include <WiFi.h>

// ===== Wi-Fi AP for ESP32-CAM =====
const char* AP_SSID = "Belt_ESP32";
const char* AP_PASS = "CHANGE_ME";
const uint16_t CAM_PORT = 5000;
WiFiServer camServer(CAM_PORT);
WiFiClient camClient;
bool camConnected = false;

// ===== L298N =====
#define ENA_PIN       25
#define IN1_PIN       26
#define IN2_PIN       27
#define MOTOR_LEDC_CH 7

// ===== Servo =====
Servo myServo;
const int servoPin    = 13;
const int ANGLE_IDLE  = 0;
const int ANGLE_RED   = 30;
const int ANGLE_GREEN = 45;
const int ANGLE_BLUE  = 65;

// ===== Timing / speed (no ultrasonic: slow belt + continuous color polling) =====
uint8_t targetSpeed = 80;                    // slowest reliable speed
const uint8_t kickSpeed = 255;
const unsigned long kickDurationMs = 80;
const unsigned long POLL_INTERVAL_MS = 250;  // ask camera for color this often
const unsigned long SERVO_SETTLE_MS = 400;
const unsigned long PASS_MS = 2500;          // time for object to pass at slow speed
const unsigned long COOLDOWN_MS = 1500;      // ignore same detection after passing

bool beltRunning = false;
bool isKicking = false;
unsigned long kickStartTime = 0;
String serialBuffer = "";

enum SystemState {
  STATE_RUNNING,        // belt slow, polling camera for a color
  STATE_SERVO_SETTLE,   // servo moving to color angle, belt stopped briefly
  STATE_PASSING_OBJECT, // belt running, servo held at color angle
  STATE_COOLDOWN,       // servo back to idle, ignoring detections briefly
  STATE_MANUAL_STOP
};
SystemState systemState = STATE_RUNNING;
unsigned long stateTimer = 0;
unsigned long lastPoll = 0;
bool waitingReply = false;

void writeMotorPWM(uint8_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(ENA_PIN, duty);
#else
  ledcWrite(MOTOR_LEDC_CH, duty);
#endif
}

void updateWiFiClient() {
  if (camServer.hasClient()) {
    if (camClient) camClient.stop();
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    camClient = camServer.accept();
#else
    camClient = camServer.available();
#endif
    if (camClient) {
      camClient.setNoDelay(true);
      camConnected = true;
      waitingReply = false;
      Serial.println("ESP32-CAM Connected via Wi-Fi!");
    }
  }
  if (camConnected && (!camClient || !camClient.connected())) {
    camConnected = false;
    waitingReply = false;
    Serial.println("ESP32-CAM Disconnected!");
  }
}

void startBelt() {
  digitalWrite(IN1_PIN, HIGH);
  digitalWrite(IN2_PIN, LOW);
  writeMotorPWM(kickSpeed);
  kickStartTime = millis();
  isKicking = true;
  beltRunning = true;
}

void stopBelt() {
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  writeMotorPWM(0);
  beltRunning = false;
  isKicking = false;
}

void updateBelt() {
  if (beltRunning && isKicking && (millis() - kickStartTime >= kickDurationMs)) {
    writeMotorPWM(targetSpeed);
    isKicking = false;
  }
}

bool handleColorChar(char c) {
  c = toupper(c);
  if (c == 'R') {
    myServo.write(ANGLE_RED);
    Serial.println("Color: RED -> Servo 30");
  } else if (c == 'G') {
    myServo.write(ANGLE_GREEN);
    Serial.println("Color: GREEN -> Servo 45");
  } else if (c == 'B') {
    myServo.write(ANGLE_BLUE);
    Serial.println("Color: BLUE -> Servo 65");
  } else {
    return false;  // 'U' or anything else: keep polling
  }
  stopBelt();
  stateTimer = millis();
  systemState = STATE_SERVO_SETTLE;
  return true;
}

void setup() {
  Serial.begin(115200);
  myServo.setPeriodHertz(50);
  myServo.attach(servoPin, 500, 2400);
  myServo.write(ANGLE_IDLE);

  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(ENA_PIN, 40, 8);
#else
  ledcSetup(MOTOR_LEDC_CH, 40, 8);
  ledcAttachPin(ENA_PIN, MOTOR_LEDC_CH);
#endif

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  camServer.begin();

  startBelt();
  Serial.println("Belt + Servo + Wi-Fi AP Ready (NO ultrasonic, continuous color detection)");
  Serial.print("Wi-Fi SSID: "); Serial.print(AP_SSID);
  Serial.print(" | IP: "); Serial.print(WiFi.softAPIP());
  Serial.print(" | Port: "); Serial.println(CAM_PORT);
  Serial.println("Commands: [s] Start | [x] Stop | [+/-] Speed | [80-255] | Test Color: [r/g/b]");
}

void loop() {
  updateBelt();
  updateWiFiClient();
  unsigned long now = millis();

  if (systemState == STATE_RUNNING) {
    // read camera reply if any
    while (camClient && camClient.available() > 0) {
      char c = camClient.read();
      waitingReply = false;
      if (handleColorChar(c)) break;
    }
    // poll camera continuously
    if (systemState == STATE_RUNNING && camConnected && !waitingReply &&
        now - lastPoll >= POLL_INTERVAL_MS) {
      lastPoll = now;
      while (camClient.available() > 0) camClient.read();
      camClient.println('C');
      waitingReply = true;
    }
    if (waitingReply && now - lastPoll > 2000) waitingReply = false;  // reply timeout
  } else if (systemState == STATE_SERVO_SETTLE) {
    if (now - stateTimer >= SERVO_SETTLE_MS) {
      startBelt();
      stateTimer = now;
      systemState = STATE_PASSING_OBJECT;
      Serial.println("Belt RESUMED (passing object)...");
    }
  } else if (systemState == STATE_PASSING_OBJECT) {
    if (now - stateTimer >= PASS_MS) {
      myServo.write(ANGLE_IDLE);
      stateTimer = now;
      systemState = STATE_COOLDOWN;
      Serial.println("Object passed -> Servo IDLE, cooldown");
    }
  } else if (systemState == STATE_COOLDOWN) {
    while (camClient && camClient.available() > 0) camClient.read();  // drain
    if (now - stateTimer >= COOLDOWN_MS) {
      waitingReply = false;
      systemState = STATE_RUNNING;
      Serial.println("Ready for next object");
    }
  }

  while (Serial.available() > 0) {
    char c = Serial.read();
    if (systemState == STATE_RUNNING && (c == 'r' || c == 'R' || c == 'g' || c == 'G' || c == 'b' || c == 'B')) {
      handleColorChar(c);
    } else if (c == 's' || c == 'S') {
      myServo.write(ANGLE_IDLE);
      startBelt();
      systemState = STATE_RUNNING;
      Serial.print("Started at speed: "); Serial.println(targetSpeed);
    } else if (c == 'x' || c == 'X') {
      stopBelt();
      myServo.write(ANGLE_IDLE);
      systemState = STATE_MANUAL_STOP;
      Serial.println("Stopped manually -> Servo at IDLE");
    } else if (c == '+') {
      targetSpeed = min(255, targetSpeed + 10);
      if (beltRunning && !isKicking) writeMotorPWM(targetSpeed);
      Serial.print("Speed: "); Serial.println(targetSpeed);
    } else if (c == '-') {
      targetSpeed = max(60, targetSpeed - 10);
      if (beltRunning && !isKicking) writeMotorPWM(targetSpeed);
      Serial.print("Speed: "); Serial.println(targetSpeed);
    } else if (isDigit(c)) {
      serialBuffer += c;
    } else if ((c == '\n' || c == '\r') && serialBuffer.length() > 0) {
      int val = constrain(serialBuffer.toInt(), 0, 255);
      serialBuffer = "";
      if (val == 0) {
        stopBelt();
        myServo.write(ANGLE_IDLE);
        systemState = STATE_MANUAL_STOP;
        Serial.println("Stopped manually -> Servo at IDLE");
      } else {
        targetSpeed = val;
        if (systemState == STATE_MANUAL_STOP) {
          myServo.write(ANGLE_IDLE);
          startBelt();
          systemState = STATE_RUNNING;
        } else if (beltRunning && !isKicking) {
          writeMotorPWM(targetSpeed);
        }
        Serial.print("Speed set to: "); Serial.println(targetSpeed);
      }
    }
  }
}
