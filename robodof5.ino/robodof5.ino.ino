#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <HardwareSerial.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// Servos
Servo myServo;
Servo servoR2;
Servo servoL2;
Servo servoRearRight;

// SIM800L on UART1 (ESP32-C3 pins RX=10, TX=9)
HardwareSerial sim800(1);

bool isAwake = true;
bool faceDrawn = false;
bool sim800Ready = false;
String smsBuffer = "";
String senderNumber = "+639199286468"; // your number in +63 format

int lastAngleL3 = -1;
unsigned long lastInteraction = 0;
unsigned long lastSMSPoll = 0;
unsigned long lastSimCheck = 0;

// Function declarations
void syncAllServos(int angle);
void sitPose();
void standPose();
void drawFace();
void sendSMSReply(String message);
void parseSMSBuffer();
void checkSIM800();
void sim800Init();
void walk(Servo& myservo, int angle, int delayy);

// BLE handler
class CommandCallback : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* characteristic) override {
    if (!isAwake) {
      Serial.println("Ignored BLE command — dog is sleeping");
      return;
    }

    String value = characteristic->getValue().c_str();
    Serial.print("Received BLE command: ");
    Serial.println(value);

    lastInteraction = millis();

    if (value.startsWith("L3:")) {
      int comma = value.indexOf(',');
      if (comma != -1) {
        int y = value.substring(comma + 1).toInt();
        int angle = map(y, -50, 50, 0, 180);
        angle = constrain(angle, 0, 180);

        if (angle != lastAngleL3) {
          syncAllServos(angle);
          lastAngleL3 = angle;
          Serial.printf("🎮 L3 Y:%d → All Servos Synced to %d°\n", y, angle);
        }
      }
    } else if (value == "D_UP") {
      walk(servoL2, 130, 100);
      walk(servoR2, 50, 100);
      walk(servoL2, 90, 100);
      walk(servoR2, 90, 100);
      walk(myServo, 40, 100);
      walk(servoRearRight, 120, 100);
      walk(myServo, 90, 100);
      walk(servoRearRight, 75, 100);
    } else if (value == "D_DOWN") {
      walk(servoL2, 50, 100);
      walk(servoR2, 130, 100);
      walk(servoL2, 90, 100);
      walk(servoR2, 90, 100);
      walk(myServo, 130, 100);
      walk(servoRearRight, 50, 100);
      walk(myServo, 90, 100);
      walk(servoRearRight, 90, 100);
    } else if (value == "CROSS") {
      sitPose();
      Serial.println("CROSS → Sit pose");
    } else if (value == "CIRCLE") {
      standPose();
      Serial.println("CIRCLE → Neutral pose");
    } else if (value == "TRIANGLE") {
      myServo.write(90);
      servoL2.write(90);
      servoR2.write(0);
      servoRearRight.write(180);
      Serial.println("TRIANGLE → Mixed pose");
    } else if (value == "SQUARE") {
      myServo.write(90);
      servoL2.write(90);
      servoR2.write(180);
      servoRearRight.write(0);
      Serial.println("SQUARE → Mixed pose");
    }
  }
};

void setup() {
  Serial.begin(115200);
  Serial.println("🐶 Starting BLE + OLED + SIM800L setup...");

  // OLED
  Wire.begin(4, 3);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("❌ OLED init failed");
    while (true) delay(1);
  }
  display.clearDisplay();
  display.display();

  // Servos
  myServo.attach(21);
  servoR2.attach(20);
  servoL2.attach(5);
  servoRearRight.attach(6);
  syncAllServos(90);

  // SIM800L
  sim800Init();

  // BLE
  BLEDevice::init("ESP32");
  BLEServer* server = BLEDevice::createServer();
  BLEService* service = server->createService("12345678-1234-1234-1234-123456789abc");
  BLECharacteristic* charac = service->createCharacteristic(
    "12345678-1234-1234-1234-123456789def",
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  charac->setCallbacks(new CommandCallback());
  charac->setValue("Ready");
  service->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID("12345678-1234-1234-1234-123456789abc");
  adv->start();

  isAwake = true;
  faceDrawn = false;
  standPose();
  drawFace();

  Serial.println("✅ ESP32 BLE + SIM800L ready and advertising");
}

void loop() {
  if (isAwake && millis() - lastInteraction > 10000 && !faceDrawn) drawFace();

  if (sim800Ready && millis() - lastSimCheck > 1500) {
    checkSIM800();
    lastSimCheck = millis();
  }

  delay(10);
}

// SIM800L initialization
void sim800Init() {
  sim800.begin(9600, SERIAL_8N1, 10, 9);
  delay(500);
  Serial.println("📡 Initializing SIM800L...");

  sim800.println("AT");
  delay(500);
  sim800.println("ATE0"); // echo off
  delay(200);
  sim800.println("AT+CMGF=1"); // text mode
  delay(200);
  sim800.println("AT+CNMI=2,2,0,0,0"); // push new SMS directly
  delay(200);
  sim800.println("AT+CSCS=\"GSM\"");
  delay(200);
  sim800.println("AT+CPMS=\"SM\",\"SM\",\"SM\"");
  delay(200);
  sim800.println("AT+CMGD=1,4");
  delay(200);

  sim800Ready = true;
  Serial.println("✅ SIM800L Ready!");
}

// Check incoming SMS
void checkSIM800() {
  while (sim800.available()) {
    char c = sim800.read();
    smsBuffer += c;
  }

  if (smsBuffer.indexOf("+CMT:") != -1) {
    parseSMSBuffer();
    smsBuffer = "";
    sim800.println("AT+CMGD=1,4");
  } else if (smsBuffer.length() > 500) {
    smsBuffer = "";
  }
}

// Parse "sleep" or "wake"
void parseSMSBuffer() {
  String msg = smsBuffer;
  msg.toLowerCase();
  Serial.println("📩 SMS Received:\n" + msg);

  // Optional: Check sender
  if (msg.indexOf("sleep") != -1) {
    Serial.println("😴 Sleep command detected");
    isAwake = false;
    faceDrawn = false;
    sitPose();
    display.clearDisplay();
    display.display();
    sendSMSReply("Dog is now sleeping 💤");
  } else if (msg.indexOf("wake") != -1) {
    Serial.println("🐶 Wake command detected");
    isAwake = true;
    faceDrawn = false;
    standPose();
    delay(3000);
    drawFace();
    sendSMSReply("Dog is now awake 🐾");
  }
}

// Servos
void syncAllServos(int angle) {
  myServo.write(angle);
  servoR2.write(angle);
  servoL2.write(angle);
  servoRearRight.write(angle);
}
void sitPose() {
  myServo.write(0);
  servoL2.write(180);
  servoR2.write(0);
  servoRearRight.write(180);
}
void standPose() {
  myServo.write(85);
  servoL2.write(87);
  servoR2.write(80);
  servoRearRight.write(80);
}
void walk(Servo& s, int angle, int d) {
  s.write(angle);
  delay(d);
}

// OLED face
void drawFace() {
  faceDrawn = true;
  for (int i = 0; i < 3; i++) {
    display.clearDisplay();
    int eyeOffset = (i % 2 == 0) ? 0 : -2;
    display.fillCircle(40, 25 + eyeOffset, 9, WHITE);
    display.fillCircle(88, 25 + eyeOffset, 9, WHITE);
    display.drawLine(52, 54, 72, 54, WHITE);
    display.drawLine(52, 55, 72, 55, WHITE);
    display.display();
    delay(300);
  }
}

// Send SMS reply
void sendSMSReply(String message) {
  if (!sim800Ready) return;
  Serial.println("📤 Sending SMS reply...");
  sim800.println("AT+CMGS=\"" + senderNumber + "\"");
  delay(300);
  sim800.print(message);
  sim800.write(26); // Ctrl+Z
  Serial.println("✔ SMS sent: " + message);
}
