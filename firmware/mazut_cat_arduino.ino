// MAZUT-CAT Arduino Firmware v2.0
// Платформа: Arduino Mega 2560
// Протокол связи с Pi: Serial1 (TX=18, RX=19), 115200 бод
// Датчики: УФ-флуоресценция + Диэлектрический зонд + Уровень баков + IMU

#include <Wire.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include <CapacitiveSensor.h>

// ПИНЫ
#define PIN_MOTOR_L 9
#define PIN_MOTOR_R 10
#define PIN_SKIMMER 2
#define PIN_PUMP 30
#define PIN_UV_LED 22
#define PIN_UV_ANALOG A0
#define PIN_CAP_SEND 24
#define PIN_CAP_RECV 25
#define PIN_EMERGENCY 48
#define PIN_LEVEL_L A2
#define PIN_LEVEL_R A3

Adafruit_BNO055 bno = Adafruit_BNO055();
CapacitiveSensor capSensor = CapacitiveSensor(PIN_CAP_SEND, PIN_CAP_RECV);

// КАЛИБРОВКА (подставить после тестов)
const float UV_THRESH = 650.0;
const float CAP_THRESH = 80.0;
const float MAX_TILT = 12.0;
const float BATT_LOW = 20.0;

bool emergency = false;

void setup() {
  Serial.begin(115200);  // Отладка
  Serial1.begin(115200); // Связь с Pi
  pinMode(PIN_UV_LED, OUTPUT);
  pinMode(PIN_PUMP, OUTPUT);
  pinMode(PIN_EMERGENCY, INPUT_PULLUP);
  capSensor.set_CS_AutocaL_Millis(0xFFFFFFFF);

  if (!bno.begin()) { Serial1.println("IMU_ERR"); while(1); }
  bno.setExtCrystalUse(true);
  Serial1.println("INIT_OK");
}

void loop() {
  if (!digitalRead(PIN_EMERGENCY)) {
    if (!emergency) { Serial1.println("EMERGENCY"); emergency = true; }
    stopAll();
    delay(200); return;
  }
  emergency = false;

  // Команды от Pi
  if (Serial1.available()) {
    String cmd = Serial1.readStringUntil('\n'); cmd.trim();
    if (cmd == "MOTOR_F") { analogWrite(PIN_MOTOR_L, 180); analogWrite(PIN_MOTOR_R, 180); }
    else if (cmd == "MOTOR_B") { analogWrite(PIN_MOTOR_L, 60); analogWrite(PIN_MOTOR_R, 60); }
    else if (cmd == "MOTOR_STOP") { analogWrite(PIN_MOTOR_L, 120); analogWrite(PIN_MOTOR_R, 120); }
    else if (cmd == "SKIM_ON") analogWrite(PIN_SKIMMER, 170);
    else if (cmd == "SKIM_OFF") analogWrite(PIN_SKIMMER, 0);
    else if (cmd == "PUMP_ON") digitalWrite(PIN_PUMP, HIGH);
    else if (cmd == "PUMP_OFF") digitalWrite(PIN_PUMP, LOW);
  }

  // Чтение датчиков
  digitalWrite(PIN_UV_LED, HIGH); delay(50);
  int uvVal = analogRead(PIN_UV_ANALOG);
  digitalWrite(PIN_UV_LED, LOW);
  long capVal = capSensor.capacitiveSensor(30);
  float tilt = readIMU_Tilt();
  float level = (analogRead(PIN_LEVEL_L) + analogRead(PIN_LEVEL_R)) / 2.0 * 0.1;

  // Логика обнаружения
  bool oil = (uvVal > UV_THRESH && capVal < CAP_THRESH);

  // Телеметрия в Pi
  Serial1.print("T:"); Serial1.print(tilt,1); Serial1.print(",L:");
  Serial1.print(level,1); Serial1.print(",OIL:"); Serial1.print(oil?1:0);
  Serial1.print(",UV:"); Serial1.print(uvVal); Serial1.print(",CAP:"); Serial1.println(capVal);

  delay(150);
}

float readIMU_Tilt() {
  sensors_event_t event; bno.getEvent(&event); return event.orientation.y;
}
void stopAll() {
  analogWrite(PIN_MOTOR_L, 120); analogWrite(PIN_MOTOR_R, 120);
  analogWrite(PIN_SKIMMER, 0); digitalWrite(PIN_PUMP, LOW);
}