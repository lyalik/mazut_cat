// mazut_cat_manual_control.ino
// Управление катамараном с пульта ДУ

#include <Servo.h>

// ПИНЫ
#define PIN_MOTOR_L 9      // PWM левый мотор
#define PIN_MOTOR_R 10     // PWM правый мотор
#define PIN_SKIMMER 5      // Реле скиммера
#define PIN_PUMP 6         // Реле насоса
#define PIN_EMERGENCY 7    // Аварийная кнопка (на корпусе)

// СЕРВО для управления моторами (ESC)
Servo escLeft;
Servo escRight;

// КАЛИБРОВКА
const int NEUTRAL = 1500;  // Нейтраль (стоп)
const int MIN_THRUST = 1100;
const int MAX_THRUST = 1900;

// ПЕРЕМЕННЫЕ
int ch1_throttle = NEUTRAL;   // Газ
int ch2_steering = NEUTRAL;   // Поворот
bool skimmer_on = false;
bool pump_on = false;
bool emergency = false;

// FAILSAFE
unsigned long lastSignalTime = 0;
const unsigned long SIGNAL_TIMEOUT = 2000; // мс — остановка при потере связи

// БАТАРЕЯ
const float VOLTAGE_DIVIDER = 11.0; // 100K+10K → делитель 11x
const float ADC_REF = 5.0;
const int PIN_BATT = A0;

void setup() {
  // Инициализация серво
  escLeft.attach(PIN_MOTOR_L, 1000, 2000);
  escRight.attach(PIN_MOTOR_R, 1000, 2000);
  
  // Инициализация реле
  pinMode(PIN_SKIMMER, OUTPUT);
  pinMode(PIN_PUMP, OUTPUT);
  pinMode(PIN_EMERGENCY, INPUT_PULLUP);
  pinMode(13, OUTPUT);

  // Начальное состояние
  escLeft.writeMicroseconds(NEUTRAL);
  escRight.writeMicroseconds(NEUTRAL);
  digitalWrite(PIN_SKIMMER, LOW);
  digitalWrite(PIN_PUMP, LOW);
  
  // Калибровка ESC (при первом включении)
  calibrateESC();
  
  Serial.begin(9600);
  Serial.println("MAZUT-CAT Manual Control Ready");
}

void loop() {
  // Чтение каналов с приёмника (упрощённо - через Serial для примера)
  // В реальности: использовать библиотеку PPMReader или подключить к PWM пинам
  bool gotSignal = readReceiverChannels();
  if (gotSignal) lastSignalTime = millis();

  // Проверка аварийной кнопки (активный LOW с подтяжкой)
  if (digitalRead(PIN_EMERGENCY) == LOW) {
    emergencyStop();
    delay(20);
    return;
  }

  // Проверка emergency — требуется перезагрузка для снятия
  if (emergency) {
    delay(20);
    return;
  }

  // FAILSAFE: потеря сигнала RC
  if (millis() - lastSignalTime > SIGNAL_TIMEOUT) {
    ch1_throttle = NEUTRAL;
    ch2_steering = NEUTRAL;
    skimmer_on = false;
    pump_on = false;
    digitalWrite(PIN_SKIMMER, LOW);
    digitalWrite(PIN_PUMP, LOW);
  }

  // Управление моторами
  controlMotors(ch1_throttle, ch2_steering);

  // Управление скиммером и насосом
  digitalWrite(PIN_SKIMMER, skimmer_on ? HIGH : LOW);
  digitalWrite(PIN_PUMP, pump_on ? HIGH : LOW);

  // Телеметрия в Serial (для мониторинга)
  sendTelemetry();

  delay(20);  // 50 Гц
}

void calibrateESC() {
  // Калибровка ESC при первом запуске
  Serial.println("🔧 Калибровка ESC...");
  Serial.println("1. Включите питание катамарана");
  Serial.println("2. Установите газ на МАКСИМУМ");
  Serial.println("3. Дождитесь звуковых сигналов (3 писка)");
  Serial.println("4. Установите газ на МИНИМУМ");
  Serial.println("5. Дождитесь финального сигнала");
  
  // Ждём 5 секунд для калибровки
  for (int i = 0; i < 50; i++) {
    escLeft.writeMicroseconds(MAX_THRUST);
    escRight.writeMicroseconds(MAX_THRUST);
    delay(100);
  }
  
  for (int i = 0; i < 50; i++) {
    escLeft.writeMicroseconds(MIN_THRUST);
    escRight.writeMicroseconds(MIN_THRUST);
    delay(100);
  }
  
  Serial.println("✅ Калибровка завершена!");
}

bool readReceiverChannels() {
  bool got = false;
  // Здесь должно быть чтение с приёмника
  // Для примера - эмуляция через Serial

  if (Serial.available() >= 12) {
    // Протокол: THR,STEER,SKIM,PUMP (4 целых числа через пробел или запятую)
    ch1_throttle = Serial.parseInt();
    ch2_steering = Serial.parseInt();
    skimmer_on   = Serial.parseInt() != 0;
    pump_on      = Serial.parseInt() != 0;

    // Очистка остатка строки
    while (Serial.available() && Serial.peek() != '\n') Serial.read();
    if (Serial.peek() == '\n') Serial.read();
    got = true;
  }

  // В РЕАЛЬНОСТИ используйте:
  // #include <IBusBM.h>
  // IBusBM ibus;
  // ibus.begin(Serial);
  // ch1_throttle = ibus.readChannel(0);
  // ch2_steering = ibus.readChannel(1);
  // skimmer_on   = ibus.readChannel(6) > 1500; // 3-позиционный переключатель
  return got;
}

void controlMotors(int throttle, int steering) {
  // Дифференциальное управление
  
  // Нормализация (1000-2000 → -1000 до +1000)
  int throttleNorm = throttle - NEUTRAL;
  int steeringNorm = steering - NEUTRAL;
  
  // Расчёт тяги для каждого мотора
  int leftMotor = NEUTRAL + throttleNorm + steeringNorm;
  int rightMotor = NEUTRAL + throttleNorm - steeringNorm;
  
  // Ограничение диапазона
  leftMotor = constrain(leftMotor, MIN_THRUST, MAX_THRUST);
  rightMotor = constrain(rightMotor, MIN_THRUST, MAX_THRUST);
  
  // Отправка на ESC
  escLeft.writeMicroseconds(leftMotor);
  escRight.writeMicroseconds(rightMotor);
}

void emergencyStop() {
  Serial.println("🛑 АВАРИЙНАЯ ОСТАНОВКА!");
  
  escLeft.writeMicroseconds(NEUTRAL);
  escRight.writeMicroseconds(NEUTRAL);
  digitalWrite(PIN_SKIMMER, LOW);
  digitalWrite(PIN_PUMP, LOW);
  
  // Мигание светодиода (если есть)
  for (int i = 0; i < 5; i++) {
    digitalWrite(13, HIGH);
    delay(100);
    digitalWrite(13, LOW);
    delay(100);
  }
  
  emergency = true;
}

void sendTelemetry() {
  // Отправка телеметрии в Serial
  static unsigned long lastSend = 0;

  if (millis() - lastSend > 1000) {  // Каждую секунду
    // Чтение напряжения батареи (делитель 100K/10K на PIN_BATT)
    int raw = analogRead(PIN_BATT);
    float voltage = (raw * ADC_REF / 1023.0) * VOLTAGE_DIVIDER;

    Serial.print("BAT:");
    Serial.print(voltage, 1);
    Serial.print("V THR:");
    Serial.print(ch1_throttle);
    Serial.print(" STE:");
    Serial.print(ch2_steering);
    Serial.print(" SKIM:");
    Serial.print(skimmer_on);
    Serial.print(" PUMP:");
    Serial.print(pump_on);
    if (emergency) Serial.print(" EMERGENCY!");
    Serial.println();

    lastSend = millis();
  }
}