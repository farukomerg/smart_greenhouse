// ============================================================================
//  HardwareTest - check every part BEFORE soldering it permanently
//  Open Tools > Serial Monitor at 115200 baud and type a letter:
//    s  sensors (repeat to calibrate)     i  I2C scan
//    f  fan: 40, 60, 80, 100 %, 3 s each  p  pump: 2 s (only with water!)
//    w  wiring check (finds missing power, swapped or loose wires)
//    a  show all analog pins for 20 s (finds where a wire really goes)
//    0  everything off
// ============================================================================
#include <DHT.h>
#include <Wire.h>

#define PIN_DHT 4
#define PIN_SDA 21
#define PIN_SCL 22
#define PIN_SOIL 34
#define PIN_WATER 35
#define PIN_STBY 26
#define PIN_FAN 27
#define PIN_PUMP 25
#define FAN_PWM_HZ 100     // if the fan hums or does not turn at 40 %, try 25000
#define PUMP_PWM_HZ 1000

DHT dht(PIN_DHT, DHT11);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmInit(int pin, int hz, int) { ledcAttach(pin, hz, 10); ledcWrite(pin, 0); }
void pwm(int pin, int pct) { ledcWrite(pin, pct * 1023 / 100); }
#else
void pwmInit(int pin, int hz, int ch) { ledcSetup(ch, hz, 10); ledcAttachPin(pin, ch); ledcWrite(ch, 0); }
void pwm(int pin, int pct) { ledcWrite(pin == PIN_FAN ? 0 : 2, pct * 1023 / 100); }
#endif

void allOff() { pwm(PIN_FAN, 0); pwm(PIN_PUMP, 0); digitalWrite(PIN_STBY, LOW); }

int adc(int pin) {
  uint32_t s = 0;
  for (int i = 0; i < 64; i++) s += analogRead(pin);
  return s / 64;
}

void i2cScan() {
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() != 0) continue;
    n++;
    Serial.printf("I2C device at 0x%02X", a);
    if (a == 0x76 || a == 0x77) {
      Wire.beginTransmission(a);
      Wire.write(0xD0);
      Wire.endTransmission();
      Wire.requestFrom((int)a, 1);
      int id = Wire.available() ? Wire.read() : -1;
      Serial.printf(" -> chip 0x%02X = %s", id, id == 0x60 ? "BME280 (has humidity)" : id == 0x58 ? "BMP280 (no humidity)" : "unknown");
    }
    Serial.println();
  }
  if (!n) Serial.println("No I2C device. Check SDA=21, SCL=22, 3.3V, GND, CSB=3.3V.");
}

// Looks at the electrical state of the wires.
void lineCheck(const char* name, int pin) {
  pinMode(pin, INPUT_PULLDOWN); delay(5);
  bool high = digitalRead(pin);         // stays high only if a powered resistor pulls it up
  pinMode(pin, INPUT_PULLUP); delay(5);
  bool canRise = digitalRead(pin);
  Serial.printf("%s (GPIO%d): %s\n", name, pin,
                !canRise ? "STUCK AT GND - short circuit or wrong wire"
                : high   ? "ok, pulled up to 3.3V"
                         : "NO PULL-UP - wire not connected, or the sensor has no 3.3V");
  pinMode(pin, INPUT);
}

void analogCheck(const char* name, int pin) {
  int lo = 4095, hi = 0;
  uint32_t mv = 0;
  for (int i = 0; i < 200; i++) {
    int v = analogRead(pin);
    lo = min(lo, v); hi = max(hi, v);
    mv += analogReadMilliVolts(pin);
    delay(1);
  }
  Serial.printf("%s (GPIO%d): about %.2f V, raw %d ... %d%s\n", name, pin, mv / 200 / 1000.0f, lo, hi,
                hi - lo > 400 ? "  <- jumps a lot: probably not connected" : "");
}

void wiringCheck() {
  Serial.println("--- wiring check ---");
  Wire.end();
  lineCheck("SDA", PIN_SDA);
  lineCheck("SCL", PIN_SCL);
  Wire.begin(PIN_SCL, PIN_SDA);         // try it the other way round
  for (uint8_t a : {0x76, 0x77}) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) Serial.println("FOUND THE SENSOR WITH SDA AND SCL SWAPPED - exchange these two wires");
  }
  Wire.end();
  Wire.begin(PIN_SDA, PIN_SCL);
  i2cScan();
  analogCheck("Soil AO", PIN_SOIL);
  analogCheck("Water S", PIN_WATER);
}

// Shows every analog pin that works together with Wi-Fi.
void allAnalog() {
  const int pins[] = {36, 39, 34, 35, 32, 33};
  Serial.println("VP(36)  VN(39)  D34     D35     D32     D33");
  for (int n = 0; n < 40; n++) {
    for (int p : pins) Serial.printf("%-8d", adc(p));
    Serial.println();
    delay(500);
  }
  Serial.println("done");
}

void help() { Serial.println("\ns = sensors   i = I2C scan   f = fan test   p = pump 2 s   w = wiring check   a = all analog pins   0 = all off"); }

void setup() {
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);
  pwmInit(PIN_FAN, FAN_PWM_HZ, 0);
  pwmInit(PIN_PUMP, PUMP_PWM_HZ, 2);
  Serial.begin(115200);
  delay(500);
  dht.begin();
  Wire.begin(PIN_SDA, PIN_SCL);
  help();
}

void loop() {
  if (!Serial.available()) return;
  switch (Serial.read()) {
    case 's': {
      float t = dht.readTemperature(), h = dht.readHumidity();
      if (isnan(t)) Serial.println("DHT11: NO ANSWER (check GPIO4 and the 10k resistor)");
      else Serial.printf("DHT11: %.1f C, %.0f %%\n", t, h);
      Serial.printf("Soil raw %d   (dry soil = SOIL_RAW_DRY, soaked soil = SOIL_RAW_WET)\n", adc(PIN_SOIL));
      Serial.printf("Water raw %d  (empty = WATER_RAW_LOW, full = WATER_RAW_FULL)\n", adc(PIN_WATER));
      break;
    }
    case 'i': i2cScan(); break;
    case 'w': wiringCheck(); break;
    case 'a': allAnalog(); break;
    case 'f':
      digitalWrite(PIN_STBY, HIGH);
      pwm(PIN_FAN, 100);
      delay(400);
      for (int pct : {40, 60, 80, 100}) { Serial.printf("Fan %d %%\n", pct); pwm(PIN_FAN, pct); delay(3000); }
      allOff();
      Serial.println("Fan off");
      break;
    case 'p':
      Serial.println("Pump on for 2 s");
      digitalWrite(PIN_STBY, HIGH);
      pwm(PIN_PUMP, 100);
      delay(2000);
      allOff();
      Serial.println("Pump off");
      break;
    case '0': allOff(); Serial.println("All off"); break;
    case '\n': case '\r': return;
    default: help();
  }
}
