/*
  Rescue Robot - autonomous search and victim alerting

  Patrols an area, steers around obstacles with an ultrasonic sensor, and when
  its sensors suggest a trapped person it stops, sounds a locator buzzer and
  sends an SMS with its GPS position to a rescue number.

  Victim evidence comes from three cheap sensors, because each one alone is
  unreliable in a disaster scene:
    - PIR motion      : a person moving
    - vibration       : tapping or scratching on rubble
    - MQ-2 gas sensor : smoke, which may mean a fire or a trapped person

  No external libraries: the GPS sentence parser and the SIM800 AT-command
  driver are both in this file, so the sketch builds on a stock Arduino IDE.

  Hardware: Arduino Uno, HC-SR04, PIR (HC-SR501), SW-420 vibration switch,
  MQ-2, NEO-6M GPS, SIM800L, L298N motor driver, buzzer, 2 DC motors.
  See WIRING.md. Nothing here can be run without the physical robot.
*/

#include <SoftwareSerial.h>

// ---------------------------------------------------------------- settings
const char *const ALERT_PHONE = "+201000000000";  // set the rescue number
const unsigned long LOOP_MS = 50;                 // control tick
const unsigned long GPS_BAUD = 9600;
const unsigned long GSM_BAUD = 9600;

const int OBSTACLE_CM = 25;        // closer than this is an obstacle
const int GAS_THRESHOLD = 350;     // MQ-2 analog reading that counts as smoke
const unsigned long EVIDENCE_TICKS = 20;   // ~1 s of continuous evidence
const unsigned long ALERT_REPEAT_MS = 60000;
const unsigned long CLEAR_TICKS = 200;     // ~10 s clear before resuming

// ------------------------------------------------------------------- pins
const uint8_t PIN_TRIG = 7;
const uint8_t PIN_ECHO = 8;
const uint8_t PIN_PIR = 2;
const uint8_t PIN_VIBRATION = 3;   // SW-420, active LOW
const uint8_t PIN_GAS = A0;
const uint8_t PIN_BUZZER = 9;
const uint8_t PIN_LED = 13;

const uint8_t PIN_GPS_RX = 4;      // GPS TX -> Arduino 4
const uint8_t PIN_GPS_TX = 5;      // unused, kept for a 4-wire connector
const uint8_t PIN_GSM_RX = 6;      // SIM800 TX -> Arduino 6
const uint8_t PIN_GSM_TX = 10;     // Arduino 10 -> SIM800 RX

const uint8_t PIN_MOTOR_LEFT_FWD = 12;
const uint8_t PIN_MOTOR_LEFT_BACK = A1;
const uint8_t PIN_MOTOR_RIGHT_FWD = A2;
const uint8_t PIN_MOTOR_RIGHT_BACK = A3;

SoftwareSerial gpsSerial(PIN_GPS_RX, PIN_GPS_TX);
SoftwareSerial gsmSerial(PIN_GSM_RX, PIN_GSM_TX);

// ------------------------------------------------------------------ state
enum Mode { PATROL, ALERTING };

Mode mode = PATROL;
unsigned long lastTick = 0;
unsigned long lastDistanceAt = 0;
unsigned long lastAlertAt = 0;
unsigned long evidenceTicks = 0;
unsigned long clearTicks = 0;
int lastDistanceCm = -1;

// GPS
bool gpsHasFix = false;
double gpsLat = 0.0;
double gpsLon = 0.0;
char gpsLine[96];
uint8_t gpsLineLength = 0;

// ------------------------------------------------------------- ultrasonic
int readDistanceCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  unsigned long duration = pulseIn(PIN_ECHO, HIGH, 30000UL);
  if (duration == 0) {
    return -1;  // no echo: nothing in range, or a bad connection
  }
  return (int)(duration / 58UL);
}

// --------------------------------------------------------------- movement
void stopMotors() {
  digitalWrite(PIN_MOTOR_LEFT_FWD, LOW);
  digitalWrite(PIN_MOTOR_LEFT_BACK, LOW);
  digitalWrite(PIN_MOTOR_RIGHT_FWD, LOW);
  digitalWrite(PIN_MOTOR_RIGHT_BACK, LOW);
}

void driveForward() {
  digitalWrite(PIN_MOTOR_LEFT_FWD, HIGH);
  digitalWrite(PIN_MOTOR_LEFT_BACK, LOW);
  digitalWrite(PIN_MOTOR_RIGHT_FWD, HIGH);
  digitalWrite(PIN_MOTOR_RIGHT_BACK, LOW);
}

void driveBackward() {
  digitalWrite(PIN_MOTOR_LEFT_FWD, LOW);
  digitalWrite(PIN_MOTOR_LEFT_BACK, HIGH);
  digitalWrite(PIN_MOTOR_RIGHT_FWD, LOW);
  digitalWrite(PIN_MOTOR_RIGHT_BACK, HIGH);
}

void turnRight() {
  digitalWrite(PIN_MOTOR_LEFT_FWD, HIGH);
  digitalWrite(PIN_MOTOR_LEFT_BACK, LOW);
  digitalWrite(PIN_MOTOR_RIGHT_FWD, LOW);
  digitalWrite(PIN_MOTOR_RIGHT_BACK, HIGH);
}

void avoidObstacle() {
  stopMotors();
  driveBackward();
  delay(350);
  turnRight();
  delay(450);
  stopMotors();
}

// -------------------------------------------------------------------- GPS
void handleGpsSentence(const char *line) {
  // Accept GGA (position + fix quality) and RMC (position + validity).
  const char *sentence = line;
  if (line[0] == '$') {
    sentence = line + 1;
  }
  bool isGga = (strncmp(sentence, "GPGGA", 5) == 0) ||
               (strncmp(sentence, "GNGGA", 5) == 0);
  bool isRmc = (strncmp(sentence, "GPRMC", 5) == 0) ||
               (strncmp(sentence, "GNRMC", 5) == 0);
  if (!isGga && !isRmc) {
    return;
  }

  // Split a copy of the sentence into fields.
  char buffer[96];
  strncpy(buffer, sentence, sizeof(buffer) - 1);
  buffer[sizeof(buffer) - 1] = '\0';

  char *fields[16];
  uint8_t count = 0;
  char *cursor = buffer;
  while (cursor && count < 16) {
    fields[count++] = cursor;
    char *comma = strchr(cursor, ',');
    if (!comma) break;
    *comma = '\0';
    cursor = comma + 1;
  }

  if (isGga) {
    if (count < 7) return;
    int quality = atoi(fields[6]);
    gpsHasFix = (quality > 0);
    if (!gpsHasFix) return;
    // fields: 0 id, 1 time, 2 lat, 3 N/S, 4 lon, 5 E/W
    double lat = atof(fields[2]);
    double lon = atof(fields[4]);
    int latDeg = (int)(lat / 100);
    int lonDeg = (int)(lon / 100);
    gpsLat = latDeg + (lat - latDeg * 100) / 60.0;
    gpsLon = lonDeg + (lon - lonDeg * 100) / 60.0;
    if (fields[3][0] == 'S') gpsLat = -gpsLat;
    if (fields[5][0] == 'W') gpsLon = -gpsLon;
  } else {
    if (count < 7) return;
    if (fields[2][0] == 'V') {  // void: no valid fix
      gpsHasFix = false;
    }
  }
}

void pollGps() {
  while (gpsSerial.available() > 0) {
    char c = (char)gpsSerial.read();
    if (c == '\n' || c == '\r') {
      if (gpsLineLength > 6) {
        gpsLine[gpsLineLength] = '\0';
        handleGpsSentence(gpsLine);
      }
      gpsLineLength = 0;
    } else if (gpsLineLength < sizeof(gpsLine) - 1) {
      gpsLine[gpsLineLength++] = c;
    }
  }
}

// -------------------------------------------------------------------- GSM
bool waitForGsm(const char *token, unsigned long timeoutMs) {
  unsigned long started = millis();
  char buffer[32];
  uint8_t length = 0;
  while (millis() - started < timeoutMs) {
    while (gsmSerial.available() > 0) {
      char c = (char)gsmSerial.read();
      if (length < sizeof(buffer) - 1) {
        buffer[length++] = c;
        buffer[length] = '\0';
        if (strstr(buffer, token) != NULL) {
          return true;
        }
      } else {
        memmove(buffer, buffer + 1, sizeof(buffer) - 2);
        buffer[length - 1] = c;
        buffer[length] = '\0';
        if (strstr(buffer, token) != NULL) {
          return true;
        }
      }
    }
  }
  return false;
}

bool sendSms(const char *message) {
  gsmSerial.print(F("AT+CMGF=1\r"));  // text mode
  if (!waitForGsm("OK", 2000)) return false;

  gsmSerial.print(F("AT+CMGS=\""));
  gsmSerial.print(ALERT_PHONE);
  gsmSerial.print(F("\"\r"));
  if (!waitForGsm(">", 5000)) return false;

  gsmSerial.print(message);
  gsmSerial.write(26);  // Ctrl+Z sends the message
  return waitForGsm("+CMGS", 20000);
}

void raiseAlert(const char *reason) {
  char message[160];
  if (gpsHasFix) {
    snprintf(message, sizeof(message),
             "RESCUE ROBOT: possible victim. Reason: %s. Position: %.6f, %.6f",
             reason, gpsLat, gpsLon);
  } else {
    snprintf(message, sizeof(message),
             "RESCUE ROBOT: possible victim. Reason: %s. No GPS fix yet.",
             reason);
  }
  Serial.print(F("alert: "));
  Serial.println(message);
  sendSms(message);
  lastAlertAt = millis();
}

void soundLocator() {
  // Two short beeps so a human can hear where the robot stopped.
  tone(PIN_BUZZER, 2000, 150);
  delay(200);
  tone(PIN_BUZZER, 2000, 150);
}

// --------------------------------------------------------------- evidence
const char *victimEvidence() {
  static char reason[40];
  bool motion = digitalRead(PIN_PIR) == HIGH;
  bool vibration = digitalRead(PIN_VIBRATION) == LOW;  // SW-420 active LOW
  int gas = analogRead(PIN_GAS);

  if (vibration) return "tapping/vibration";
  if (motion) return "motion";
  if (gas >= GAS_THRESHOLD) {
    snprintf(reason, sizeof(reason), "smoke (gas %d)", gas);
    return reason;
  }
  return NULL;
}

// ------------------------------------------------------------------ setup
void setup() {
  Serial.begin(9600);
  gpsSerial.begin(GPS_BAUD);
  gsmSerial.begin(GSM_BAUD);

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_PIR, INPUT);
  pinMode(PIN_VIBRATION, INPUT_PULLUP);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_MOTOR_LEFT_FWD, OUTPUT);
  pinMode(PIN_MOTOR_LEFT_BACK, OUTPUT);
  pinMode(PIN_MOTOR_RIGHT_FWD, OUTPUT);
  pinMode(PIN_MOTOR_RIGHT_BACK, OUTPUT);
  stopMotors();

  Serial.println(F("rescue robot starting"));
  delay(2000);  // let the SIM800 register on the network
}

// ------------------------------------------------------------------- loop
void loop() {
  unsigned long now = millis();
  pollGps();

  if (now - lastTick < LOOP_MS) {
    return;
  }
  lastTick = now;

  // Distance, a few times a second.
  if (now - lastDistanceAt > 100) {
    lastDistanceAt = now;
    lastDistanceCm = readDistanceCm();
  }

  const char *evidence = victimEvidence();

  if (mode == PATROL) {
    if (evidence != NULL) {
      evidenceTicks++;
      stopMotors();
      digitalWrite(PIN_LED, HIGH);
      if (evidenceTicks >= EVIDENCE_TICKS) {
        mode = ALERTING;
        clearTicks = 0;
        soundLocator();
        raiseAlert(evidence);
      }
      return;
    }

    evidenceTicks = 0;
    digitalWrite(PIN_LED, LOW);

    if (lastDistanceCm > 0 && lastDistanceCm < OBSTACLE_CM) {
      Serial.print(F("obstacle at "));
      Serial.print(lastDistanceCm);
      Serial.println(F(" cm"));
      avoidObstacle();
    } else {
      driveForward();
    }
    return;
  }

  // ALERTING: stay put, keep reporting while evidence persists.
  stopMotors();
  digitalWrite(PIN_LED, (now / 250) % 2);

  if (evidence != NULL) {
    clearTicks = 0;
    if (now - lastAlertAt > ALERT_REPEAT_MS) {
      raiseAlert(evidence);
    }
    return;
  }

  clearTicks++;
  if (clearTicks >= CLEAR_TICKS) {
    Serial.println(F("area clear, resuming patrol"));
    mode = PATROL;
    evidenceTicks = 0;
    digitalWrite(PIN_LED, LOW);
  }
}
