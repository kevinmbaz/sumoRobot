#include <Arduino.h>
#include "TBMotor.h"
#include "ultra.h"
#include <QtrDetection.h>

//---------------- MOTOR PINS ---------------- for Divine
#define AIN1 13
#define AIN2 12
#define PWMA 9
#define BIN1 11
#define BIN2 10
#define PWMB 3

// ---------------- ULTRASONIC PINS ----------------Divine
#define FRONT_ULTRA_TRIG 4
#define FRONT_ULTRA_ECHO 8
#define LEFT_ULTRA_TRIG 5
#define LEFT_ULTRA_ECHO A3
#define RIGHT_ULTRA_TRIG 6
#define RIGHT_ULTRA_ECHO A4

// ---------------- LED ---------------- Divine
#define ledPin A1   // green LED

// ---------------- OBJECTS ----------------
TBMotor motor(AIN1, AIN2, PWMA, BIN1, BIN2, PWMB);
Ultra frontUltra(FRONT_ULTRA_TRIG, FRONT_ULTRA_ECHO);
Ultra leftUltra(LEFT_ULTRA_TRIG, LEFT_ULTRA_ECHO);
Ultra rightUltra(RIGHT_ULTRA_TRIG, RIGHT_ULTRA_ECHO);
QtrDetection qtrDetect(A0, 2);

// ---------------- TUNING ----------------
static constexpr int opponentDistance = 35;   // cm

// Speeds
static constexpr uint8_t SPEED_SCAN   = 80;
static constexpr uint8_t SPEED_BACK   = 90;
static constexpr uint8_t SPEED_TURN   = 80;

static constexpr uint8_t SPEED_ATTACK_FAR  = 100;
static constexpr uint8_t SPEED_ATTACK_NEAR = 150;
static constexpr uint8_t SPEED_ATTACK_MAX  = 200;

static constexpr int FRONT_NEAR_CM      = 18;
static constexpr int FRONT_VERY_NEAR_CM = 10;

// Timings (ms)
static constexpr uint16_t LOOP_PERIOD_MS   = 25;
static constexpr uint16_t LINE_STOP_MS     = 80;
static constexpr uint16_t BACK_ONE_MS      = 280;
static constexpr uint16_t BACK_BOTH_MS     = 360;
static constexpr uint16_t TURN_AFTER_MS    = 260;

static constexpr uint32_t LINE_HALT_MS     = 3000;

// Pulse scan
static constexpr uint16_t PULSE_TURN_MS    = 170;
static constexpr uint16_t PULSE_STOP_MS    = 45;

// Choose pulse direction (default: RIGHT)
static constexpr bool PULSE_DIR_RIGHT = true;

// ---------------- DEAD-ANGLE / TARGET MEMORY FIX ----------------
enum class SeenSide : uint8_t { NONE, LEFT, RIGHT };
static SeenSide g_lastSeenSide = SeenSide::NONE;
static uint32_t g_lastSeenMs   = 0;

// Keep turning briefly even if side sensor loses target (bridge dead angle)
static constexpr uint16_t TARGET_HOLD_MS   = 380;   // 250..550 typical
static constexpr uint16_t ALIGN_MAX_MS     = 1200;  // give up if never reacquired
static constexpr uint8_t  SPEED_ALIGN      = 130;   // turning speed while reacquiring

static inline void noteSeenSide(SeenSide s, uint32_t now) {
  g_lastSeenSide = s;
  g_lastSeenMs   = now;
}
static inline bool seenRecently(uint32_t now) {
  return (g_lastSeenSide != SeenSide::NONE) && (now - g_lastSeenMs <= TARGET_HOLD_MS);
}

// ---------------- STATE MACHINE ----------------
enum class Mode : uint8_t {
  SEEK_PULSE,
  TRACK_LEFT,
  TRACK_RIGHT,
  ATTACK,
  LINE_STOP,
  LINE_BACK,
  LINE_TURN,
  HALT
};

static Mode g_mode = Mode::SEEK_PULSE;

// robot ON/OFF (always ON now)
static bool g_robotEnabled = true;

// timers
static uint32_t g_tModeStart = 0;
static uint32_t g_tLastLoop  = 0;

// line mask
static uint8_t g_lineMask = 0;

// line >3s
static bool     g_lineWasOn = false;
static uint32_t g_lineOnStartMs = 0;

// pulse phase
static bool     g_pulseTurning = true;
static uint32_t g_pulsePhaseStart = 0;

// ---------------- HELPERS ----------------
static inline bool isValidDistance(long cm) { return (cm > 0 && cm < 400); }

static inline void setMode(Mode m) { g_mode = m; g_tModeStart = millis(); }

static inline void doStop() { motor.stop(); }

static inline void doForward(uint8_t spd) { motor.setSpeed(spd); motor.forward(); }

static inline void doBackward(uint8_t spd) { motor.setSpeed(spd); motor.backward(); }

static inline void doTurnLeft(uint8_t spd) { motor.setSpeed(spd); motor.turnLeft(); }

static inline void doTurnRight(uint8_t spd) { motor.setSpeed(spd); motor.turnRight(); }

static uint8_t attackSpeedFromFront(long frontCm) {
  if (frontCm <= FRONT_VERY_NEAR_CM) return SPEED_ATTACK_MAX;
  if (frontCm <= FRONT_NEAR_CM)      return SPEED_ATTACK_NEAR;
  return SPEED_ATTACK_FAR;
}

static inline void goToPulseSeek(uint32_t now) {
  setMode(Mode::SEEK_PULSE);
  g_pulseTurning = true;
  g_pulsePhaseStart = now;
}

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(9600);

  pinMode(ledPin, OUTPUT);
  digitalWrite(ledPin, HIGH); // always ON now

  motor.init();
  motor.setSpeed(200);
  motor.forward(); // to release brake
  delay(1000);
  motor.stop();

  frontUltra.init();
  leftUltra.init();
  rightUltra.init();

  qtrDetect.init();
  qtrDetect.calibrate();

  doStop();

  // start pulse seek immediately
  g_robotEnabled = true;
  g_pulseTurning = true;
  g_pulsePhaseStart = millis();
  setMode(Mode::SEEK_PULSE);
}

// ---------------- LOOP ----------------
void loop() {
  const uint32_t now = millis();

  // pacing
  if (now - g_tLastLoop < LOOP_PERIOD_MS) return;
  g_tLastLoop = now;

  if (!g_robotEnabled) { doStop(); return; }
  if (g_mode == Mode::HALT) { doStop(); return; }

  // ----- QTR -----
  const bool qtrLeftOnLine  = qtrDetect.isLOnLine();
  const bool qtrRightOnLine = qtrDetect.isROnLine();
  const bool anyLine = (!qtrLeftOnLine || !qtrRightOnLine);

  // ----- line >3s => HALT -----
  if (anyLine) {
    if (!g_lineWasOn) { g_lineWasOn = true; g_lineOnStartMs = now; }
    else if (now - g_lineOnStartMs >= LINE_HALT_MS) {
      doStop();
      setMode(Mode::HALT);
      Serial.println("HALT: line detected > 3 seconds");
      return;
    }
  } else {
    g_lineWasOn = false;
  }

  // ----- Ultrasonics -----
  long frontDistance = frontUltra.getDistanceCM();
  long leftDistance  = leftUltra.getDistanceCM();
  long rightDistance = rightUltra.getDistanceCM();

  if (!isValidDistance(frontDistance)) frontDistance = 999;
  if (!isValidDistance(leftDistance))  leftDistance  = 999;
  if (!isValidDistance(rightDistance)) rightDistance = 999;

  // Update last seen side memory (dead-angle fix)
  if (leftDistance < opponentDistance)  noteSeenSide(SeenSide::LEFT, now);
  if (rightDistance < opponentDistance) noteSeenSide(SeenSide::RIGHT, now);

  // =========================
  // PRIORITY: LINE RECOVERY
  // =========================
  if (anyLine) {
    if (!(g_mode == Mode::LINE_STOP || g_mode == Mode::LINE_BACK || g_mode == Mode::LINE_TURN)) {
      g_lineMask = 0;
      if (!qtrLeftOnLine)  g_lineMask |= 0x01;
      if (!qtrRightOnLine) g_lineMask |= 0x02;
      doStop();
      setMode(Mode::LINE_STOP);
    }
  }

  switch (g_mode) {

    case Mode::LINE_STOP: {
      doStop();
      if (now - g_tModeStart >= LINE_STOP_MS) setMode(Mode::LINE_BACK);
    } break;

    case Mode::LINE_BACK: {
      doBackward(SPEED_BACK);
      const uint32_t backTime = ((g_lineMask & 0x03) == 0x03) ? BACK_BOTH_MS : BACK_ONE_MS;
      if (now - g_tModeStart >= backTime) setMode(Mode::LINE_TURN);
    } break;

    case Mode::LINE_TURN: {
      if ((g_lineMask & 0x02) || ((g_lineMask & 0x03) == 0x03)) {
        doTurnLeft(SPEED_TURN);
      } else {
        doTurnRight(SPEED_TURN);
      }
      if (now - g_tModeStart >= TURN_AFTER_MS) {
        goToPulseSeek(now);
      }
    } break;

    case Mode::ATTACK: {
      if (frontDistance < opponentDistance) {
        doForward(attackSpeedFromFront(frontDistance));
      } else {
        if (leftDistance < opponentDistance)       setMode(Mode::TRACK_LEFT);
        else if (rightDistance < opponentDistance) setMode(Mode::TRACK_RIGHT);
        else {
          if (seenRecently(now) && g_lastSeenSide == SeenSide::LEFT) setMode(Mode::TRACK_LEFT);
          else if (seenRecently(now) && g_lastSeenSide == SeenSide::RIGHT) setMode(Mode::TRACK_RIGHT);
          else goToPulseSeek(now);
        }
      }
    } break;

    case Mode::TRACK_LEFT: {
      if (frontDistance < opponentDistance) { setMode(Mode::ATTACK); break; }

      if (leftDistance < opponentDistance) {
        noteSeenSide(SeenSide::LEFT, now);
        doTurnLeft(SPEED_ALIGN);
        break;
      }

      if (seenRecently(now) && g_lastSeenSide == SeenSide::LEFT) {
        doTurnLeft(SPEED_ALIGN);
        if (now - g_tModeStart > ALIGN_MAX_MS) goToPulseSeek(now);
        break;
      }

      goToPulseSeek(now);
    } break;

    case Mode::TRACK_RIGHT: {
      if (frontDistance < opponentDistance) { setMode(Mode::ATTACK); break; }

      if (rightDistance < opponentDistance) {
        noteSeenSide(SeenSide::RIGHT, now);
        doTurnRight(SPEED_ALIGN);
        break;
      }

      if (seenRecently(now) && g_lastSeenSide == SeenSide::RIGHT) {
        doTurnRight(SPEED_ALIGN);
        if (now - g_tModeStart > ALIGN_MAX_MS) goToPulseSeek(now);
        break;
      }

      goToPulseSeek(now);
    } break;

    case Mode::SEEK_PULSE: {
      if (seenRecently(now) && g_lastSeenSide == SeenSide::LEFT)  { setMode(Mode::TRACK_LEFT);  break; }
      if (seenRecently(now) && g_lastSeenSide == SeenSide::RIGHT) { setMode(Mode::TRACK_RIGHT); break; }

      if (frontDistance < opponentDistance) { setMode(Mode::ATTACK); break; }
      if (leftDistance  < opponentDistance) { setMode(Mode::TRACK_LEFT); break; }
      if (rightDistance < opponentDistance) { setMode(Mode::TRACK_RIGHT); break; }

      const uint32_t phaseElapsed = now - g_pulsePhaseStart;

      if (g_pulseTurning) {
        if (PULSE_DIR_RIGHT) doTurnRight(SPEED_SCAN);
        else                 doTurnLeft(SPEED_SCAN);

        if (phaseElapsed >= PULSE_TURN_MS) {
          g_pulseTurning = false;
          g_pulsePhaseStart = now;
        }
      } else {
        doStop();
        if (phaseElapsed >= PULSE_STOP_MS) {
          g_pulseTurning = true;
          g_pulsePhaseStart = now;
        }
      }
    } break;

    case Mode::HALT:
    default:
      doStop();
      break;
  }

  // Optional debug
  /*
  Serial.print("F:"); Serial.print(frontDistance);
  Serial.print(" L:"); Serial.print(leftDistance);
  Serial.print(" R:"); Serial.print(rightDistance);
  Serial.print(" lastSide:"); Serial.print((int)g_lastSeenSide);
  Serial.print(" Mode:"); Serial.println((int)g_mode);
  */
}
