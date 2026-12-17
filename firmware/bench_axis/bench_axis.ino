/*
 * ============================================================================
 *  Fiducial marker test bench - positioning axis controller
 * ============================================================================
 *
 *  Drives the stepper-motor carriage that sets the camera-to-marker distance
 *  on the test bench, so that the distance is a *known* quantity which the
 *  vision pipeline can then be measured against.
 *
 *  Hardware
 *  --------
 *    Arduino Uno R3  ->  step/direction stepper driver  ->  bipolar stepper
 *                        turning a lead screw that moves the carriage.
 *    Two limit switches, one at each end of the guide.
 *
 *  Serial interface (9600 baud, one command per line, CR and/or LF)
 *  ----------------------------------------------------------------
 *    a            home the carriage onto the lower limit switch (sets 0)
 *    b            move to the stored target position
 *    c            stop immediately
 *    p<cm>        set the target position in cm        e.g.  p20.5
 *    v<steps/s>   set the cruise step rate             e.g.  v1200
 *    ?            print status
 *
 *  Every command gets a reply. Invalid input is rejected with a line that
 *  starts with "error:" and changes nothing. When a motion ends, the firmware
 *  prints one of:
 *    homed                       homing finished, position is now 0
 *    arrived                     the carriage reached the target
 *    stopped by limit switch     a move ran into an end stop
 *    homing failed: <reason>
 *  so a script on the PC can wait for the line instead of guessing a delay.
 *
 *  Design notes
 *  ------------
 *  1. Step pulses are generated from a Timer1 compare-match ISR, not from
 *     delays in loop(). The pulse train is therefore regular regardless of
 *     what the main loop is doing, and carriage position stays a
 *     deterministic function of the number of pulses issued. That property
 *     is what the whole measurement rests on.
 *
 *  2. Timer1 is used rather than Timer0: Timer0 backs millis(), micros() and
 *     delay(), and reconfiguring it silently breaks all three. Timer1 is also
 *     16-bit, which gives far finer control over the step rate.
 *
 *  3. Moves follow a trapezoidal speed profile: the carriage starts at
 *     STEP_RATE_START, accelerates at ACCEL up to the cruise rate, and
 *     decelerates so that it arrives at STEP_RATE_START again. Starting or
 *     stopping a loaded stepper at full speed can make it miss steps, and the
 *     axis is open loop: a missed step is an error in the ground truth that
 *     nothing would ever report.
 *
 *  4. Homing runs in three phases: a fast approach to the home switch, a
 *     short back-off, and a slow final approach at HOMING_SLOW_RATE. The zero
 *     is taken in the slow phase only, so it is the same whatever cruise rate
 *     was set with 'v'.
 *
 *  5. The limit switches are *polled* inside the ISR and debounced by
 *     requiring several consecutive agreeing reads, rather than being latched
 *     by an edge interrupt. An edge-triggered latch is what caused the
 *     original fault: contact chatter on release produced extra edges, the
 *     stop flag was re-asserted after being cleared, and the axis stayed
 *     blocked. A debounced level read cannot stick, because the flag always
 *     follows the real state of the contact.
 *
 *  6. A limit switch only blocks motion *towards itself*. Motion away from a
 *     pressed switch is always allowed, which is what makes it possible to
 *     drive off the switch after homing without any special-case logic.
 *
 *  7. Position is tracked as a signed step count from home, incremented on
 *     the rising edge of STEP only. One motor step is one rising edge; the
 *     ISR runs at twice the step rate because it toggles the pin.
 *
 *  Multi-byte variables shared between the ISR and loop() are declared
 *  volatile and are read or written with interrupts briefly disabled, since
 *  access to anything wider than a byte is not atomic on an 8-bit AVR.
 * ============================================================================
 */

#include <stdlib.h>

// ---------------------------------------------------------------------------
//  Pin assignment
// ---------------------------------------------------------------------------
const uint8_t PIN_STEP       = 12;  // step pulse to the driver
const uint8_t PIN_DIR        = 11;  // direction to the driver
const uint8_t PIN_LIMIT_HOME =  2;  // lower switch, near the motor: position 0
const uint8_t PIN_LIMIT_FAR  =  3;  // upper switch, far end of travel

// ---------------------------------------------------------------------------
//  Wiring of the limit switches
//
//  true  : a pressed switch reads HIGH (switch closes to +5 V, external
//          pull-down resistor to GND). This is the wiring used on the bench.
//  false : a pressed switch reads LOW (switch closes to GND); the internal
//          pull-up is enabled instead.
//
//  Set this to match the real wiring. Getting it wrong makes the firmware
//  believe both switches are permanently pressed.
// ---------------------------------------------------------------------------
const bool LIMIT_ACTIVE_HIGH = true;

// ---------------------------------------------------------------------------
//  Mechanical calibration
//
//  Steps the driver must issue for 1 cm of carriage travel. Derived from the
//  motor's 400 steps/revolution and the lead screw's pitch.
//
//  CALIBRATE THIS before taking measurements: command a long move (say 10 cm),
//  measure the real travel with a gauge, and scale the constant by
//  (commanded / measured). Every distance the bench reports depends on it.
// ---------------------------------------------------------------------------
const long STEPS_PER_CM = 800;

const float TRAVEL_MAX_CM = 80.0;  // usable travel of the guide

// ---------------------------------------------------------------------------
//  Motion profile
//
//  Below STEP_RATE_MIN the motion is needlessly slow; above STEP_RATE_MAX the
//  motor rattles and can lose steps, which would corrupt the position count.
//
//  STEP_RATE_START is the rate every move starts and ends at. It must be low
//  enough for the motor to follow a standing start without ramping.
//
//  ACCEL is in steps/s^2. At 4000, going from 200 to 2500 steps/s takes about
//  0.6 s and 780 steps (just under 1 cm). Lower it if the motor still stalls
//  at the start of a move; raise it if moves feel sluggish.
// ---------------------------------------------------------------------------
const unsigned int STEP_RATE_MIN     =  200;  // steps/s
const unsigned int STEP_RATE_MAX     = 2500;  // steps/s
const unsigned int STEP_RATE_DEFAULT = 1200;  // steps/s
const unsigned int STEP_RATE_START   =  200;  // steps/s
const unsigned long ACCEL            = 4000;  // steps/s^2

// ---------------------------------------------------------------------------
//  Homing
//
//  After the fast approach finds the switch, the carriage backs off by
//  HOMING_BACKOFF_STEPS and comes back at HOMING_SLOW_RATE. If the switch is
//  not found again within HOMING_SEARCH_STEPS, homing fails rather than
//  driving on indefinitely.
// ---------------------------------------------------------------------------
const unsigned int HOMING_SLOW_RATE     = 200;  // steps/s
const long         HOMING_BACKOFF_STEPS = 160;  // 2 mm
const long         HOMING_SEARCH_STEPS  = 400;  // 5 mm

// ---------------------------------------------------------------------------
//  Limit switch debounce
//
//  A change of switch state is believed only after LIMIT_DEBOUNCE_SAMPLES
//  consecutive agreeing reads. The count is sized for a 5 ms window at the
//  fastest ISR rate (2 * STEP_RATE_MAX); at lower rates the window is longer,
//  never shorter. Mechanical contacts settle well inside 1 ms.
//
//  Because the count is fixed and the ISR runs at twice the step rate, a
//  switch is acted on about LIMIT_DEBOUNCE_SAMPLES / 2 = 12 steps (0.15 mm)
//  after it physically closes, at any speed. For homing this offset is
//  constant, so it is absorbed into the zero and does not affect
//  repeatability.
// ---------------------------------------------------------------------------
const unsigned int LIMIT_DEBOUNCE_MS = 5;
const uint8_t LIMIT_DEBOUNCE_SAMPLES =
    (uint8_t)(2UL * STEP_RATE_MAX * LIMIT_DEBOUNCE_MS / 1000UL);  // = 25

// ---------------------------------------------------------------------------
//  State
// ---------------------------------------------------------------------------
enum Mode : uint8_t {
  MODE_IDLE,
  MODE_HOMING_FAST,     // towards home at cruise rate, until the switch
  MODE_HOMING_BACKOFF,  // away from home at HOMING_SLOW_RATE
  MODE_HOMING_SLOW,     // towards home at HOMING_SLOW_RATE, sets the zero
  MODE_MOVING
};

// Set by the ISR when a motion ends, printed and cleared by loop().
enum Event : uint8_t {
  EVENT_NONE,
  EVENT_HOMED,
  EVENT_ARRIVED,
  EVENT_LIMIT_STOP,
  EVENT_HOMING_STUCK,      // home switch still pressed after the back-off
  EVENT_HOMING_NOT_FOUND,  // home switch not found again in the slow phase
  EVENT_HOMING_FAR_LIMIT   // far switch hit while backing off
};

volatile Mode  g_mode          = MODE_IDLE;
volatile Event g_event         = EVENT_NONE;
volatile long  g_positionSteps = 0;      // signed, 0 = home switch
volatile long  g_targetSteps   = 0;      // MOVING target, or end of a homing phase
volatile bool  g_towardHome    = true;   // current direction of travel
volatile bool  g_homed         = false;
volatile bool  g_stepPinHigh   = false;

// Current step rate in fixed point, 1/256 steps/s (RATE_SHIFT fractional
// bits). The extra resolution keeps the per-step speed increment
// (ACCEL / rate, about 1.6 steps/s at the top of the range) from being
// rounded away; with whole steps/s the deceleration would come out ~3 %
// short and the carriage would arrive well above STEP_RATE_START.
const uint8_t RATE_SHIFT = 8;
static inline unsigned long toRateFx(unsigned int rate) {
  return (unsigned long)rate << RATE_SHIFT;
}

volatile unsigned long g_rateFx     = (unsigned long)STEP_RATE_START << RATE_SHIFT;
volatile unsigned int  g_cruiseRate = STEP_RATE_DEFAULT;

volatile bool    g_limitHome = false;  // debounced state of each switch
volatile bool    g_limitFar  = false;
volatile uint8_t g_homeCount = 0;      // debounce counters
volatile uint8_t g_farCount  = 0;

float g_targetCm = 0.0;

// ---------------------------------------------------------------------------
//  Timer1: CTC mode, prescaler 8.
//
//      f_isr = 16 MHz / (8 * (OCR1A + 1))
//
//  The ISR toggles STEP, so it must run at twice the step rate:
//
//      OCR1A = 16e6 / (8 * 2 * rate) - 1 = 1e6 / rate - 1
//
//  With the rate held in 1/256 steps/s this becomes 256e6 / rateFx - 1.
//  (256e6 still fits in an unsigned long.)
//
//  rate = 200  ->  OCR1A = 4999
//  rate = 2500 ->  OCR1A =  399      both well inside the 16-bit range.
//
//  The value is written from inside the compare ISR, right after the counter
//  has wrapped to 0, so it takes effect for the half-period that follows.
// ---------------------------------------------------------------------------
static inline void applyRateFx(unsigned long rateFx) {
  OCR1A = (unsigned int)(256000000UL / rateFx - 1UL);
}

void timerInit() {
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;
  applyRateFx(toRateFx(STEP_RATE_START));
  TCCR1B |= (1 << WGM12);   // CTC, TOP = OCR1A
  TCCR1B |= (1 << CS11);    // prescaler 8
  TIMSK1 |= (1 << OCIE1A);  // enable compare-match A interrupt
  interrupts();
}

// ---------------------------------------------------------------------------
//  Limit switches
// ---------------------------------------------------------------------------
static inline bool limitPressed(uint8_t pin) {
  const bool level = (digitalRead(pin) == HIGH);
  return LIMIT_ACTIVE_HIGH ? level : !level;
}

// Debounce by integration: a reading that disagrees with the accepted state
// has to repeat LIMIT_DEBOUNCE_SAMPLES times in a row before it is believed.
// Any single spurious sample is discarded.
static void pollLimits() {
  const bool homePressed = limitPressed(PIN_LIMIT_HOME);
  if (homePressed == g_limitHome) {
    g_homeCount = 0;
  } else if (++g_homeCount >= LIMIT_DEBOUNCE_SAMPLES) {
    g_limitHome = homePressed;
    g_homeCount = 0;
  }

  const bool farPressed = limitPressed(PIN_LIMIT_FAR);
  if (farPressed == g_limitFar) {
    g_farCount = 0;
  } else if (++g_farCount >= LIMIT_DEBOUNCE_SAMPLES) {
    g_limitFar = farPressed;
    g_farCount = 0;
  }
}

// Take the switches as they are right now. Called when a motion command
// arrives, so the command acts on the present state of the bench rather than
// on a reading that may be up to one debounce window old.
static void resyncLimits() {
  noInterrupts();
  g_limitHome = limitPressed(PIN_LIMIT_HOME);
  g_limitFar  = limitPressed(PIN_LIMIT_FAR);
  g_homeCount = 0;
  g_farCount  = 0;
  interrupts();
}

// ---------------------------------------------------------------------------
//  Motion helpers (called with interrupts disabled, or from the ISR)
// ---------------------------------------------------------------------------
static void setDirection(bool towardHome) {
  g_towardHome = towardHome;
  digitalWrite(PIN_DIR, towardHome ? LOW : HIGH);
}

static void setConstantRate(unsigned int rate) {
  g_rateFx = toRateFx(rate);
  applyRateFx(g_rateFx);
}

static void goIdle(Event event) {
  g_mode = MODE_IDLE;
  digitalWrite(PIN_STEP, LOW);
  g_stepPinHigh = false;
  setConstantRate(STEP_RATE_START);
  g_event = event;
}

// Speed profile, called after every step of a ramped move (MOVING and the
// fast homing phase). Over one step the speed changes by ACCEL / rate, which
// is v dv = a ds written for ds = 1 step.
static void updateRate() {
  const unsigned long startFx  = toRateFx(STEP_RATE_START);
  const unsigned long cruiseFx = toRateFx(g_cruiseRate);
  unsigned long rateFx = g_rateFx;

  // ACCEL / rate in steps/s, in fixed point, rounded to nearest:
  //   (ACCEL << RATE_SHIFT) / (rateFx >> RATE_SHIFT)
  // = (ACCEL << 2*RATE_SHIFT) / rateFx.   4000 << 16 < 2^32.
  const unsigned long deltaFx =
      ((ACCEL << (2 * RATE_SHIFT)) + rateFx / 2UL) / rateFx;

  bool mustBrake = false;
  if (g_mode == MODE_MOVING) {
    // Steps needed to slow from the current rate to STEP_RATE_START:
    //   (rate^2 - start^2) / (2 * ACCEL)
    // Compared by cross-multiplication to avoid a second division. All
    // products stay below 2^32 (remaining <= 64000, rate <= 2500).
    const long diff = g_targetSteps - g_positionSteps;
    const unsigned long remaining = (unsigned long)(diff < 0 ? -diff : diff);
    const unsigned long rate      = rateFx >> RATE_SHIFT;
    const unsigned long startRate = STEP_RATE_START;
    mustBrake = remaining * 2UL * ACCEL <= rate * rate - startRate * startRate;
  }

  if (mustBrake || rateFx > cruiseFx) {
    // Slow down, but not below the cruise rate unless braking for the end.
    const unsigned long floorFx = mustBrake ? startFx : cruiseFx;
    rateFx = (rateFx > floorFx + deltaFx) ? rateFx - deltaFx : floorFx;
  } else if (rateFx < cruiseFx) {
    rateFx += deltaFx;
    if (rateFx > cruiseFx) rateFx = cruiseFx;
  }

  g_rateFx = rateFx;
  applyRateFx(rateFx);
}

// ---------------------------------------------------------------------------
//  Motion ISR
// ---------------------------------------------------------------------------
ISR(TIMER1_COMPA_vect) {
  pollLimits();

  if (g_mode == MODE_IDLE) {
    return;
  }

  // Second half of a step pulse: just bring STEP low. All decisions are taken
  // before a rising edge.
  if (g_stepPinHigh) {
    digitalWrite(PIN_STEP, LOW);
    g_stepPinHigh = false;
    return;
  }

  // --- Phase transitions. Each one returns without stepping, so a direction
  // change written here is stable for a full half-period before the next
  // rising edge: the driver always sees valid DIR setup time.
  switch (g_mode) {
    case MODE_HOMING_FAST:
      if (g_limitHome) {
        setDirection(false);
        setConstantRate(HOMING_SLOW_RATE);
        g_targetSteps = g_positionSteps + HOMING_BACKOFF_STEPS;
        g_mode = MODE_HOMING_BACKOFF;
        return;
      }
      break;

    case MODE_HOMING_BACKOFF:
      if (g_positionSteps >= g_targetSteps) {
        if (g_limitHome) {
          goIdle(EVENT_HOMING_STUCK);
          return;
        }
        setDirection(true);
        g_targetSteps = g_positionSteps - HOMING_SEARCH_STEPS;
        g_mode = MODE_HOMING_SLOW;
        return;
      }
      break;

    case MODE_HOMING_SLOW:
      if (g_limitHome) {
        g_positionSteps = 0;
        g_homed         = true;
        goIdle(EVENT_HOMED);
        return;
      }
      if (g_positionSteps <= g_targetSteps) {
        goIdle(EVENT_HOMING_NOT_FOUND);
        return;
      }
      break;

    case MODE_MOVING:
      if (g_positionSteps == g_targetSteps) {
        goIdle(EVENT_ARRIVED);
        return;
      }
      break;

    default:
      break;
  }

  // A switch blocks motion towards itself only. Moving away is always allowed,
  // so the carriage can never be trapped against an end stop.
  if ((g_towardHome && g_limitHome) || (!g_towardHome && g_limitFar)) {
    goIdle(g_mode == MODE_MOVING ? EVENT_LIMIT_STOP : EVENT_HOMING_FAR_LIMIT);
    return;
  }

  digitalWrite(PIN_STEP, HIGH);
  g_stepPinHigh = true;
  g_positionSteps += g_towardHome ? -1 : +1;  // one step per rising edge

  if (g_mode == MODE_MOVING || g_mode == MODE_HOMING_FAST) {
    updateRate();
  }
}

// ---------------------------------------------------------------------------
//  Atomic access to state shared with the ISR
// ---------------------------------------------------------------------------
static long readPositionSteps() {
  noInterrupts();
  const long p = g_positionSteps;
  interrupts();
  return p;
}

static Mode readMode() {
  noInterrupts();
  const Mode m = g_mode;
  interrupts();
  return m;
}

static Event takeEvent() {
  noInterrupts();
  const Event e = g_event;
  g_event = EVENT_NONE;
  interrupts();
  return e;
}

// ---------------------------------------------------------------------------
//  Commands
// ---------------------------------------------------------------------------
static bool requireIdle() {
  if (readMode() != MODE_IDLE) {
    Serial.println(F("error: busy, send 'c' first"));
    return false;
  }
  return true;
}

void startHoming() {
  if (!requireIdle()) return;

  resyncLimits();
  noInterrupts();
  g_homed = false;
  g_event = EVENT_NONE;
  if (g_limitHome) {
    // Already resting on the switch: skip the fast approach.
    setDirection(false);
    setConstantRate(HOMING_SLOW_RATE);
    g_targetSteps = g_positionSteps + HOMING_BACKOFF_STEPS;
    g_mode = MODE_HOMING_BACKOFF;
  } else {
    setDirection(true);
    setConstantRate(STEP_RATE_START);
    g_mode = MODE_HOMING_FAST;
  }
  interrupts();
  Serial.println(F("homing..."));
}

void startMove() {
  if (!requireIdle()) return;

  if (!g_homed) {
    Serial.println(F("warning: not homed, position is relative. Send 'a' first."));
  }

  const long target = lround(g_targetCm * (float)STEPS_PER_CM);

  resyncLimits();
  noInterrupts();
  g_targetSteps = target;
  g_event = EVENT_NONE;
  setDirection(target < g_positionSteps);
  setConstantRate(STEP_RATE_START);
  g_mode = MODE_MOVING;
  interrupts();

  Serial.print(F("moving to "));
  Serial.print(g_targetCm, 2);
  Serial.println(F(" cm"));
}

// Immediate stop, for emergencies. Stopping at full speed can lose steps, so
// re-home before trusting the position again after stopping a fast move.
void stopMotion() {
  noInterrupts();
  const bool wasHoming = (g_mode == MODE_HOMING_FAST ||
                          g_mode == MODE_HOMING_BACKOFF ||
                          g_mode == MODE_HOMING_SLOW);
  goIdle(EVENT_NONE);
  interrupts();
  Serial.println(wasHoming ? F("stopped, homing aborted") : F("stopped"));
}

void setTargetCm(float cm) {
  g_targetCm = cm;
  Serial.print(F("target = "));
  Serial.print(g_targetCm, 2);
  Serial.println(F(" cm"));
}

void setStepRate(unsigned int stepsPerSecond) {
  noInterrupts();
  g_cruiseRate = stepsPerSecond;  // a move in progress ramps to the new rate
  interrupts();
  Serial.print(F("rate = "));
  Serial.print(stepsPerSecond);
  Serial.println(F(" steps/s"));
}

static const __FlashStringHelper* modeName(Mode m) {
  switch (m) {
    case MODE_IDLE:           return F("idle");
    case MODE_HOMING_FAST:    return F("homing (fast approach)");
    case MODE_HOMING_BACKOFF: return F("homing (back-off)");
    case MODE_HOMING_SLOW:    return F("homing (slow approach)");
    case MODE_MOVING:         return F("moving");
  }
  return F("?");
}

void printStatus() {
  const long  steps = readPositionSteps();
  const float cm    = (float)steps / (float)STEPS_PER_CM;
  const Mode  m     = readMode();
  noInterrupts();
  const unsigned int cruise = g_cruiseRate;
  interrupts();

  Serial.println(F("--- bench axis ---"));
  Serial.print(F("position : ")); Serial.print(cm, 3);
  Serial.print(F(" cm ("));       Serial.print(steps);
  Serial.println(F(" steps)"));
  Serial.print(F("target   : ")); Serial.print(g_targetCm, 2);
  Serial.println(F(" cm"));
  Serial.print(F("rate     : ")); Serial.print(cruise);
  Serial.println(F(" steps/s"));
  Serial.print(F("homed    : ")); Serial.println(g_homed ? F("yes") : F("no"));
  Serial.print(F("mode     : ")); Serial.println(modeName(m));
  Serial.print(F("limits   : home="));
  Serial.print(g_limitHome ? 1 : 0);
  Serial.print(F(" far="));
  Serial.println(g_limitFar ? 1 : 0);
}

static void reportEvent(Event e) {
  switch (e) {
    case EVENT_NONE:             break;
    case EVENT_HOMED:            Serial.println(F("homed")); break;
    case EVENT_ARRIVED:          Serial.println(F("arrived")); break;
    case EVENT_LIMIT_STOP:       Serial.println(F("stopped by limit switch")); break;
    case EVENT_HOMING_STUCK:     Serial.println(F("homing failed: home switch still pressed after back-off")); break;
    case EVENT_HOMING_NOT_FOUND: Serial.println(F("homing failed: home switch not found in slow approach")); break;
    case EVENT_HOMING_FAR_LIMIT: Serial.println(F("homing failed: far switch hit during back-off")); break;
  }
}

// ---------------------------------------------------------------------------
//  Serial line parser
//
//  A command is a letter, optionally followed by a number, terminated by CR,
//  LF or both. Numbers are parsed strictly: "p", "p20cm" and "v-5" are
//  rejected instead of being read as 0 or wrapped around, so a typo can never
//  silently move the carriage somewhere other than intended.
// ---------------------------------------------------------------------------
const uint8_t LINE_MAX = 24;
char    g_line[LINE_MAX];
uint8_t g_lineLen      = 0;
bool    g_lineOverflow = false;

static const char* skipSpaces(const char* s) {
  while (*s == ' ' || *s == '\t') ++s;
  return s;
}

// True if s holds exactly one number and nothing else but spaces.
static bool parseNumber(const char* s, double* out) {
  s = skipSpaces(s);
  if (*s == '\0') return false;
  char* end;
  *out = strtod(s, &end);
  if (end == s) return false;
  return *skipSpaces(end) == '\0';
}

// Same, for a whole number in decimal.
static bool parseInteger(const char* s, long* out) {
  s = skipSpaces(s);
  if (*s == '\0') return false;
  char* end;
  *out = strtol(s, &end, 10);
  if (end == s) return false;
  return *skipSpaces(end) == '\0';
}

static void processLine(const char* line) {
  line = skipSpaces(line);
  if (*line == '\0') return;  // blank line

  const char  command = line[0];
  const char* arg     = line + 1;
  const bool  hasArg  = *skipSpaces(arg) != '\0';
  double value;
  long   integer;

  switch (command) {
    case 'a':
    case 'b':
    case 'c':
    case '?':
      if (hasArg) {
        Serial.println(F("error: this command takes no argument"));
        return;
      }
      if (command == 'a')      startHoming();
      else if (command == 'b') startMove();
      else if (command == 'c') stopMotion();
      else                     printStatus();
      return;

    case 'p':
      if (!parseNumber(arg, &value)) {
        Serial.println(F("error: expected p<cm>, e.g. p20.5"));
      } else if (value < 0.0 || value > TRAVEL_MAX_CM) {
        Serial.print(F("error: target must be between 0 and "));
        Serial.print(TRAVEL_MAX_CM, 1);
        Serial.println(F(" cm"));
      } else {
        setTargetCm((float)value);
      }
      return;

    case 'v':
      if (!parseInteger(arg, &integer)) {
        Serial.println(F("error: expected v<steps/s>, e.g. v1200"));
      } else if (integer < (long)STEP_RATE_MIN || integer > (long)STEP_RATE_MAX) {
        Serial.print(F("error: rate must be between "));
        Serial.print(STEP_RATE_MIN);
        Serial.print(F(" and "));
        Serial.print(STEP_RATE_MAX);
        Serial.println(F(" steps/s"));
      } else {
        setStepRate((unsigned int)integer);
      }
      return;

    default:
      Serial.println(F("error: unknown command (a | b | c | p<cm> | v<steps/s> | ?)"));
      return;
  }
}

static void readSerial() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();

    if (c == '\r' || c == '\n') {
      if (g_lineOverflow) {
        Serial.println(F("error: line too long"));
      } else {
        g_line[g_lineLen] = '\0';
        processLine(g_line);
      }
      g_lineLen      = 0;
      g_lineOverflow = false;
    } else if (g_lineLen < LINE_MAX - 1) {
      g_line[g_lineLen++] = c;
    } else {
      g_lineOverflow = true;
    }
  }
}

// ---------------------------------------------------------------------------
//  Setup and main loop
// ---------------------------------------------------------------------------
void setup() {
  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR,  OUTPUT);
  digitalWrite(PIN_STEP, LOW);
  digitalWrite(PIN_DIR,  LOW);

  pinMode(PIN_LIMIT_HOME, LIMIT_ACTIVE_HIGH ? INPUT : INPUT_PULLUP);
  pinMode(PIN_LIMIT_FAR,  LIMIT_ACTIVE_HIGH ? INPUT : INPUT_PULLUP);

  Serial.begin(9600);

  // Seed the debounced state from the switches as they actually are at
  // power-up, so a carriage already resting on an end stop is known about.
  resyncLimits();
  timerInit();

  Serial.println(F("bench axis ready - a home | b move | c stop | p<cm> | v<steps/s> | ?"));
}

void loop() {
  reportEvent(takeEvent());
  readSerial();
}
