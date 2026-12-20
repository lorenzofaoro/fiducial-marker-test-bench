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
 *  Serial interface (9600 baud, newline-terminated)
 *  ------------------------------------------------
 *    a            home the carriage onto the lower limit switch (sets 0)
 *    b            move to the stored target position
 *    c            stop where it is
 *    p<cm>        set the target position in cm        e.g.  p20.5
 *    v<steps/s>   set the step rate                    e.g.  v1200
 *    ?            print status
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
 *  3. The limit switches are *polled* inside the ISR and debounced by
 *     requiring several consecutive agreeing reads, rather than being latched
 *     by an edge interrupt. An edge-triggered latch is what caused the
 *     original fault: contact chatter on release produced extra edges, the
 *     stop flag was re-asserted after being cleared, and the axis stayed
 *     blocked. A debounced level read cannot stick, because the flag always
 *     follows the real state of the contact.
 *
 *  4. A limit switch only blocks motion *towards itself*. Motion away from a
 *     pressed switch is always allowed, which is what makes it possible to
 *     drive off the switch after homing without any special-case logic.
 *
 *  5. Position is tracked as a signed step count from home, incremented on
 *     the rising edge of STEP only. One motor step is one rising edge; the
 *     ISR runs at twice the step rate because it toggles the pin.
 *
 *  Multi-byte variables shared between the ISR and loop() are declared
 *  volatile and are read or written with interrupts briefly disabled, since
 *  access to a long is not atomic on an 8-bit AVR.
 * ============================================================================
 */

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

// ---------------------------------------------------------------------------
//  Motion limits
//
//  Below STEP_RATE_MIN the motion is needlessly slow; above STEP_RATE_MAX the
//  motor rattles and can lose steps, which would corrupt the position count.
// ---------------------------------------------------------------------------
const unsigned int STEP_RATE_MIN     =  200;  // steps/s
const unsigned int STEP_RATE_MAX     = 2500;  // steps/s
const unsigned int STEP_RATE_DEFAULT = 1200;  // steps/s

const float TRAVEL_MAX_CM = 80.0;  // usable travel of the guide

// Debounce window, in milliseconds: how long a change of switch state must
// persist before it is believed. Mechanical contacts settle well inside 1 ms,
// so 5 ms is a comfortable margin.
//
// The ISR frequency follows the step rate, so the equivalent sample count is
// recomputed whenever the rate changes (see setStepRate). A fixed count would
// shrink to barely 1.5 ms at the top of the speed range, which is too close to
// the chatter it is meant to reject.
const unsigned int LIMIT_DEBOUNCE_MS  = 5;
const uint8_t      LIMIT_DEBOUNCE_MIN = 4;
const uint8_t      LIMIT_DEBOUNCE_MAX = 200;

// ---------------------------------------------------------------------------
//  State
// ---------------------------------------------------------------------------
enum Mode : uint8_t { MODE_IDLE, MODE_HOMING, MODE_MOVING };

volatile Mode  g_mode          = MODE_IDLE;
volatile long  g_positionSteps = 0;      // signed, 0 = home switch
volatile long  g_targetSteps   = 0;
volatile bool  g_homed         = false;
volatile bool  g_stepPinHigh   = false;

volatile bool  g_limitHome     = false;  // debounced state of each switch
volatile bool  g_limitFar      = false;
volatile uint8_t g_homeCount   = 0;      // debounce counters
volatile uint8_t g_farCount    = 0;
volatile uint8_t g_debounceCount = LIMIT_DEBOUNCE_MIN;  // samples, set by rate

unsigned int   g_stepRate      = STEP_RATE_DEFAULT;
float          g_targetCm      = 0.0;

// ---------------------------------------------------------------------------
//  Timer1: CTC mode, prescaler 8.
//
//      f_isr = 16 MHz / (8 * (OCR1A + 1))
//
//  The ISR toggles STEP, so it must run at twice the desired step rate:
//
//      OCR1A = 16e6 / (8 * 2 * rate) - 1 = 1e6 / rate - 1
//
//  rate = 200  ->  OCR1A = 4999
//  rate = 2500 ->  OCR1A =  399      both well inside the 16-bit range.
// ---------------------------------------------------------------------------
void setStepRate(unsigned int stepsPerSecond) {
  if (stepsPerSecond < STEP_RATE_MIN) stepsPerSecond = STEP_RATE_MIN;
  if (stepsPerSecond > STEP_RATE_MAX) stepsPerSecond = STEP_RATE_MAX;

  const unsigned long ocr = 1000000UL / (unsigned long)stepsPerSecond - 1UL;

  // The ISR runs at twice the step rate, so a 5 ms debounce window is
  // 2 * rate * 0.005 = rate / 100 samples.
  unsigned long samples = ((unsigned long)stepsPerSecond * LIMIT_DEBOUNCE_MS) / 500UL;
  if (samples < LIMIT_DEBOUNCE_MIN) samples = LIMIT_DEBOUNCE_MIN;
  if (samples > LIMIT_DEBOUNCE_MAX) samples = LIMIT_DEBOUNCE_MAX;

  noInterrupts();
  OCR1A           = (unsigned int)ocr;
  TCNT1           = 0;
  g_debounceCount = (uint8_t)samples;
  g_homeCount     = 0;
  g_farCount      = 0;
  interrupts();

  g_stepRate = stepsPerSecond;
}

void timerInit() {
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;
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
// has to repeat LIMIT_DEBOUNCE_COUNT times in a row before it is believed.
// Any single spurious sample is discarded.
static void pollLimits() {
  const bool homePressed = limitPressed(PIN_LIMIT_HOME);
  if (homePressed == g_limitHome) {
    g_homeCount = 0;
  } else if (++g_homeCount >= g_debounceCount) {
    g_limitHome = homePressed;
    g_homeCount = 0;
  }

  const bool farPressed = limitPressed(PIN_LIMIT_FAR);
  if (farPressed == g_limitFar) {
    g_farCount = 0;
  } else if (++g_farCount >= g_debounceCount) {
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

static inline void releaseStepPin() {
  digitalWrite(PIN_STEP, LOW);
  g_stepPinHigh = false;
}

// ---------------------------------------------------------------------------
//  Motion ISR
// ---------------------------------------------------------------------------
ISR(TIMER1_COMPA_vect) {
  pollLimits();

  if (g_mode == MODE_IDLE) {
    releaseStepPin();
    return;
  }

  // Homing finishes the moment the home switch is reached.
  //
  // The carriage overtravels by the length of the debounce window: at 1200
  // steps/s that is about 10 steps, roughly 0.12 mm. The overtravel is
  // repeatable at a given step rate but scales with it, so ALWAYS HOME AT THE
  // SAME RATE between acquisitions - otherwise the zero datum shifts by a
  // tenth of a millimetre or so between runs.
  if (g_mode == MODE_HOMING && g_limitHome) {
    g_positionSteps = 0;
    g_homed         = true;
    g_mode          = MODE_IDLE;
    releaseStepPin();
    return;
  }

  if (g_mode == MODE_MOVING && g_positionSteps == g_targetSteps) {
    g_mode = MODE_IDLE;
    releaseStepPin();
    return;
  }

  const bool towardHome = (g_mode == MODE_HOMING) ||
                          (g_targetSteps < g_positionSteps);

  // A switch blocks motion towards itself only. Moving away is always allowed,
  // so the carriage can never be trapped against an end stop.
  if ((towardHome && g_limitHome) || (!towardHome && g_limitFar)) {
    g_mode = MODE_IDLE;
    releaseStepPin();
    return;
  }

  // DIR is written on both half-cycles, so it is stable long before the next
  // rising edge: the driver always sees valid setup time.
  digitalWrite(PIN_DIR, towardHome ? LOW : HIGH);

  if (g_stepPinHigh) {
    digitalWrite(PIN_STEP, LOW);
    g_stepPinHigh = false;
  } else {
    digitalWrite(PIN_STEP, HIGH);
    g_stepPinHigh = true;
    g_positionSteps += towardHome ? -1 : +1;  // one step per rising edge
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

// ---------------------------------------------------------------------------
//  Commands
// ---------------------------------------------------------------------------
void startHoming() {
  resyncLimits();
  noInterrupts();
  g_mode  = MODE_HOMING;
  g_homed = false;
  interrupts();
  Serial.println(F("homing..."));
}

void startMove() {
  if (!g_homed) {
    Serial.println(F("warning: not homed, position is relative. Send 'a' first."));
  }

  const long target = (long)(g_targetCm * (float)STEPS_PER_CM);

  resyncLimits();
  noInterrupts();
  g_targetSteps = target;
  g_mode        = MODE_MOVING;
  interrupts();

  Serial.print(F("moving to "));
  Serial.print(g_targetCm, 2);
  Serial.println(F(" cm"));
}

void stopMotion() {
  noInterrupts();
  g_mode = MODE_IDLE;
  interrupts();
  Serial.println(F("stopped"));
}

void setTargetCm(float cm) {
  if (cm < 0.0)            cm = 0.0;
  if (cm > TRAVEL_MAX_CM)  cm = TRAVEL_MAX_CM;
  g_targetCm = cm;

  Serial.print(F("target = "));
  Serial.print(g_targetCm, 2);
  Serial.println(F(" cm"));
}

void printStatus() {
  const long  steps = readPositionSteps();
  const float cm    = (float)steps / (float)STEPS_PER_CM;
  const Mode  m     = readMode();

  Serial.println(F("--- bench axis ---"));
  Serial.print(F("position : ")); Serial.print(cm, 3);
  Serial.print(F(" cm ("));       Serial.print(steps);
  Serial.println(F(" steps)"));
  Serial.print(F("target   : ")); Serial.print(g_targetCm, 2);
  Serial.println(F(" cm"));
  Serial.print(F("rate     : ")); Serial.print(g_stepRate);
  Serial.println(F(" steps/s"));
  Serial.print(F("homed    : ")); Serial.println(g_homed ? F("yes") : F("no"));
  Serial.print(F("mode     : "));
  Serial.println(m == MODE_IDLE   ? F("idle")
               : m == MODE_HOMING ? F("homing")
                                  : F("moving"));
  Serial.print(F("limits   : home="));
  Serial.print(g_limitHome ? 1 : 0);
  Serial.print(F(" far="));
  Serial.println(g_limitFar ? 1 : 0);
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
  Serial.setTimeout(100);

  timerInit();
  setStepRate(STEP_RATE_DEFAULT);

  // Seed the debounced state from the switches as they actually are at
  // power-up, so a carriage already resting on an end stop is known about.
  resyncLimits();

  Serial.println(F("bench axis ready - a home | b move | c stop | p<cm> | v<steps/s> | ?"));
}

void loop() {
  if (Serial.available() <= 0) {
    return;
  }

  const char command = (char)Serial.read();

  switch (command) {
    case 'a':
      startHoming();
      break;

    case 'b':
      startMove();
      break;

    case 'c':
      stopMotion();
      break;

    case 'p':
      setTargetCm(Serial.parseFloat());
      break;

    case 'v':
      setStepRate((unsigned int)Serial.parseInt());
      Serial.print(F("rate = "));
      Serial.print(g_stepRate);
      Serial.println(F(" steps/s"));
      break;

    case '?':
      printStatus();
      break;

    default:
      break;  // ignore newlines, spaces and anything unrecognised
  }
}
