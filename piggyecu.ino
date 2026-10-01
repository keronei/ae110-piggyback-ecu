#include <avr/pgmspace.h>
#include <EEPROM.h>
//#include <avr/wdt.h>

#include <avr/sleep.h>

#define myubbr (16000000 / 16 / 9600 - 1)

// Set to 1 to run the raw IGT dwell-logging test (see loop()).
// This swaps the normal heartbeat debug line for RPM/VB/RawDwell/CalcDwell
// samples and does not touch the firing/sync logic.
#define CFG_RAW_IGT_LOG 1

// Set to 1 to actually apply the dwell-recovery delay (Timer4-scheduled
// coil-off aligned to the predicted real stock fall). Set to 0 for a plain
// data-collection build: fires immediately on the rising edge (same as
// before the delay scheme existed) while RawDwell/CalcDwell/SparkDeltaUs
// logging keeps working normally - lets you rev/drive without the delay
// in the loop while still gathering calibration data. All the Timer4/delay
// code stays in place either way; this just short-circuits it to delay=0.
// CURRENTLY 1 - delay enabled, per the drive log this table was built from.
#define ENABLE_DWELL_DELAY 1

volatile unsigned long timer2_overflow_count;

volatile float vbatt_filtered = 12.0;  // initial guess (safe)

volatile uint8_t batteryTick = 0;

unsigned long microSeconds(void) {
  unsigned long m;
  uint8_t t;
  uint8_t oldSREG = SREG;  // Save the current interrupt state

  cli();  // Disable interrupts
  m = timer2_overflow_count;
  t = TCNT2;

  // Check if Timer2 overflowed JUST before or during our read.
  // TIFR2 is the Timer Interrupt Flag Register.
  // TOV2 is the Timer Overflow Flag bit.
  if ((TIFR2 & _BV(TOV2)) && (t < 255)) {
    m++;
  }
  SREG = oldSREG;  // Restore interrupts to what they were (safely!)

  // Math: (Overflows * 256 + TimerTicks) * prescaler_factor
  // Assuming 16MHz and 128 prescaler (8us per tick)
  return ((m << 8) + t) * 4;
}


unsigned long elapsedMicroseconds(unsigned long startMicroSeconds, unsigned long currentMicroseconds) {
  if (currentMicroseconds >= startMicroSeconds) {
    return currentMicroseconds - startMicroSeconds;
  }
  return 0xFFFFFFFF - (startMicroSeconds - currentMicroseconds);
}

unsigned long elapsedMicroseconds(unsigned long startMicroSeconds) {
  return elapsedMicroseconds(startMicroSeconds, microSeconds());
}

char intBuffer[12];

int gtcount = 0;
int allgtcount = 0;

volatile bool g_coil_trigger_active = false;

volatile int igtcountmiss = 0;
volatile int synccount = 0;

const int IGF_PIN = 4;

const int INDICATOR = 5;

const int SYNC_STATE_IND = 2;

const int COIL_4_PIN = 34;  // Red cyl 1-3-4-2
const int COIL_3_PIN = 32;  // Purple cyl
const int COIL_2_PIN = 38;  // Blue cyl
const int COIL_1_PIN = 30;  // Orange cyl


// State variables
volatile int nextCoilToFire = 0;

volatile unsigned long last_igt_time = 0;

volatile bool edgeDetected = false;
volatile unsigned long lastEdgeTime = 0;
volatile byte edgeCount = 0;

enum SyncState { WAITING_FOR_EDGE,
                 VALIDATING,
                 SYNCED };

SyncState syncState = WAITING_FOR_EDGE;
unsigned long firstEdgeTime = 0;
unsigned long edgeInterval = 0;
byte validEdgeCount = 0;

const unsigned long DWELL_MIN_US = 1000UL;
const unsigned long DWELL_MAX_US = 4000UL;  // known-safe ceiling per request - was 7000, capped back down

// --- Volatile state for ISR-friendly operation ---
volatile unsigned long lastDwellRequestMicros = 0;
volatile unsigned long currentDwellUs = 2000;  // default in case

// IIR smoothing
const float VBATT_ALPHA = 0.08;  // smoothing factor (0..1). larger = faster response

// Dwell table (voltage ascending). Base curve sourced from a 2ZR-FE/2ZR-FAE
// coil dwell spec (see DWELL_MAX_US note above), then capped at a known-safe
// 4000us ceiling - the 9-11V entries would otherwise call for 4500-6400us,
// clipped flat to 4000 instead. 12V and up were already under 4000 and are
// unchanged from the sourced curve.
const uint8_t TABLE_LEN = 8;
const float dwell_v[TABLE_LEN] = { 9.0, 10.0, 11.0, 12.0, 13.0, 14.0, 15.0, 16.0 };
const unsigned long dwell_us[TABLE_LEN] = {
  4000UL, 4000UL, 4000UL, 3700UL, 3000UL, 2600UL, 2300UL, 2100UL
};

// --- Dwell recovery: delay-then-dwell scheduling ---
// Goal: coil-OFF (spark) should land at the same point the stock ECU's real
// IGT pulse would have ended, WITHOUT holding the coil energized for the
// stock system's full (much longer) pulse width. We delay the dwell START
// by (predicted real pulse width - our actual required dwell), then dwell
// for just currentDwellUs as before.
//
// predict_rpm[]/predict_dwell_us[] below is the calibration table (RPM
// ascending), same structure as dwell_v[]/dwell_us[]. Sources:
//   553-648 RPM   - very-low idle, 200-RPM-bucket averages with 282 and 346
//                   samples respectively - real coverage of the current
//                   ~500 RPM idle, previously just flat-clamped from 766.
//   766-4482 RPM  - 200-RPM-bucket averages from an earlier drive log.
//   5129-5942 RPM - real coverage from two drive logs reaching up to 5942
//                   RPM, replacing the old single sparse 5400 sample and
//                   the long unmeasured/linearly-bridged gap above 4482.
//                   The 5506-5942 tail comes from few samples (1-3 each)
//                   and shows a slight uptick rather than continued
//                   decline - left as measured rather than smoothed, but
//                   worth re-verifying with more high-RPM samples later.
#define PREDICT_TABLE_LEN 27
const unsigned long predict_rpm[PREDICT_TABLE_LEN] = {
  553, 648, 766, 888, 1051, 1296, 1496, 1702, 1899, 2090, 2298, 2502, 2687,
  2896, 3103, 3271, 3497, 3696, 3901, 4124, 4355, 4482, 5129, 5357, 5506, 5730, 5942
};
const unsigned long predict_dwell_us[PREDICT_TABLE_LEN] = {
  8536, 8033, 7649, 7418, 6718, 5971, 5687, 5355, 5148, 4937, 4709, 4563, 4399,
  4293, 4295, 4259, 4262, 4263, 4218, 4195, 4085, 4136, 3760, 3680, 3564, 3583, 3628
};

volatile unsigned long ctrlLastRiseTime = 0;  // control-path RPM tracking - separate from raw-log vars
volatile unsigned long currentRpm = 0;
volatile unsigned long prevRpm = 0;        // currentRpm from one cycle earlier, for lag compensation
volatile bool rpmHistoryValid = false;     // true once we have two real intervals to compare
#define RPM_LAG_COMPENSATION_DIVISOR 2     // project half the last cycle's RPM delta forward; tune later with real acceleration data

volatile int pendingCoilPin = 0;       // coil queued to start dwell when Timer4's delay elapses
volatile bool dwellStartPending = false;

volatile unsigned long dwellCycleStartTime = 0;  // set at rising edge; used by the loop() safety backstop
volatile unsigned int backstopMissCount = 0;     // counts times the backstop had to force a coil off
#define SAFETY_MAX_CYCLE_US 18000UL  // rising-edge -> forced coil-off ceiling (delay + dwell), above worst-case idle numbers seen so far

void validateSync() {

  synccount++;

  if (edgeDetected) {

    edgeDetected = false;
    unsigned long t = lastEdgeTime;

    switch (syncState) {
      case WAITING_FOR_EDGE:
        firstEdgeTime = t;
        validEdgeCount = 1;
        syncState = VALIDATING;
        break;

      case VALIDATING:
        edgeInterval = t - firstEdgeTime;
        validEdgeCount++;

        if (validEdgeCount >= 2) {
          syncState = SYNCED;
          nextCoilToFire = COIL_2_PIN;
        }
        break;

      case SYNCED:
        break;
    }
  }
}

volatile unsigned long lastEdgeMicros = 0;
volatile unsigned int igtCountRejected = 0;
volatile unsigned int igtCountDeadTime = 0;
volatile unsigned int igtWhileUnsynced = 0;

static uint32_t lastIGF = 0;

volatile unsigned long ignore_igt_until = 0;
#define IGT_MIN_DEBOUNCE_US 500   // tune: 150..500
#define IGT_STABLE_VERIFY_US 120  // verify signal still high after N us

// --- Raw IGT logging (test mode) ---
// Captures the REAL rise/fall of the stock IGT signal, completely separate
// from the control-path variables above (lastEdgeMicros, ignore_igt_until,
// etc.) so this instrumentation can never influence firing behaviour.
volatile unsigned long rawRiseTime = 0;      // time of most recent rising edge
volatile unsigned long rawPrevRiseTime = 0;  // time of the rising edge before that (for RPM)
volatile unsigned long rawDwellUs = 0;       // most recent real fall - rise (stock dwell)
volatile unsigned long rawRpmForDwell = 0;   // RPM computed from the SAME two edges that bound rawDwellUs - trustworthy pairing, unlike a print-time snapshot
volatile unsigned long rawFallTime = 0;      // absolute time of the most recent real IGT falling edge

// How far our derived spark (coil-off) lands from the real stock IGT fall
// - i.e. how close the dwell-recovery scheme is actually landing spark to
// where the stock ECU intended it. Written from ISR(TIMER1_COMPA_vect).
volatile unsigned long ourSparkTime = 0;  // absolute time our dwell ended (coil off / spark)

// --- TEMPORARY: pin down the CalcDwell=4000 anomaly ---
// Captures the exact raw ADC count and vbat value at the moment they're
// handed to lookupDwellUs(), so we can see whether the input to that call
// really matches what gets printed as VB. Remove once resolved.
volatile int dbgRawADC = 0;
volatile float dbgVbatArg = 0;


// Turns the given coil on and starts Timer1 for the actual charge duration.
// Called either immediately from onIGTRising() (delay == 0) or from
// ISR(TIMER4_COMPA_vect) once the scheduled delay has elapsed.
void beginDwell(int coilPin) {
  if (coilPin == COIL_1_PIN) {
    PORTC |= (1 << PC7);  // Pin 30 HIGH
  } else if (coilPin == COIL_3_PIN) {
    PORTC |= (1 << PC5);  // Pin 32 HIGH
  } else if (coilPin == COIL_4_PIN) {
    PORTC |= (1 << PC3);  // Pin 34 HIGH
  } else if (coilPin == COIL_2_PIN) {
    PORTD |= (1 << PD7);  // Pin 38 HIGH
  }

  uint16_t ocr = (currentDwellUs * 2) - 1;

  TCCR1B = 0;
  TCNT1 = 0;  // Reset Timer1 count
  TIFR1 = (1 << OCF1A);
  OCR1A = ocr;

  TIMSK1 |= (1 << OCIE1A);
  TCCR1B = (1 << WGM12) | (1 << CS11);  // Start Timer1 with prescaler 8
}

// Predicts the stock ECU's real IGT pulse width (RawDwell) at a given RPM,
// via the same clamp-then-interpolate structure as lookupDwellUs(), using
// predict_rpm[]/predict_dwell_us[] above. Below the lowest calibrated RPM,
// returns the lowest table entry (matches "fixed idle delay" behaviour);
// above the highest, returns the highest entry.
// currentRpm is computed from the interval between the two most recent
// rising edges, so by construction it reflects the PREVIOUS cycle's speed,
// not the current one - harmless at steady RPM, but during a fast
// acceleration pull it systematically under-reads true current RPM, which
// (since real dwell decreases with RPM) makes predictedRawDwellUs() predict
// more delay than it should, pushing spark later right when it shouldn't.
// Projects forward using a fraction (RPM_LAG_COMPENSATION_DIVISOR) of the
// most recent cycle-to-cycle delta, rather than the full delta, to avoid
// amplifying ordinary idle RPM hunting into extra jitter. Returns
// currentRpm unchanged until a second real interval is available.
unsigned long projectedRpm(unsigned long curRpm, unsigned long prvRpm, bool historyValid) {
  if (!historyValid) return curRpm;

  long delta = (long)curRpm - (long)prvRpm;
  long projected = (long)curRpm + delta / RPM_LAG_COMPENSATION_DIVISOR;
  return (projected > 0) ? (unsigned long)projected : 0;
}

unsigned long predictedRawDwellUs(unsigned long rpm) {
  if (rpm <= predict_rpm[0]) return predict_dwell_us[0];
  if (rpm >= predict_rpm[PREDICT_TABLE_LEN - 1]) return predict_dwell_us[PREDICT_TABLE_LEN - 1];

  uint8_t i = 0;
  while (i < PREDICT_TABLE_LEN - 1 && rpm > predict_rpm[i + 1]) i++;

  unsigned long r0 = predict_rpm[i];
  unsigned long r1 = predict_rpm[i + 1];
  unsigned long d0 = predict_dwell_us[i];
  unsigned long d1 = predict_dwell_us[i + 1];

  float t = (float)(rpm - r0) / (float)(r1 - r0);
  // Cast to float before subtracting - d1 is usually smaller than d0, and
  // (d1 - d0) as unsigned long silently underflows/wraps instead of going
  // negative. Same trap lookupDwellUs() had; fixed here from the start.
  float dwe = (float)d0 + t * ((float)d1 - (float)d0);
  unsigned long d = (unsigned long)(dwe + 0.5f);

  return d;
}

void onIGTRising(void) {
  allgtcount++;

  if (syncState != SYNCED) {

    igtWhileUnsynced++;
    return;
  }

  unsigned long t = microSeconds();
  // simple coarse debounce to avoid extremely high frequency interrupts
  if ((t - lastEdgeMicros) <= IGT_MIN_DEBOUNCE_US) {  // 500 µs dead-time; tune to your engine
    igtCountRejected++;
    return;  // too early
  }

  if (t <= ignore_igt_until) {
    igtCountDeadTime++;
    return;
  }

  lastDwellRequestMicros = t;  // reuse t - nothing time-sensitive happened since it was taken

  lastEdgeMicros = t;

  // Control-path RPM (separate from the raw-log RPM calc). 0 on the very
  // first accepted edge - predictedRawDwellUs(0) treats that like <=1000 RPM.
  unsigned long interval = (ctrlLastRiseTime != 0) ? (t - ctrlLastRiseTime) : 0;
  ctrlLastRiseTime = t;
  if (interval > 0) {
    if (currentRpm != 0) {
      prevRpm = currentRpm;
      rpmHistoryValid = true;
    }
    currentRpm = 30000000UL / interval;
  }

  if (!g_coil_trigger_active) {
    gtcount++;

    last_igt_time = t;
    dwellCycleStartTime = t;

    unsigned long predicted = predictedRawDwellUs(projectedRpm(currentRpm, prevRpm, rpmHistoryValid));
    unsigned long delay = (predicted > currentDwellUs) ? (predicted - currentDwellUs) : 0;

#if !ENABLE_DWELL_DELAY
    delay = 0;  // data-collection build: always fire immediately
#endif

    g_coil_trigger_active = true;

    if (delay == 0) {
      beginDwell(nextCoilToFire);
    } else {
      pendingCoilPin = nextCoilToFire;
      dwellStartPending = true;
      startTimer4_us((uint16_t)delay);
    }

    // Covers the full delay + dwell window, not just the dwell itself.
    ignore_igt_until = lastDwellRequestMicros + delay + currentDwellUs + 300;

  } else {
    // Find a way to compensate for the miss here - spoils the whole flow if one is missed.
    igtcountmiss++;
    syncState = WAITING_FOR_EDGE;

    PORTC &= ~((1 << PC7) | (1 << PC5) | (1 << PC3));
    PORTD &= ~(1 << PD7);

    TCCR1B = 0;
    TCNT1 = 0;
    TCCR4B = (1 << WGM42);
    TIMSK4 &= ~(1 << OCIE4A);
    dwellStartPending = false;
    g_coil_trigger_active = false;
  }
}


//COP end
static uint8_t lastPINK = 0;

ISR(PCINT2_vect) {

  uint8_t current = PINK;
  uint8_t changed = current ^ lastPINK;

  // ----- A10 (PK2) -----
  if (changed & (1 << 2)) {
    if (current & (1 << 2)) {
      // A10 is now HIGH (rising edge)
#if CFG_RAW_IGT_LOG
      unsigned long rawNow = microSeconds();
      rawPrevRiseTime = rawRiseTime;
      rawRiseTime = rawNow;
#endif
      onIGTRising();
    } else {
      // A10 is now LOW (falling edge)
#if CFG_RAW_IGT_LOG
      unsigned long fallNow = microSeconds();
      rawFallTime = fallNow;
      if (rawRiseTime != 0) {
        rawDwellUs = fallNow - rawRiseTime;
        // Paired same-cycle RPM: rawRiseTime/rawPrevRiseTime are exactly
        // the two rising edges bounding THIS dwell (this cycle's rise and
        // the one before it), captured here rather than left for the print
        // block to snapshot independently 500ms later - that gap is enough
        // for several pulses to pass at idle, so the print could otherwise
        // pair this RawDwell with a stale/mismatched RPM from a different
        // cycle. rawRpmForDwell is the trustworthy, correctly-paired value.
        if (rawPrevRiseTime != 0) {
          unsigned long pairedInterval = rawRiseTime - rawPrevRiseTime;
          if (pairedInterval > 0) rawRpmForDwell = 30000000UL / pairedInterval;
        }
      }
#endif
      if (syncState != SYNCED) {
        // launch fake IGF because firing hasn't begun
        startTimer3_us(500);
      }
    }
  }

  lastPINK = current;
}

#define PIN53_BIT (1 << 0)  // PB0

ISR(PCINT0_vect) {
  static uint8_t lastPINB = 0;
  uint8_t current = PINB;

  uint8_t changed = current ^ lastPINB;
  lastPINB = current;

  // Check if Pin 53 state has changed
  if (changed & PIN53_BIT) {
    if (current & PIN53_BIT) {
      // Pin 53 is now HIGH
      onCPSChange();
    } else {
      // Pin 53 is now LOW
      onCPSChange();
    }
  }
}


void onCPSChange() {
  unsigned long now = microSeconds();

  // Debounce: ignore very close edges (noise)
  if (now - lastEdgeTime > 500) {  // 500 µs filter
    lastEdgeTime = now;
    edgeDetected = true;

    validateSync();
  }
}


char myBuffer[20];

volatile long fireTime = 0;

void stopTimer3() {
  // TCCR3B = 0;
  TCCR3B = (1 << WGM32);

  TIMSK3 &= ~(1 << OCIE3A);

  TIFR3 |= (1 << OCF3A);
  //TCCR3B &= ~0b111;  // remove prescaler -> stops timer immediately
}

void startTimer3_us(uint16_t duration_us) {
  // Force IGF low first (safety)
  PORTG &= ~(1 << PG5);

  // Stop timer
  // TCCR3B = 0;
  TCCR3B = (1 << WGM32);
  TIMSK3 &= ~(1 << OCIE3A);

  // Clear stale flag
  TIFR3 |= (1 << OCF3A);

  // Example: prescaler = 8 -> 0.5us per tick
  // For “X microseconds”, OCR3A = X * 2 - 1
  uint16_t ocr = (duration_us * 2) - 1;

  TCNT3 = 0;  // reset counter
  OCR3A = ocr;

  PORTG |= (1 << PG5);  // Pin 4 HIGH

  // Enable interrupt
  TIMSK3 |= (1 << OCIE3A);

  //TCCR3B &= ~0b111;       // clear prescaler bits

  TCCR3B |= (1 << CS31);  // prescaler = 8 (no freezing!)

  lastIGF = microSeconds();
}

ISR(TIMER3_COMPA_vect) {
  stopTimer3();  // important: turn it off immediately

  PORTG &= ~(1 << PG5);  // Pin 4 LOW
}

// Schedules the dwell-recovery delay: dedicated to Timer4 (separate from
// Timer1's dwell duration and Timer3's IGF pulse) so this scheduling can't
// be entangled with either of those. Same 0.5us/tick pattern as Timer3.
void startTimer4_us(uint16_t duration_us) {
  TCCR4B = (1 << WGM42);  // CTC, no clock source yet
  TIMSK4 &= ~(1 << OCIE4A);
  TIFR4 |= (1 << OCF4A);  // clear stale flag

  uint16_t ocr = (duration_us * 2) - 1;  // prescaler 8 -> 0.5us/tick
  TCNT4 = 0;
  OCR4A = ocr;

  TIMSK4 |= (1 << OCIE4A);
  TCCR4B |= (1 << CS41);  // prescaler 8, start
}

ISR(TIMER4_COMPA_vect) {
  TCCR4B = (1 << WGM42);  // stop the clock, keep CTC mode
  TIMSK4 &= ~(1 << OCIE4A);
  TIFR4 |= (1 << OCF4A);

  if (!dwellStartPending) return;
  dwellStartPending = false;

  beginDwell(pendingCoilPin);
}

ISR(TIMER2_OVF_vect) {
  timer2_overflow_count++;
}

ISR(TIMER1_COMPA_vect) {

  TCCR1B &= ~((1 << CS12) | (1 << CS11) | (1 << CS10));

  // Disable compare interrupt
  TIMSK1 &= ~(1 << OCIE1A);

  // Clear compare flag
  TIFR1 |= (1 << OCF1A);

  if (!g_coil_trigger_active) {
    return;
  }

#if CFG_RAW_IGT_LOG
  ourSparkTime = microSeconds();
#endif

  if (nextCoilToFire == COIL_4_PIN) {
    PORTC &= ~(1 << PC3);         // Pin 34 LOW
    nextCoilToFire = COIL_2_PIN;  // Next is cylinder 2
  } else if (nextCoilToFire == COIL_3_PIN) {
    PORTC &= ~(1 << PC5);         // Pin 32 LOW
    nextCoilToFire = COIL_4_PIN;  // Next is cylinder 4
  } else if (nextCoilToFire == COIL_2_PIN) {
    PORTD &= ~(1 << PD7);         // Pin 38 LOW
    nextCoilToFire = COIL_1_PIN;  // Next is cylinder 1
  } else if (nextCoilToFire == COIL_1_PIN) {
    PORTC &= ~(1 << PC7);         // Pin 30 LOW
    nextCoilToFire = COIL_3_PIN;  // Next is cylinder 3
  }

  g_coil_trigger_active = false;  // Mark trigger as inactive

  startTimer3_us(500);
}

String getResetCause() {
  uint8_t mcusr_val = MCUSR;  // Read MCUSR as early as possible
  MCUSR = 0;                  // Clear MCUSR for the next reset detection

  if (mcusr_val & (1 << WDRF)) {
    return "Watchdog Reset";
  }
  if (mcusr_val & (1 << BORF)) {
    return "Brown-out Reset";
  }
  if (mcusr_val & (1 << EXTRF)) {
    return "External Reset";
  }
  if (mcusr_val & (1 << PORF)) {
    return "Power-on Reset";
  }
  return "Unknown Reset";  // Should ideally not happen if flags are caught
}

void setupTimer3() {

  TCCR3A = 0;
  TCCR3B = 0;
  TCNT3 = 0;

  // CTC mode
  TCCR3B |= (1 << WGM32);

  // DO NOT enable interrupt here
  TIMSK3 &= ~(1 << OCIE3A);

  // Clear stale flag
  TIFR3 |= (1 << OCF3A);
}

void setupTimer4() {

  TCCR4A = 0;
  TCCR4B = 0;
  TCNT4 = 0;

  // CTC mode
  TCCR4B |= (1 << WGM42);

  // DO NOT enable interrupt here - startTimer4_us() does that per-use
  TIMSK4 &= ~(1 << OCIE4A);

  // Clear stale flag
  TIFR4 |= (1 << OCF4A);
}

int startup = 0;

void setup(void) {
  //wdt_disable();

  pinMode(7, OUTPUT);

  pinMode(SYNC_STATE_IND, OUTPUT);

  // --- A10 (PK2) = IGT input ---
  DDRK &= ~(1 << 2);          // input
  PCMSK2 |= (1 << PCINT18);   // enable PCINT for A10
  PCICR |= (1 << PCIE2);      // enable PCINT for PORTK

  // --- Pin 53 (PB0) = SYNC input ---
  PCICR |= (1 << PCIE0);      // enable PCINT for PORTB
  PCMSK0 |= (1 << PCINT0);    // enable PCINT for pin 53

  String resetCauseString = getResetCause();  // Get the String object
  const char *resetCauseChar = resetCauseString.c_str();

  simpletx("Last Reset Cause: ");
  simpletx(resetCauseChar);
  simpletx("\n\n\n");

  pinMode(COIL_4_PIN, OUTPUT);
  digitalWrite(COIL_4_PIN, LOW);

  pinMode(COIL_1_PIN, OUTPUT);
  digitalWrite(COIL_1_PIN, LOW);

  pinMode(COIL_2_PIN, OUTPUT);
  digitalWrite(COIL_2_PIN, LOW);

  pinMode(COIL_3_PIN, OUTPUT);
  digitalWrite(COIL_3_PIN, LOW);

  pinMode(IGF_PIN, OUTPUT);

  pinMode(INDICATOR, OUTPUT);
  digitalWrite(INDICATOR, LOW);

  digitalWrite(IGF_PIN, LOW);

  init2();

  // Software interrupt for dwell time
  // --- Configure Timer1 for Compare Match A interrupt ---
  // 1. Stop Timer1 (clear prescaler bits)
  TCCR1A = 0;  // Clear CS32, CS31, CS30 bits

  // // 2. Set Timer1 to CTC (Clear Timer on Compare Match) mode
  TCCR1B = (1 << WGM12) | (1 << CS11);

  // // 3. Set the OCR1A value for 300us (600 ticks for 0.5us/tick)
  OCR1A = 4499;  // (599 + 1) * 0.5us = 600 * 0.5us = 300 us 999==500us, 1499==750us, 1ms=1999, 1.25ms = 2499, 2.0ms = 3999, 2.5ms = 4999

  // // 4. Enable Timer1 Compare Match A Interrupt
  TIMSK1 |= (1 << OCIE1A);  // Enable interrupt for Timer1 Compare Match A

  setupTimer3();
  setupTimer4();

  while(startup < 15){
      digitalWrite(7, HIGH);
      delay2(100);
      digitalWrite(7, LOW);
      delay2(100);
      startup++;
  }

  //wdt_enable(WDTO_250MS);

} /* void setup (void) */

volatile bool syncIsLit = false;

volatile unsigned long lastBatCheck = 0;

volatile unsigned long lastHeartBeat = 0;

#define CFG_SERIAL_TX 1

void loop(void) {

  if (elapsedMicroseconds(lastHeartBeat) > 500000) {

    syncIsLit = !syncIsLit;

    if (syncState == SYNCED && syncIsLit) {
      digitalWrite(SYNC_STATE_IND, HIGH);
    } else {
      digitalWrite(SYNC_STATE_IND, LOW);
    }

    if (syncIsLit) {
      digitalWrite(7, HIGH);
    } else {
      digitalWrite(7, LOW);
    }

#if (CFG_SERIAL_TX == 1)

#if CFG_RAW_IGT_LOG
    // Snapshot ISR-written values atomically (they're touched from
    // ISR(PCINT2_vect) / ISR(TIMER1_COMPA_vect), so a plain read here could tear).
    cli();
    unsigned long dwellSample = rawDwellUs;
    unsigned long rpm = rawRpmForDwell;  // paired to dwellSample - see ISR comment
    unsigned long fallSample = rawFallTime;
    unsigned long sparkSample = ourSparkTime;
    sei();

    // How far our derived spark lands from the real stock IGT fall.
    // Positive = we fire BEFORE the stock fall (early); negative = we fire
    // AFTER it (late). Wraparound-safe: unsigned subtraction reinterpreted
    // as signed correctly recovers the true (small) difference either way.
    long sparkDeltaUs = (long)(fallSample - sparkSample);

    simpletx("RPM: ");
    simpletx(inttochar(rpm, myBuffer, sizeof(myBuffer)));
    simpletx(", VB: ");
    simpletx(format(vbatt_filtered * 1000.0f));
    simpletx(", RawDwell: ");
    simpletx(inttochar(dwellSample, myBuffer, sizeof(myBuffer)));
    simpletx(", CalcDwell: ");
    simpletx(inttochar(currentDwellUs, myBuffer, sizeof(myBuffer)));
    simpletx(", ADCraw: ");
    simpletx(inttochar(dbgRawADC, myBuffer, sizeof(myBuffer)));
    simpletx(", VBatArg: ");
    simpletx(format(dbgVbatArg * 1000.0f));
    simpletx(", SparkDeltaUs: ");
    simpletx(inttochar((int)sparkDeltaUs, myBuffer, sizeof(myBuffer)));
    simpletx(" (+early/-late)");
    simpletx("\n");

#else

    simpletx(" volRef: ");
    simpletx(format(vbatt_filtered * 1000.0f));
    simpletx(", ");

    simpletx("SYNC: ");
    simpletx(inttochar(synccount, myBuffer, sizeof(myBuffer)));
    simpletx(", ");

    simpletx("igtWhileUnsynced: ");
    simpletx(inttochar(igtWhileUnsynced, myBuffer, sizeof(myBuffer)));
    simpletx(", ");

    simpletx("Total: ");
    simpletx(inttochar(allgtcount, myBuffer, sizeof(myBuffer)));
    simpletx("  ");
    simpletx("Handled: ");
    simpletx(inttochar(gtcount, myBuffer, sizeof(myBuffer)));
    simpletx("  ");
    simpletx("Debounced: ");
    simpletx(inttochar(igtCountRejected, myBuffer, sizeof(myBuffer)));
    simpletx("  ");
    simpletx("DeadTime: ");
    simpletx(inttochar(igtCountDeadTime, myBuffer, sizeof(myBuffer)));
    simpletx("  ");
    simpletx("StillF: ");
    simpletx(inttochar(igtcountmiss, myBuffer, sizeof(myBuffer)));
    simpletx("  ");
    simpletx("Backstop: ");
    simpletx(inttochar(backstopMissCount, myBuffer, sizeof(myBuffer)));
    simpletx("\n");

#endif

#endif

    lastHeartBeat = microSeconds();
  }

  if (PORTG & (1 << PG5)) {
    if (elapsedMicroseconds(lastIGF) > 20000) {  // >2ms HIGH
      PORTG &= ~(1 << PG5);                      // force low
      stopTimer3();
    }
  }

  // Safety backstop: catches a coil left on too long, whether because the
  // scheduled delay (Timer4) or the dwell timeout (Timer1) never fired.
  // Should essentially never trigger in normal operation - if it does,
  // that's the signal something upstream (a missed edge, a stuck timer)
  // needs attention, not just a routine miss.
  if (g_coil_trigger_active) {
    if (elapsedMicroseconds(dwellCycleStartTime) > SAFETY_MAX_CYCLE_US) {
      cli();
      PORTC &= ~((1 << PC7) | (1 << PC5) | (1 << PC3));
      PORTD &= ~(1 << PD7);
      TCCR1B = 0;
      TCNT1 = 0;
      TCCR4B = (1 << WGM42);
      TIMSK4 &= ~(1 << OCIE4A);
      dwellStartPending = false;
      g_coil_trigger_active = false;
      backstopMissCount++;
      sei();
    }
  }

  if (elapsedMicroseconds(lastBatCheck) > 10000) {
    updateBatteryFiltered();

#if CFG_RAW_IGT_LOG
    dbgRawADC = analogRead(A3);
    dbgVbatArg = vbatt_filtered;
#endif

    cli();
    float dwell = lookupDwellUs(vbatt_filtered);  // microseconds
    currentDwellUs = dwell;
    sei();

    lastBatCheck = microSeconds();
  }

  if (syncState != WAITING_FOR_EDGE) {
    if ((elapsedMicroseconds(lastEdgeTime) > 500000) && (elapsedMicroseconds(last_igt_time) > 1000000)) {  // 0.5 sec && 1 sec
      cli();
      syncState = WAITING_FOR_EDGE;
      validEdgeCount = 0;
      igtcountmiss = 0;
      synccount = 0;
      igtCountRejected = 0;
      igtWhileUnsynced = 0;
      igtCountDeadTime = 0;
      g_coil_trigger_active = false;
      TCCR1B = 0;
      TCNT1 = 0;
      TCCR4B = (1 << WGM42);
      TIMSK4 &= ~(1 << OCIE4A);
      dwellStartPending = false;
      PORTC &= ~((1 << PC7) | (1 << PC5) | (1 << PC3));
      PORTD &= ~(1 << PD7);
      sei();
    }
  }

  if (syncState == WAITING_FOR_EDGE) {
    if (elapsedMicroseconds(lastEdgeTime) > 60000000) {
      simpletx("Entering sleep...\n");
      //wdt_disable(); 
      system_sleep();  //system PowerDown mode to save power
      //wdt_enable(WDTO_250MS); 
    }
  }
  
  //wdt_reset();
} /* loop (void) */


//--------------------------------------------------------
char *format(unsigned long num) {
  static char fBuff[7];  //used by format
  unsigned char dp = 3;
  unsigned char x = 6;

  while (num > 999999) {
    num /= 10;
    dp++;
    if (dp == 5) break; /* We'll lose the top numbers like an odometer */
  }
  if (dp == 5) {
    dp = 99;
  } /* We don't need a decimal point here. */

  /* Round off the non-printed value. */
  if ((num % 10) > 4) {
    num += 10;
  }

  num /= 10;


  while (x > 0) {
    x--;
    if (x == dp) {
      /* time to poke in the decimal point? */
      fBuff[x] = '.';
    } else {
      /* poke the ascii character for the digit. */
      fBuff[x] = '0' + (num % 10);
      num /= 10;
    }
  }

  if (fBuff[0] == '0') {  //if leftmost char is 0 then replace it with space: '099.56' => ' 99.56'
    fBuff[0] = ' ';
    if (fBuff[1] == '0') fBuff[1] = ' ';
  }

  fBuff[6] = 0;
  return fBuff;
}


char *inttochar(int number, char *buffer, size_t bufferSize) {
  // Use snprintf for safety to prevent buffer overflows
  snprintf(buffer, bufferSize, "%d", number);
  return buffer;  // Return the pointer to the buffer passed in
}

// Call regularly (e.g., every 5-10 ms)
void updateBatteryFiltered() {
  float v = batteryVoltage() / 1000.0f;
  // simple first-order IIR
  vbatt_filtered = vbatt_filtered + VBATT_ALPHA * (v - vbatt_filtered);
}

unsigned long lookupDwellUs(float vbat) {
  // Clamp input
  if (vbat <= dwell_v[0]) return DWELL_MAX_US;
  if (vbat >= dwell_v[TABLE_LEN - 1]) return DWELL_MIN_US;

  // find bracket
  uint8_t i = 0;
  while (i < TABLE_LEN - 1 && vbat > dwell_v[i + 1]) i++;

  // linear interpolate between i and i+1
  float v0 = dwell_v[i];
  float v1 = dwell_v[i + 1];
  unsigned long d0 = dwell_us[i];
  unsigned long d1 = dwell_us[i + 1];

  float t = (vbat - v0) / (v1 - v0);  // 0..1
  // d1 is usually SMALLER than d0 (dwell decreases as voltage rises).
  // Cast to float before subtracting - d1/d0 are unsigned long, and
  // (d1 - d0) as unsigned arithmetic underflows/wraps to a huge value
  // whenever d1 < d0, which was silently getting clamped to DWELL_MAX_US
  // on every mid-table lookup.
  float dwe = (float)d0 + t * ((float)d1 - (float)d0);
  unsigned long d = (unsigned long)(dwe + 0.5f);

  // clamp just in case
  if (d < DWELL_MIN_US) d = DWELL_MIN_US;
  if (d > DWELL_MAX_US) d = DWELL_MAX_US;
  return d;
}

unsigned long batteryVoltage(void) {
  float vout = 0.0;
  float vin = 0.0;
  float R1 = 27300.0;  // resistance of R1 - 21500
  float R2 = 10000.0;  // resistance of R2 - 9500
  int value = 0;

  value = analogRead(A3);

  vout = (value * 5.0) / 1024.0;
  vin = vout / (R2 / (R1 + R2));

  vin = vin * 1000 - 300 + 1000ul;
  return ((unsigned long)vin / 100) * 100;  //make last digit to be 0
}

void simpletx(char *string) {
  if (UCSR0B != (1 << TXEN0)) {  //do we need to init the uart?
    UBRR0H = (unsigned char)(myubbr >> 8);
    UBRR0L = (unsigned char)myubbr;
    UCSR0B = (1 << TXEN0);   //Enable transmitter
    UCSR0C = (3 << UCSZ00);  //N81
  }
  while (*string) {
    while (!(UCSR0A & (1 << UDRE0)))
      ;
    UDR0 = *string++;  //send the data
  }
}

unsigned long millis2(){
	return timer2_overflow_count * 64UL * 2 / (16000000UL / 128000UL);
}

void delay2(unsigned long ms){
	unsigned long start = millis2();
	while (millis2() - start < ms);
}

void init2() {
  // this needs to be called before setup() or some functions won't
  // work there
  sei();

  // timer 0 is used for millis2() and delay2()
  timer2_overflow_count = 0;
  // on the ATmega168, timer 0 is also used for fast hardware pwm
  // (using phase-correct PWM would mean that timer 0 overflowed half as often
  // resulting in different millis2() behavior on the ATmega8 and ATmega168)
  TCCR2A = 1 << WGM20 | 1 << WGM21;
  // set timer 2 prescale factor to 64
  TCCR2B = 1 << CS22;

  // enable timer 2 overflow interrupt
  TIMSK2 |= 1 << TOIE2;
  // disable timer 0 overflow interrupt
  TIMSK0 &= ~(1 << TOIE0);
}

void system_sleep(void) {

  set_sleep_mode(SLEEP_MODE_PWR_DOWN);

  cli();

  // Clear any pending pin change interrupts
  PCIFR |= (1 << PCIF1) | (1 << PCIF2);

  sleep_enable();
  ADCSRA &= ~(1 << ADEN);  // Optional power saving

  sei();
  sleep_cpu();  // <<< CPU sleeps here

  // ---- WOKE UP ----
  sleep_disable();
  ADCSRA |= (1 << ADEN);
}

