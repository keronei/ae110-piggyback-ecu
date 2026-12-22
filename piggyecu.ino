#include <avr/pgmspace.h>
#include <EEPROM.h>
#include <avr/wdt.h>

#include <avr/sleep.h>

// Serial speed. 38400 gives UBRR=25 = 38462 baud (0.16% error, clean). A raw-log
// line (~141 chars) takes ~37 ms on the wire. The logger/serial monitor must be
// set to 38400 to match (it was 9600 before this change).
#define SERIAL_BAUD 38400UL
#define myubbr (16000000UL / 16 / SERIAL_BAUD - 1)

// How often a log line is printed, independent of the LED heartbeat (500 ms per toggle).
#define LOG_INTERVAL_US 500000UL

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
// Trial: end the dwell (coil off = spark) on the stock IGT release edge, i.e. exactly where the
// stock ECU intended the spark, instead of when our predicted-dwell timer expires. Timer1 stays
// armed as a backstop at (dwell + EDGE_BACKSTOP_EXTRA_US), so a stuck/long IGT can't over-dwell
// the coil. Set ENABLE_EDGE_FIRE 0 for the old timer-only behaviour (spark at assert + predicted dwell).
// Actual coil-on time becomes (stock width - delay): up to EDGE_BACKSTOP_EXTRA_US above the table
// dwell when the stock pulse is longer than predicted. Set EXTRA to 0 to keep the strict ceiling
// (the spark is then early on those cycles, as before).
#define ENABLE_EDGE_FIRE 1
#define EDGE_BACKSTOP_EXTRA_US 1000UL  // Timer1 backstop = dwell (+ early start below) + this, ceiling below
#define EDGE_DWELL_CEIL_US 4500UL      // absolute ceiling for the backstop
// Start the dwell this much EARLIER than "predicted width - dwell" so a stock pulse that runs
// shorter than the table (seen at ~14 V) still gives a full charge; trimmed so that
// dwell + early start never exceeds EDGE_EARLY_MAX_DWELL_US. The release edge still ends the
// dwell, so this only lengthens the charge, never moves the spark.
#define EDGE_START_EARLY_US 500UL
#define EDGE_EARLY_MAX_DWELL_US 4000UL

// IGT input polarity on A10 (PK2).
//   0 = direct, non-inverted wiring: the pin goes HIGH while the stock IGT is active.
//   1 = inverted through the PC817 optocoupler with a 4.7k pull-up: idle HIGH, an active
//       stock IGT pulls the pin LOW, so the dwell-start logic runs on the pin's FALLING
//       edge and the spark logic on its RISING edge.
#define IGT_ACTIVE_LOW 0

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
  unsigned long d = currentMicroseconds - startMicroSeconds;  // correct across the 32-bit wrap
  // If "start" is slightly AHEAD of "current" (an ISR stamped it a moment after
  // the clock was read, or it was stamped against the pre-init2() clock), d
  // comes out ~4.29e9 and every timeout test fires. Treat a skew under 1 s as 0.
  if (d > 0xFFFFFFFFUL - 1000000UL) return 0;
  return d;
}

unsigned long elapsedMicroseconds(unsigned long startMicroSeconds) {
  return elapsedMicroseconds(startMicroSeconds, microSeconds());
}

char intBuffer[12];

// Written in the PCINT2 ISR, read by the log in loop(): volatile + unsigned so the
// counts don't tear and don't go negative past 32767 (reached in minutes at speed).
volatile unsigned int gtcount = 0;     // IGT edges accepted and acted on
volatile unsigned int allgtcount = 0;  // every IGT 'rising' (asserted) edge seen, before any filtering
volatile unsigned long lastBatCheck = 0;

volatile unsigned long lastLogTime = 0;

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
// 2026-10-24: floored at 3000us (13V = 3300) - the sourced 2.6ms at 14V left
// plugs not burning fuel completely; 4.0ms fixed dwell never did.
const uint8_t TABLE_LEN = 8;
const float dwell_v[TABLE_LEN] = { 9.0, 10.0, 11.0, 12.0, 13.0, 14.0, 15.0, 16.0 };
const unsigned long dwell_us[TABLE_LEN] = {
  4000UL, 4000UL, 4000UL, 3700UL, 3300UL, 3000UL, 3000UL, 3000UL
};

// --- Dwell recovery: delay-then-dwell scheduling ---
// Goal: coil-OFF (spark) should land at the same point the stock ECU's real
// IGT pulse would have ended, WITHOUT holding the coil energized for the
// stock system's full (much longer) pulse width. We delay the dwell START
// by (predicted real pulse width - our actual required dwell), then dwell
// for just currentDwellUs as before.
//
// 2026-12-13: the 2026-10-30 recalibration (built from the optocoupler-era logs, plus the
// ISR compute-time subtraction in onIGTRising()) is REVERTED now that the optocoupler is
// gone - this is the original table, calibrated on the direct IGT connection, which
// landed spark within ~+20 us of the stock fall.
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
  553, 648, 766, 888, 1051, 1296, 1496, 1702, 1899, 2090, 2298, 2502, 2687, 2896, 3103, 3271, 3497, 3696, 3901, 4124, 4355, 4482, 5129, 5357, 5506, 5730, 5942
};
const unsigned long predict_dwell_us[PREDICT_TABLE_LEN] = {
  8536, 8033, 7649, 7418, 6718, 5971, 5687, 5355, 5148, 4937, 4709, 4563, 4399, 4293, 4295, 4259, 4262, 4263, 4218, 4195, 4085, 4136, 3760, 3680, 3564, 3583, 3628
};

volatile unsigned long ctrlLastRiseTime = 0;  // control-path RPM tracking - separate from raw-log vars
volatile unsigned long currentRpm = 0;
volatile unsigned long prevRpm = 0;        // currentRpm from one cycle earlier, for lag compensation
volatile bool rpmHistoryValid = false;     // true once we have two real intervals to compare
#define RPM_LAG_COMPENSATION_DIVISOR 2     // project half the last cycle's RPM delta forward; tune later with real acceleration data

volatile int activeCoilPin = 0;        // coil actually energised by beginDwell(); fire/backstop switch THIS one off
volatile int pendingCoilPin = 0;       // coil queued to start dwell when Timer4's delay elapses
volatile bool dwellStartPending = false;

volatile unsigned long coilOnStamp = 0;  // when beginDwell() energised the coil
volatile bool coilOn = false;
volatile unsigned long dwellCycleStartTime = 0;  // set at rising edge; used by the loop() safety backstop
volatile unsigned int backstopMissCount = 0;     // counts times the backstop had to force a coil off
#define SAFETY_MAX_COIL_ON_US 6000UL   // coil energised longer than this => forced off (max real dwell is 4000 us)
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

// Dead-time window after an accepted IGT edge: delay + dwell + 300 us. Stored as a
// LENGTH, not an absolute deadline, and tested with unsigned subtraction
// ((t - lastDwellRequestMicros) <= ignoreWindowUs) so it is correct across the
// 32-bit microSeconds() wrap every 71.58 min. The old "t <= deadline" test
// rejected every IGT after a wrap that fell between the deadline and the next edge.
volatile unsigned long ignoreWindowUs = 0;
#define IGT_MIN_DEBOUNCE_US 500   // tune: 150..500
#define IGT_STABLE_VERIFY_US 120  // (unused) verify signal still asserted after N us

// --- Raw IGT logging (test mode) ---
// Captures the REAL rise/fall of the stock IGT signal, completely separate
// from the control-path variables above (lastEdgeMicros, ignoreWindowUs,
// etc.) so this instrumentation can never influence firing behaviour.
volatile unsigned long rawRiseTime = 0;      // time of most recent rising edge
volatile unsigned long rawPrevRiseTime = 0;  // time of the rising edge before that (for RPM)
volatile unsigned long rawDwellUs = 0;       // most recent real fall - rise (stock dwell)
volatile unsigned long rawRpmForDwell = 0;   // RPM computed from the SAME two edges that bound rawDwellUs - trustworthy pairing, unlike a print-time snapshot
volatile unsigned long rawFallTime = 0;      // absolute time of the most recent real IGT falling edge

volatile unsigned long lastHeartBeat = 0;

// How far our derived spark (coil-off) lands from the real stock IGT fall
// - i.e. how close the dwell-recovery scheme is actually landing spark to
// where the stock ECU intended it. Written from ISR(TIMER1_COMPA_vect).
volatile unsigned int lastActualDwellUs = 0;  // measured coil-on time of the most recent spark (us)
volatile unsigned long ourSparkTime = 0;  // absolute time our dwell ended (coil off / spark)

// ---- Fast event recorder ----------------------------------------------------
// Keeps the last REC_LEN IGT/spark events in RAM (written from the ISRs, ~3 us each)
// and dumps them over serial when RPM collapses (or sync/firing faults occur), so a
// stall can be seen event by event instead of one sample per log interval.
//   R = IGT asserted ("rising"): code 0 handled, 1 unsynced, 2 debounced, 3 dead-time,
//       4 miss (coil still active -> forced resync); dly = delay applied
//   F = IGT released ("falling", the stock spark instant)
//   S = our spark (coil off): code = coil number 1..4; dly = dwell used
// Dump: one 'Key: value' line per ignition cycle (C = cycle number vs trigger, T = assert time vs
// trigger in ms, Width = stock IGT pulse, Dly/Dwell = what we applied, SparkAfterRise = assert->our
// spark, SparkDelta = stock fall - our spark (+early/-late), Coil 1..4), then SUM and 'REC: end'.
// Set REC_ENABLE 0 to compile the whole thing out.
#define REC_ENABLE 1
#define REC_LEN 64                   // must be a power of two (<= 128)
#define REC_POST_EVENTS 12           // events still recorded after the trigger before the dump
#define REC_POST_TIMEOUT_US 400000UL // ...or this long, whichever comes first (a dead engine records none)
#define REC_SAMPLE_US 50000UL        // RPM sampling period for the drop detector
#define REC_HIST 6                   // samples in the drop window (6 x 50 ms = 300 ms)
#define REC_MIN_RPM 600              // only trigger if RPM was at least this inside the window
#define REC_DROP_PCT 35              // trigger when RPM falls this % below the window maximum
#define REC_REARM_US 5000000UL       // quiet time after a dump
#define REC_ARM_DELAY_US 3000000UL   // no triggers for this long after boot
#define REC_TRIG_ON_FAULT 1          // also trigger on a new Tmo / Miss / Back count

#if REC_ENABLE
struct EvRec {
  uint32_t t;
  uint16_t rpm;
  uint16_t dly;
  uint8_t kind;
  uint8_t code;
};
EvRec evRing[REC_LEN];
volatile uint8_t evHead = 0;      // next slot to write
volatile uint16_t evSeq = 0;      // total events recorded (wraps; only differences are used)
volatile bool evFrozen = false;   // set while a dump is reading the ring
unsigned long recHoldoffStart = 0, recHoldoffUs = 0;  // trigger holdoff (boot / after a dump); set in setup()

// Called from ISRs only (interrupts are already off there, so no locking needed).
static inline void recEvent(uint32_t t, uint8_t kind, uint8_t code, uint16_t rpm, uint16_t dly) {
  if (evFrozen) return;
  uint8_t h = evHead;
  EvRec &e = evRing[h];
  e.t = t;
  e.kind = kind;
  e.code = code;
  e.rpm = rpm;
  e.dly = dly;
  evHead = (uint8_t)((h + 1) & (REC_LEN - 1));
  evSeq++;
}
#endif

// Diagnostics for the pre-reset investigation (logged, never used for control):
volatile unsigned long lastAppliedDelayUs = 0;  // delay actually applied to the most recent accepted rising edge
volatile unsigned int syncTimeoutCount = 0;     // times loop() dropped sync after edges stopped arriving. Not zeroed
                                                // on sync loss, unlike the counters that get reset in that block
                                              


// Firing order successor: 1-3-4-2.
int nextInFiringOrder(int coilPin) {
  if (coilPin == COIL_4_PIN) return COIL_2_PIN;
  if (coilPin == COIL_3_PIN) return COIL_4_PIN;
  if (coilPin == COIL_2_PIN) return COIL_1_PIN;
  if (coilPin == COIL_1_PIN) return COIL_3_PIN;
  return nextCoilToFire;  // unknown pin: leave the queue alone
}

// Drives the given coil pin low (any other value is ignored).
static inline void coilPinLow(int coilPin) {
  if (coilPin == COIL_1_PIN) PORTC &= ~(1 << PC7);       // Pin 30
  else if (coilPin == COIL_3_PIN) PORTC &= ~(1 << PC5);  // Pin 32
  else if (coilPin == COIL_4_PIN) PORTC &= ~(1 << PC3);  // Pin 34
  else if (coilPin == COIL_2_PIN) PORTD &= ~(1 << PD7);  // Pin 38
}

// True if the given coil pin is currently driven high.
static inline bool coilPinIsHigh(int coilPin) {
  if (coilPin == COIL_1_PIN) return PORTC & (1 << PC7);
  if (coilPin == COIL_3_PIN) return PORTC & (1 << PC5);
  if (coilPin == COIL_4_PIN) return PORTC & (1 << PC3);
  if (coilPin == COIL_2_PIN) return PORTD & (1 << PD7);
  return false;
}

// Ends the active dwell: coil off (= spark), advance the firing order, return the fake IGF.
// Called from ISR(TIMER1_COMPA_vect) (timer / backstop) and from the IGT release edge in
// ISR(PCINT2_vect). Interrupt context only; the caller has already stopped Timer1 and cleared coilOn.
// It switches off the coil that beginDwell() actually energised (activeCoilPin), not whatever
// nextCoilToFire says now, so the queue can never make us drop the wrong pin and leave a coil on.
void fireActiveCoil(void) {
  unsigned long nowFire = microSeconds();
#if CFG_RAW_IGT_LOG
  ourSparkTime = nowFire;
#endif
  {
    unsigned long on = nowFire - coilOnStamp;
    lastActualDwellUs = (unsigned int)(on > 65535UL ? 65535UL : on);
  }

  int fired = activeCoilPin;
  if (fired == 0) {
    // Nothing recorded as energised: be safe and drop every coil.
    PORTC &= ~((1 << PC7) | (1 << PC5) | (1 << PC3));
    PORTD &= ~(1 << PD7);
  } else {
    coilPinLow(fired);
    nextCoilToFire = nextInFiringOrder(fired);
  }
  activeCoilPin = 0;

  g_coil_trigger_active = false;  // Mark trigger as inactive

  startTimer3_us(500);

#if REC_ENABLE
  {
    uint8_t firedCoil = (fired == COIL_1_PIN) ? 1 : (fired == COIL_3_PIN) ? 3 : (fired == COIL_4_PIN) ? 4 : (fired == COIL_2_PIN) ? 2 : 0;
    unsigned long on = microSeconds() - coilOnStamp;  // measured coil-on time (the dwell actually delivered)
    recEvent(microSeconds(), 'S', firedCoil, (uint16_t)currentRpm, (uint16_t)(on > 65535UL ? 65535UL : on));
  }
#endif
}

// Turns the given coil on and starts Timer1 for the actual charge duration.
// Called either immediately from onIGTRising() (delay == 0) or from
// ISR(TIMER4_COMPA_vect) once the scheduled delay has elapsed.
bool igtPinAsserted(void);  // defined further down, after the PCINT2 setup

// How much earlier than "predicted width - dwell" the dwell is started (see EDGE_START_EARLY_US).
static inline unsigned long edgeEarlyStartUs(void) {
  unsigned long d = currentDwellUs;
  if (d >= EDGE_EARLY_MAX_DWELL_US) return 0;
  unsigned long room = EDGE_EARLY_MAX_DWELL_US - d;
  return (room < EDGE_START_EARLY_US) ? room : EDGE_START_EARLY_US;
}

void beginDwell(int coilPin) {
  activeCoilPin = coilPin;  // remembered so the spark/backstop switch off exactly this coil
  if (coilPin == COIL_1_PIN) {
    PORTC |= (1 << PC7);  // Pin 30 HIGH
  } else if (coilPin == COIL_3_PIN) {
    PORTC |= (1 << PC5);  // Pin 32 HIGH
  } else if (coilPin == COIL_4_PIN) {
    PORTC |= (1 << PC3);  // Pin 34 HIGH
  } else if (coilPin == COIL_2_PIN) {
    PORTD |= (1 << PD7);  // Pin 38 HIGH
  }

#if ENABLE_EDGE_FIRE
  // Backstop; normally the IGT release ends the dwell first. If the stock pulse has already ended
  // (late delayed start), no release edge is coming, so use the plain dwell.
  bool igtStillAsserted = igtPinAsserted();
  unsigned long backstopUs = currentDwellUs;
  if (igtStillAsserted) {
    backstopUs += edgeEarlyStartUs() + EDGE_BACKSTOP_EXTRA_US;
    if (backstopUs > EDGE_DWELL_CEIL_US) backstopUs = EDGE_DWELL_CEIL_US;
    if (backstopUs < currentDwellUs) backstopUs = currentDwellUs;
  }
  uint16_t ocr = (backstopUs * 2) - 1;
#else
  uint16_t ocr = (currentDwellUs * 2) - 1;
#endif

  TCCR1B = 0;
  TCNT1 = 0;  // Reset Timer1 count
  TIFR1 = (1 << OCF1A);
  OCR1A = ocr;

  TIMSK1 |= (1 << OCIE1A);
  TCCR1B = (1 << WGM12) | (1 << CS11);  // Start Timer1 with prescaler 8

  coilOnStamp = microSeconds();  // after Timer1 is running, so it can't skew the dwell
  coilOn = true;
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

  if ((t - lastDwellRequestMicros) <= ignoreWindowUs) {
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
#if ENABLE_EDGE_FIRE
    unsigned long target = currentDwellUs + edgeEarlyStartUs();  // charge a bit longer than the table dwell; the IGT release still sets the spark
    unsigned long delay = (predicted > target) ? (predicted - target) : 0;
#else
    unsigned long delay = (predicted > currentDwellUs) ? (predicted - currentDwellUs) : 0;
#endif

#if !ENABLE_DWELL_DELAY
    delay = 0;  // data-collection build: always fire immediately
#endif
    lastAppliedDelayUs = delay;

    g_coil_trigger_active = true;

    if (delay == 0) {
      beginDwell(nextCoilToFire);
    } else {
      pendingCoilPin = nextCoilToFire;
      dwellStartPending = true;
      startTimer4_us((uint16_t)delay);
    }

    // Covers the full delay + dwell window, not just the dwell itself.
    ignoreWindowUs = delay + currentDwellUs + 300;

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

// True while the stock IGT is asserted on A10 (honours IGT_ACTIVE_LOW).
bool igtPinAsserted(void) {
#if IGT_ACTIVE_LOW
  return !(PINK & (1 << 2));
#else
  return (PINK & (1 << 2));
#endif
}

ISR(PCINT2_vect) {

  uint8_t current = PINK;
  uint8_t changed = current ^ lastPINK;

  // ----- A10 (PK2) -----
  if (changed & (1 << 2)) {
#if IGT_ACTIVE_LOW
    bool igtAsserted = !(current & (1 << 2));
#else
    bool igtAsserted = (current & (1 << 2));
#endif
#if REC_ENABLE
    uint32_t evT = microSeconds();
#endif
    if (igtAsserted) {
      // IGT just became active (start of stock dwell; "rising" in logical terms)
#if REC_ENABLE
      unsigned int rc0 = igtWhileUnsynced, rc1 = igtCountRejected, rc2 = igtCountDeadTime, rc3 = gtcount;
      int rc4 = igtcountmiss;
#endif
#if CFG_RAW_IGT_LOG
      unsigned long rawNow = microSeconds();
      rawPrevRiseTime = rawRiseTime;
      rawRiseTime = rawNow;
#endif
      onIGTRising();
#if REC_ENABLE
      {
        uint8_t code = 9;  // 9 = none of the counters moved (shouldn't happen)
        if (gtcount != rc3) code = 0;
        else if (igtcountmiss != rc4) code = 4;
        else if (igtWhileUnsynced != rc0) code = 1;
        else if (igtCountRejected != rc1) code = 2;
        else if (igtCountDeadTime != rc2) code = 3;
        recEvent(evT, 'R', code, (uint16_t)currentRpm, code == 0 ? (uint16_t)lastAppliedDelayUs : 0);
      }
#endif
    } else {
      // IGT just became inactive (stock spark instant; "falling" in logical terms)
#if ENABLE_EDGE_FIRE
      // Fire now if our dwell is in progress. If it hasn't started yet (delay still pending) or the
      // Timer1 backstop already fired, there is nothing to end here and the old path applies.
      if (syncState == SYNCED && g_coil_trigger_active && coilOn && coilPinIsHigh(activeCoilPin)) {
        TCCR1B &= ~((1 << CS12) | (1 << CS11) | (1 << CS10));
        TIMSK1 &= ~(1 << OCIE1A);
        TIFR1 = (1 << OCF1A);
        coilOn = false;
        fireActiveCoil();
      }
#endif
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
#if REC_ENABLE
      recEvent(evT, 'F', 0, (uint16_t)currentRpm, 0);
#endif
    }
  }

  lastPINK = current;
}

#define PIN53_BIT (1 << 0)  // PB0

static uint8_t lastPINB = 0;  // seeded in setup() before the interrupt is armed

ISR(PCINT0_vect) {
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

  coilOn = false;

  if (!g_coil_trigger_active) {
    return;
  }

  fireActiveCoil();
}

// ---- Reset-cause capture ---------------------------------------------
// Optiboot clears MCUSR before starting the sketch, but leaves the original
// reset flags in GPIOR0 (raw MCUSR copy: PORF=b0 EXTRF=b1 BORF=b2 WDRF=b3
// JTRF=b4). Grab both registers in .init3 - before main() and the Arduino
// core init - into .noinit variables (not zeroed by the C runtime), then
// clear MCUSR and kill any running watchdog right away.
uint8_t g_gpior0AtBoot __attribute__((section(".noinit")));
uint8_t g_mcusrAtBoot __attribute__((section(".noinit")));

// Warm-reset detection: .noinit RAM survives a reset but is random after a
// real power-up. A valid magic therefore means "this boot is a reset".
#define BOOT_MAGIC 0xB007CAFEUL
uint32_t g_bootMagic __attribute__((section(".noinit")));
uint8_t g_warmReset __attribute__((section(".noinit")));

void captureResetCause(void) __attribute__((naked, used, section(".init3")));
void captureResetCause(void) {
  g_gpior0AtBoot = GPIOR0;
  g_mcusrAtBoot = MCUSR;
  GPIOR0 = 0;  // so a stale value can't be reported after the next reset
  g_warmReset = (g_bootMagic == BOOT_MAGIC);
  g_bootMagic = BOOT_MAGIC;
  MCUSR = 0;
  wdt_disable();
}

String getResetCause() {
  uint8_t flags = g_gpior0AtBoot ? g_gpior0AtBoot : g_mcusrAtBoot;
  String cause = "";

  if (flags & (1 << PORF))  cause += "Power-on ";
  if (flags & (1 << EXTRF)) cause += "External ";
  if (flags & (1 << BORF))  cause += "Brown-out ";
  if (flags & (1 << WDRF))  cause += "Watchdog ";
  if (flags & (1 << JTRF))  cause += "JTAG ";
  if (cause.length() == 0)  cause = "Unknown ";

  cause += "(GPIOR0=0x";
  cause += String(g_gpior0AtBoot, HEX);
  cause += ", MCUSR=0x";
  cause += String(g_mcusrAtBoot, HEX);
  cause += ")";
  return cause;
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

// --- Reset buzzer (active buzzer on pin 52 = PB1, via 100R) ---
// setup() only arms it (one port write + two stores); loop() does the timing,
// so the startup path is not delayed. 5 beeps = 10 on/off steps.
#define BUZZER_BIT (1 << PB1)
#define BUZZER_BEEPS 5
#define BUZZER_STEP_US 200000UL  // 200 ms on, 200 ms off
uint8_t buzzerStepsLeft = 0;
unsigned long buzzerLastStep = 0;

void setup(void) {
  // MCUSR/WDT already handled in captureResetCause() (.init3)

  // Fresh re-sync after any reset (some values survive a non-full restart)
  cli();
  syncState = WAITING_FOR_EDGE;
  validEdgeCount = 0;
  g_coil_trigger_active = false;
  dwellStartPending = false;
  TCCR1B = 0;  // stop dwell timer until configured below
  TCCR4B = 0;  // stop delay timer
  sei();

  pinMode(7, OUTPUT);

  pinMode(SYNC_STATE_IND, OUTPUT);

  DDRB |= BUZZER_BIT;  // pin 52 output, low
  PORTB &= ~BUZZER_BIT;

  // --- A10 (PK2) = IGT input ---
  DDRK &= ~(1 << 2);          // input (external 4.7k pull-up, PC817 pulls it low)
  // (pin-change interrupts for IGT and SYNC are enabled at the END of setup(),
  //  once the clock and timers exist - see below)

  String resetCauseString = getResetCause();  // Get the String object
  const char *resetCauseChar = resetCauseString.c_str();

  simpletx("Reset cause: ");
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

  // Start-up fix: every timestamp the loop() timeouts compare against is stamped
  // NOW, against the running clock. Before this, a SYNC edge during setup() was
  // stamped with the pre-init2() clock, which could be "ahead" of the real clock
  // a moment later and made the 60 s idle test fire on the first loop() pass
  // ("Entering sleep..." 7 ms after a reset).
  {
    unsigned long now = microSeconds();
    cli();
    lastEdgeTime = now;
    last_igt_time = now;
    ignoreWindowUs = 0;
    ctrlLastRiseTime = 0;
    lastHeartBeat = now;
    lastLogTime = now;
    lastBatCheck = now;
#if REC_ENABLE
    recHoldoffStart = now;
    recHoldoffUs = REC_ARM_DELAY_US;
#endif
    sei();
  }

  // Only now arm the input interrupts. Seed the "previous pin state" copies from
  // the real levels and drop any edge flagged while we were still booting.
  lastPINK = PINK;
  lastPINB = PINB;
  PCIFR = (1 << PCIF0) | (1 << PCIF2);
  PCMSK2 |= (1 << PCINT18);  // A10 = IGT
  PCICR |= (1 << PCIE2);
  PCMSK0 |= (1 << PCINT0);   // pin 53 = SYNC
  PCICR |= (1 << PCIE0);

  if (g_warmReset) {
    PORTB |= BUZZER_BIT;                      // first beep starts now
    buzzerStepsLeft = BUZZER_BEEPS * 2 - 1;   // remaining toggles: off,on,...,off
    buzzerLastStep = microSeconds();
  }

  wdt_enable(WDTO_250MS);

} /* void setup (void) */

volatile bool syncIsLit = false;

#define CFG_SERIAL_TX 1

// 32-bit stamps written from ISRs: read them with interrupts off so the loop
// can never see a half-updated value (a torn read can be off by ~65 ms and
// would make the elapsed-time tests below misfire).
static inline unsigned long readStamp(volatile unsigned long &v) {
  uint8_t s = SREG;
  cli();
  unsigned long x = v;
  SREG = s;
  return x;
}

#if REC_ENABLE
// ---- recorder service (runs from loop(); never blocks) ----
#define REC_ARMED 0
#define REC_POST 1
#define REC_DUMP 2
#define REC_LINE_MAX 170
uint8_t recState = REC_ARMED;
uint16_t recHist[REC_HIST];
uint8_t recHistN = 0, recHistPos = 0;
unsigned long recLastSample = 0;
unsigned long recTrigTime = 0;
uint16_t recTrigSeq = 0;
char recReason = '?';
uint16_t recTrigMax = 0, recTrigCur = 0;
uint8_t recDumpPos = 0, recDumpLeft = 0, recDumpN = 0;
bool recSeenInit = false;
unsigned int recSeenTmo = 0, recSeenBack = 0;
int recSeenMiss = 0;
// dump streaming state
uint8_t recStage = 0;                // 0 header, 1 cycle lines, 2 summary, 3 end
char recLine[REC_LINE_MAX];          // line waiting for TX space
uint8_t recLineLen = 0;              // 0 = nothing pending
int16_t recBefore = 0, recOrd = 0;   // pairable R events before the trigger / seen so far
uint8_t recAttF = 255, recAttS = 255;  // ring offsets already attached to the last cycle
uint16_t recCntOk = 0, recCntUns = 0, recCntDeb = 0, recCntDead = 0, recCntMiss = 0, recOrphans = 0;
uint32_t recPrevR = 0, recMinPer = 0xFFFFFFFFUL, recMaxPer = 0;
bool recHavePrevR = false;
uint32_t recMaxAbsDelta = 0;

// RPM as the control path sees it, but decaying once accepted edges stop arriving
// (currentRpm alone freezes at its last value when the engine dies).
uint16_t recEffectiveRpm(unsigned long now) {
  unsigned long r = readStamp(currentRpm);
  unsigned long el = elapsedMicroseconds(readStamp(lastEdgeMicros), now);
  if (el > 0) {
    unsigned long rr = 30000000UL / el;
    if (rr < r) r = rr;
  }
  return (r > 65535UL) ? 65535 : (uint16_t)r;
}

void recTrigger(char reason, uint16_t mx, uint16_t cur, unsigned long now) {
  uint8_t s = SREG;
  cli();
  recTrigSeq = evSeq;
  SREG = s;
  recReason = reason;
  recTrigMax = mx;
  recTrigCur = cur;
  recTrigTime = now;
  recState = REC_POST;
}

static inline bool recIsPairable(uint8_t code) {
  return code == 0 || code == 1 || code == 9;
}

static const char *recResultName(uint8_t code) {
  switch (code) {
    case 0: return "OK";
    case 1: return "UNSYNCED";
    case 2: return "DEBOUNCED";
    case 3: return "DEAD";
    case 4: return "MISS";
    default: return "NONE";
  }
}

// signed time relative to the trigger, in ms with one decimal ("-612.4")
static void recFmtT(char *out, uint8_t n, uint32_t t) {
  long d = (long)(t - (uint32_t)recTrigTime);
  char sg = '+';
  if (d < 0) { sg = '-'; d = -d; }
  long tenth = d / 100;
  if (sg == '+') snprintf(out, n, "%ld.%ld", tenth / 10, tenth % 10);
  else snprintf(out, n, "-%ld.%ld", tenth / 10, tenth % 10);
}

// Build the next cycle / reject line from the frozen ring into recLine. Consumes one R event
// (plus any F/S events that are not part of a cycle). Returns false when the ring is exhausted.
bool recBuildLine(void) {
  while (recDumpLeft) {
    EvRec &e = evRing[recDumpPos];
    uint8_t off = (uint8_t)(recDumpN - recDumpLeft);  // offset from dump start
    recDumpPos = (uint8_t)((recDumpPos + 1) & (REC_LEN - 1));
    recDumpLeft--;
    if (e.kind == 'F') continue;
    if (e.kind == 'S') {
      if (off != recAttS) recOrphans++;
      continue;
    }
    if (e.kind != 'R') continue;

    bool pair = recIsPairable(e.code);
    int16_t cyc = 0;
    if (pair) {
      cyc = (int16_t)(recOrd - recBefore);
      recOrd++;
    }
    // look ahead for the matching F and S
    bool hasF = false, hasS = false;
    uint32_t fT = 0, sT = 0;
    uint8_t sDwell = 0, sCoil = 0;
    uint16_t dwell = 0;
    uint8_t p = recDumpPos;
    recAttF = recAttS = 255;
    for (uint8_t k = 1; k <= recDumpLeft; k++) {
      EvRec &n = evRing[p];
      uint8_t noff = (uint8_t)(off + k);
      p = (uint8_t)((p + 1) & (REC_LEN - 1));
      if (n.kind == 'R' && (pair ? recIsPairable(n.code) : true)) break;
      if (n.kind == 'F' && !hasF) { hasF = true; fT = n.t; recAttF = noff; }
      else if (n.kind == 'S' && pair && !hasS) { hasS = true; sT = n.t; sCoil = n.code; dwell = n.dly; recAttS = noff; }
    }
    (void)sDwell;

    if (pair) {
      if (recHavePrevR) {
        uint32_t per = e.t - recPrevR;
        if (per < recMinPer) recMinPer = per;
        if (per > recMaxPer) recMaxPer = per;
      }
      recPrevR = e.t;
      recHavePrevR = true;
    }
    switch (e.code) {
      case 0: recCntOk++; break;
      case 1: recCntUns++; break;
      case 2: recCntDeb++; break;
      case 3: recCntDead++; break;
      case 4: recCntMiss++; break;
      default: break;
    }

    char tb[14], cb[8], wb[10], db[10], hb[10], ab[10], sb[10], kb[4];
    recFmtT(tb, sizeof(tb), e.t);
    if (pair) snprintf(cb, sizeof(cb), "%d", (int)cyc); else strcpy(cb, "-");
    if (hasF) snprintf(wb, sizeof(wb), "%lu", (unsigned long)(fT - e.t)); else strcpy(wb, "-");
    if (e.code == 0) snprintf(db, sizeof(db), "%u", (unsigned)e.dly); else strcpy(db, "-");
    if (hasS) {
      snprintf(hb, sizeof(hb), "%u", (unsigned)dwell);
      snprintf(ab, sizeof(ab), "%lu", (unsigned long)(sT - e.t));
      snprintf(kb, sizeof(kb), "%u", (unsigned)sCoil);
    } else {
      strcpy(hb, "-"); strcpy(ab, "-"); strcpy(kb, "-");
    }
    if (hasS && hasF) {
      long dl = (long)(fT - sT);
      snprintf(sb, sizeof(sb), "%ld", dl);
      uint32_t ad = (uint32_t)(dl < 0 ? -dl : dl);
      if (ad > recMaxAbsDelta) recMaxAbsDelta = ad;
    } else strcpy(sb, "-");
    snprintf(recLine, sizeof(recLine),
             "C: %s, T: %sms, RPM: %u, Result: %s, Width: %s, Dly: %s, Dwell: %s, SparkAfterRise: %s, SparkDelta: %s, Coil: %s\n",
             cb, tb, (unsigned)e.rpm, recResultName(e.code), wb, db, hb, ab, sb, kb);
    recLineLen = (uint8_t)strlen(recLine);
    return true;
  }
  return false;
}

static const char *recTrigName(char r) {
  switch (r) {
    case 'r': return "RPM_DROP";
    case 't': return "SYNC_TIMEOUT";
    case 'm': return "MISS";
    case 'b': return "BACKSTOP";
    default: return "UNKNOWN";
  }
}

void recDumpStep(unsigned long now) {
  for (uint8_t k = 0; k < 3; k++) {
    if (recLineLen) {  // a built line is waiting for TX space
      if (txFree() <= recLineLen) return;
      simpletx(recLine);
      recLineLen = 0;
      continue;
    }
    if (recStage == 0) {
      snprintf(recLine, sizeof(recLine), "====\nREC: Trigger: %s, RPMmax: %u, RPMnow: %u, Events: %u, AtMs: %lu\n",
               recTrigName(recReason), (unsigned)recTrigMax, (unsigned)recTrigCur, (unsigned)recDumpN, recTrigTime / 1000UL);
      recLineLen = (uint8_t)strlen(recLine);
      recStage = 1;
    } else if (recStage == 1) {
      if (!recBuildLine()) recStage = 2;
    } else if (recStage == 2) {
      snprintf(recLine, sizeof(recLine),
               "SUM: OK: %u, UNSYNCED: %u, DEBOUNCED: %u, DEAD: %u, MISS: %u, MinPeriod: %lu, MaxPeriod: %lu, MaxAbsSparkDelta: %lu, Orphans: %u\n",
               recCntOk, recCntUns, recCntDeb, recCntDead, recCntMiss,
               (unsigned long)(recMinPer == 0xFFFFFFFFUL ? 0UL : recMinPer), (unsigned long)recMaxPer,
               (unsigned long)recMaxAbsDelta, recOrphans);
      recLineLen = (uint8_t)strlen(recLine);
      recStage = 3;
    } else {
      if (txFree() < 24) return;
      simpletx("REC: end\n====\n");
      uint8_t s = SREG;
      cli();
      evFrozen = false;
      SREG = s;
      recState = REC_ARMED;
      recHoldoffStart = now;
      recHoldoffUs = REC_REARM_US;
      recHistN = 0;
      recHistPos = 0;
      recSeenInit = false;  // re-read the fault counters so the same fault doesn't retrigger
      return;
    }
  }
}

void recService(void) {
  unsigned long now = microSeconds();

  if (recState == REC_DUMP) {
    recDumpStep(now);
    return;
  }

  if (recState == REC_POST) {
    uint8_t s = SREG;
    cli();
    uint16_t seq = evSeq;
    SREG = s;
    if ((uint16_t)(seq - recTrigSeq) >= REC_POST_EVENTS || elapsedMicroseconds(recTrigTime, now) > REC_POST_TIMEOUT_US) {
      uint8_t n;
      s = SREG;
      cli();
      evFrozen = true;
      n = (evSeq >= REC_LEN) ? REC_LEN : (uint8_t)evSeq;
      recDumpPos = (uint8_t)((evHead - n) & (REC_LEN - 1));
      SREG = s;
      recDumpLeft = n;
      recDumpN = n;
      // cycle numbering: C = 0 is the first handled assert at/after the trigger
      recBefore = 0;
      for (uint8_t i = 0; i < n; i++) {
        EvRec &e = evRing[(uint8_t)((recDumpPos + i) & (REC_LEN - 1))];
        if (e.kind == 'R' && recIsPairable(e.code) && (int32_t)(e.t - (uint32_t)recTrigTime) < 0) recBefore++;
      }
      recOrd = 0;
      recStage = 0;
      recLineLen = 0;
      recAttF = recAttS = 255;
      recCntOk = recCntUns = recCntDeb = recCntDead = recCntMiss = recOrphans = 0;
      recMinPer = 0xFFFFFFFFUL;
      recMaxPer = 0;
      recMaxAbsDelta = 0;
      recHavePrevR = false;
      recState = REC_DUMP;
    }
    return;
  }

  // ---- armed: look for a trigger ----
  if (recHoldoffUs) {
    if (elapsedMicroseconds(recHoldoffStart, now) < recHoldoffUs) return;
    recHoldoffUs = 0;
  }

#if REC_TRIG_ON_FAULT
  {
    uint8_t s = SREG;
    cli();
    unsigned int tmo = syncTimeoutCount, back = backstopMissCount;
    int miss = igtcountmiss;
    SREG = s;
    if (!recSeenInit) {
      recSeenInit = true;
      recSeenTmo = tmo;
      recSeenBack = back;
      recSeenMiss = miss;
    } else {
      char why = 0;
      if (tmo != recSeenTmo) why = 't';
      else if (miss > recSeenMiss) why = 'm';
      else if (back != recSeenBack) why = 'b';
      recSeenTmo = tmo;
      recSeenBack = back;
      recSeenMiss = miss;  // igtcountmiss is zeroed on sync loss, so track it both ways
      if (why) {
        recTrigger(why, 0, recEffectiveRpm(now), now);
        return;
      }
    }
  }
#endif

  if (elapsedMicroseconds(recLastSample, now) < REC_SAMPLE_US) return;
  recLastSample = now;

  uint16_t cur = recEffectiveRpm(now);
  recHist[recHistPos] = cur;
  recHistPos = (uint8_t)((recHistPos + 1) % REC_HIST);
  if (recHistN < REC_HIST) {
    recHistN++;
    return;
  }

  uint16_t mx = 0;
  for (uint8_t i = 0; i < REC_HIST; i++)
    if (recHist[i] > mx) mx = recHist[i];

  if (mx >= REC_MIN_RPM && (unsigned long)cur * 100UL <= (unsigned long)mx * (100UL - REC_DROP_PCT)) {
    recTrigger('r', mx, cur, now);
  }
}
#endif  // REC_ENABLE

void loop(void) {

  if (buzzerStepsLeft && elapsedMicroseconds(buzzerLastStep) >= BUZZER_STEP_US) {
    buzzerLastStep = microSeconds();
    PORTB ^= BUZZER_BIT;
    buzzerStepsLeft--;
  }

  if (elapsedMicroseconds(lastHeartBeat) > 500000) {

    // Stamp at the START of the interval, not after the (slow) serial print,
    // so the LED toggles every 500 ms no matter how long printing takes.
    lastHeartBeat = microSeconds();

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
  }

#if (CFG_SERIAL_TX == 1)

#if REC_ENABLE
  recService();
#endif

  if (elapsedMicroseconds(lastLogTime) > LOG_INTERVAL_US
#if REC_ENABLE
      && recState != REC_DUMP  // keep the TX buffer free for the dump (it takes ~0.6 s)
#endif
  ) {

    // Stamp before printing so the period is start-to-start (~LOG_INTERVAL_US),
    // not LOG_INTERVAL_US plus however long the print takes.
    lastLogTime = microSeconds();

#if CFG_RAW_IGT_LOG
    // Snapshot ISR-written values atomically (they're touched from
    // ISR(PCINT2_vect) / ISR(TIMER1_COMPA_vect), so a plain read here could tear).
    cli();
    unsigned long dwellSample = rawDwellUs;
    unsigned long rpm = rawRpmForDwell;  // paired to dwellSample - see ISR comment
    unsigned long fallSample = rawFallTime;
    unsigned long sparkSample = ourSparkTime;
    unsigned long delaySample = lastAppliedDelayUs;
    int stateSample = (int)syncState;
    int rejSample = (int)igtCountRejected;
    int deadSample = (int)igtCountDeadTime;
    int missSample = (int)igtcountmiss;
    int unsSample = (int)igtWhileUnsynced;
    int backSample = (int)backstopMissCount;
    int tmoSample = (int)syncTimeoutCount;
    unsigned int totalSample = allgtcount;  // (Total/Handled printing is commented out below)
    unsigned int handledSample = gtcount;
    unsigned int actualDwellSample = lastActualDwellUs;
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
    // simpletx(", CalcDwell: ");  // disabled for now - re-enable if needed
    // simpletx(inttochar(currentDwellUs, myBuffer, sizeof(myBuffer)));
    simpletx(", SparkDeltaUs: ");  // +early / -late vs the stock IGT fall
    simpletx(inttochar((int)sparkDeltaUs, myBuffer, sizeof(myBuffer)));
    // simpletx(", Dly: ");  // disabled for now: delay applied to the latest accepted rising edge
    // simpletx(inttochar((int)delaySample, myBuffer, sizeof(myBuffer)));
    // simpletx(", St: ");  // disabled for now: syncState enum value (0 = WAITING_FOR_EDGE)
    // simpletx(inttochar(stateSample, myBuffer, sizeof(myBuffer)));
    // Incoming-signal check: Total = every IGT asserted edge seen, Handled = the
    // ones that passed sync/debounce/dead-time and started a dwell.
    // Disabled for now - re-enable if needed:
    // snprintf(myBuffer, sizeof(myBuffer), "%u", totalSample);
    // simpletx(", Total: ");
    // simpletx(myBuffer);
    // snprintf(myBuffer, sizeof(myBuffer), "%u", handledSample);
    // simpletx(", Handled: ");
    // simpletx(myBuffer);
    // Dwell actually delivered to the coil on the most recent spark (measured coil-on time).
    snprintf(myBuffer, sizeof(myBuffer), "%u", actualDwellSample);
    simpletx(", Dwell: ");
    simpletx(myBuffer);
    simpletx(", Rej: ");
    simpletx(inttochar(rejSample, myBuffer, sizeof(myBuffer)));
    simpletx(", Dead: ");
    simpletx(inttochar(deadSample, myBuffer, sizeof(myBuffer)));
    simpletx(", Miss: ");  // overlap -> forced resync events
    simpletx(inttochar(missSample, myBuffer, sizeof(myBuffer)));
    simpletx(", Uns: ");
    simpletx(inttochar(unsSample, myBuffer, sizeof(myBuffer)));
    simpletx(", Back: ");
    simpletx(inttochar(backSample, myBuffer, sizeof(myBuffer)));
    simpletx(", Tmo: ");  // sync-timeout drops; Rej/Dead/Miss/Uns are zeroed when this fires
    simpletx(inttochar(tmoSample, myBuffer, sizeof(myBuffer)));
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

  }  // log interval

#endif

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
  cli();
  // coilOn is only cleared by the Timer1 ISR and the backstop; the miss handler
  // and sync-timeout block drop the pins without touching it, so also require a
  // coil pin to actually be high before counting it as "left on".
  bool coilOnSample = coilOn && ((PORTC & ((1 << PC7) | (1 << PC5) | (1 << PC3))) || (PORTD & (1 << PD7)));
  unsigned long coilOnStampSample = coilOnStamp;
  unsigned long cycleStartSample = dwellCycleStartTime;
  bool trigSample = g_coil_trigger_active;
  sei();

  if ((coilOnSample && elapsedMicroseconds(coilOnStampSample) > SAFETY_MAX_COIL_ON_US) ||
      (trigSample && elapsedMicroseconds(cycleStartSample) > SAFETY_MAX_CYCLE_US)) {
    {
      cli();
      // A coil that was really energised is being dropped here, which makes it spark, so that
      // cylinder has fired: advance the firing order exactly as the normal path would. Re-checked
      // under cli() because an ISR may have fired it since the snapshot above. A pending delay
      // that never started a dwell fired nothing and does not advance.
      if (coilOn && coilPinIsHigh(activeCoilPin)) {
        nextCoilToFire = nextInFiringOrder(activeCoilPin);
      }
      activeCoilPin = 0;
      coilOn = false;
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

    cli();
    float dwell = lookupDwellUs(vbatt_filtered);  // microseconds
    currentDwellUs = dwell;
    sei();

    lastBatCheck = microSeconds();
  }

  if (syncState != WAITING_FOR_EDGE) {
    if ((elapsedMicroseconds(readStamp(lastEdgeTime)) > 500000) && (elapsedMicroseconds(readStamp(last_igt_time)) > 1000000)) {  // 0.5 sec && 1 sec
      cli();
      syncState = WAITING_FOR_EDGE;
      syncTimeoutCount++;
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
    if (elapsedMicroseconds(readStamp(lastEdgeTime)) > 60000000UL) {
      simpletx("Entering sleep...\n");
      txFlush();  // TX is interrupt-driven now; let the text out before the UART stops in power-down

      cli();
      // Re-check: a SYNC edge may have arrived during the flush. Sleeping
      // anyway would park the CPU (and halt Timers 1/3/4) in a SYNCED state.
      if (syncState == WAITING_FOR_EDGE) {
        // Park every output low and stop every timer first - power-down
        // freezes the timers, which would leave IGF/coils stuck wherever they were.
        PORTC &= ~((1 << PC7) | (1 << PC5) | (1 << PC3));
        PORTD &= ~(1 << PD7);
        PORTG &= ~(1 << PG5);
        TCCR1B = 0;
        TCCR4B = (1 << WGM42);
        TIMSK4 &= ~(1 << OCIE4A);
        stopTimer3();
        dwellStartPending = false;
        g_coil_trigger_active = false;

        wdt_disable();
        system_sleep();  // enables interrupts itself, returns when a pin change wakes us
        wdt_enable(WDTO_250MS);

        // Timer2 (microSeconds) is frozen in power-down, so the 60 s idle
        // window would still read as expired and the loop would go straight
        // back to sleep after every wake edge - heartbeat/sync LEDs frozen,
        // WDT off. Restart the window from "now" instead.
        cli();
        lastEdgeTime = microSeconds();
        lastHeartBeat = lastEdgeTime;
        lastLogTime = lastEdgeTime;
        lastBatCheck = lastEdgeTime;
        last_igt_time = lastEdgeTime;
      }
      sei();
    }
  }

  wdt_reset();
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

// --- Interrupt-driven serial TX ---------------------------------------------
// simpletx() copies the text into a ring buffer and returns; the USART0 data-
// register-empty interrupt sends it in the background. loop() therefore no
// longer sits waiting on the UART (the coil safety backstop and the sync-timeout
// check both live in loop()). Bytes are copied, so callers can reuse myBuffer /
// format()'s buffer straight away.
// TX_BUF_SIZE must stay 256: head/tail are uint8_t and wrap naturally at 256.
// Usable capacity is 255 bytes (one slot stays free to tell full from empty) -
// enough for a whole log line, which drains in ~37 ms at 38400.
#define TX_BUF_SIZE 256
static volatile uint8_t txBuf[TX_BUF_SIZE];
static volatile uint8_t txHead = 0;  // next slot simpletx() writes (main code only)
static volatile uint8_t txTail = 0;  // next slot to send (the ISR, or simpletx() itself while interrupts are off)

ISR(USART0_UDRE_vect) {
  uint8_t t = txTail;
  if (t == txHead) {  // nothing left to send (also covers a spurious extra interrupt)
    UCSR0B &= ~(1 << UDRIE0);
    return;
  }
  UDR0 = txBuf[t];
  txTail = (uint8_t)(t + 1);
  // clear TXC (write-one-to-clear) so txFlush() can tell when the last byte has left
  UCSR0A = (UCSR0A & ((1 << U2X0) | (1 << MPCM0))) | (1 << TXC0);
  if (txTail == txHead) UCSR0B &= ~(1 << UDRIE0);
}

void simpletx(char *string) {
  if (!(UCSR0B & (1 << TXEN0))) {  // do we need to init the uart?
    UBRR0H = (unsigned char)(myubbr >> 8);
    UBRR0L = (unsigned char)myubbr;
    UCSR0B = (1 << TXEN0);   // enable transmitter; UDRIE0 is switched on/off as data arrives
    UCSR0C = (3 << UCSZ00);  // N81
  }
  while (*string) {
    uint8_t next = (uint8_t)(txHead + 1);
    while (next == txTail) {  // buffer full
      if (SREG & (1 << SREG_I)) {
        // interrupts are on: the UDRE interrupt is draining it, just wait
      } else if (UCSR0A & (1 << UDRE0)) {
        // interrupts are off, so the ISR can't run: push one byte out ourselves
        UDR0 = txBuf[txTail];
        txTail = (uint8_t)(txTail + 1);
        UCSR0A = (UCSR0A & ((1 << U2X0) | (1 << MPCM0))) | (1 << TXC0);
      }
    }
    txBuf[txHead] = (uint8_t)*string++;
    txHead = next;
    UCSR0B |= (1 << UDRIE0);  // make sure the sender is running
  }
}

// Waits (bounded) until everything queued has physically left the UART. Needed
// before power-down sleep, which would otherwise cut the text off mid-send.
void txFlush(void) {
  unsigned long start = microSeconds();
  while (txHead != txTail) {
    if (elapsedMicroseconds(start) > 150000UL) return;
  }
  while (!(UCSR0A & (1 << TXC0))) {  // last byte may still be shifting out
    if (elapsedMicroseconds(start) > 150000UL) return;
  }
}

// Free bytes in the TX ring (usable capacity is one less than the size).
uint8_t txFree(void) {
  uint8_t s = SREG;
  cli();
  uint8_t f = (uint8_t)(txTail - txHead - 1);
  SREG = s;
  return f;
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

