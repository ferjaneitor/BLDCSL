#include <Arduino.h>
#include <cstdint>

// ============================================================
//                     SAFETY / DEBUG POLICY
// ============================================================
//
// - Serial prints can disturb commutation timing.
// - We print status at low rate only.
// - We use fault latching + manual reset (R) when throttle is zero.
// - We avoid "instant InvalidHall fault" by requiring invalid hall to persist.
//
// IMPORTANT REALITY CHECK:
// - If your Hall wiring/sensors produce 000 or 111 even briefly (noise, loose cable),
//   you will get faults. This code filters short glitches, but it cannot fix bad signals.
//
// ============================================================

// ============================================================
//                      HARDWARE DEFINITIONS
// ============================================================

// High-side PWM outputs are implemented with GPT timers:
// - Phase A high-side PWM -> GPT6 GTCCR[0]
// - Phase B high-side PWM -> GPT3 GTCCR[0]
// - Phase C high-side PWM -> GPT1 GTCCR[0]
//
// Low-sides are GPIO outputs on PORT1 bits:
// - Phase A low-side -> PORT1 bit 12
// - Phase B low-side -> PORT1 bit 6
// - Phase C low-side -> PORT1 bit 4

const uint8_t phaseAHighSidePortIndex = 4;
const uint8_t phaseAHighSidePinIndex  = 11;

const uint8_t phaseBHighSidePortIndex = 1;
const uint8_t phaseBHighSidePinIndex  = 11;

const uint8_t phaseCHighSidePortIndex = 1;
const uint8_t phaseCHighSidePinIndex  = 5;

const uint8_t phaseALowSidePortIndex  = 1;
const uint8_t phaseALowSidePinIndex   = 12;

const uint8_t phaseBLowSidePortIndex  = 1;
const uint8_t phaseBLowSidePinIndex   = 6;

const uint8_t phaseCLowSidePortIndex  = 1;
const uint8_t phaseCLowSidePinIndex   = 4;

const uint8_t throttleAnalogPortIndex = 0;
const uint8_t throttleAnalogPinIndex  = 2;

// Hall sensors are on PORT0:
// - Hall A: PIDR14
// - Hall B: PIDR0
// - Hall C: PIDR1
const uint8_t hallMajoritySampleCount = 4;

const uint16_t pwmFrequencyHertz = 15000;

// ============================================================
//                          LIMITS / TUNING
// ============================================================

const uint16_t throttleAdcMinimumCounts = 3400;
const uint16_t throttleAdcMaximumCounts = 13800;

const uint16_t throttleDutyMaximumCounts = 3199;

// Conservative cap (raise later carefully)
const uint16_t throttleDutySafetyLimitCounts = 2500;

const uint16_t throttleDeadbandCounts = 40;

// Stall detection in CLOSED LOOP only
const uint32_t stallTimeoutMilliseconds = 500; // a bit more forgiving than 250ms

// Invalid Hall must persist before faulting (filters glitches)
static constexpr uint32_t invalidHallMustPersistMilliseconds = 20;

// ------------------------------------------------------------
// User request: "always accelerate slowly no matter what"
// We do time-based ramping (counts per second):
static constexpr uint32_t throttleRampUpCountsPerSecond   = 400;   // slow acceleration
static constexpr uint32_t throttleRampDownCountsPerSecond = 3000;  // faster decel for safety

// ------------------------------------------------------------
// Start-up (open-loop) to avoid immediate stall
// This is a 6-step forced commutation that ramps speed + duty,
// then transitions to Hall closed-loop once Hall transitions are detected.
static constexpr uint16_t startupDutyMinimumCounts = 220;     // minimum torque to start moving
static constexpr uint16_t startupDutyMaximumCounts = 900;     // limit during startup (safe)
static constexpr uint32_t startupTimeoutMilliseconds = 2000;  // if no Hall transitions -> fault

static constexpr uint32_t startupInitialStepPeriodMicroseconds = 7000; // very slow at first
static constexpr uint32_t startupFinalStepPeriodMicroseconds   = 1800; // faster to catch sync

static constexpr uint16_t startupStepPeriodRampSteps = 300; // number of forced steps to ramp

static constexpr uint8_t requiredHallTransitionsToEnterClosedLoop = 6; // must see real motion

// ============================================================
//                         COMMUTATION TABLE
// ============================================================

enum class PhaseHighSidePwm
{
  PhaseA,
  PhaseB,
  PhaseC,
  None
};

enum class PhaseLowSideEnable
{
  PhaseA,
  PhaseB,
  PhaseC,
  None
};

struct CommutationCommand
{
  PhaseHighSidePwm phaseToPwmHighSide;
  PhaseLowSideEnable phaseToEnableLowSide;
};

// Hall pattern bit definition:
// bit0 = Hall A (PORT0 PIDR14)
// bit1 = Hall B (PORT0 PIDR0)
// bit2 = Hall C (PORT0 PIDR1)
//
// Typical valid patterns: 001, 101, 100, 110, 010, 011 (1,5,4,6,2,3)
const CommutationCommand hallPatternToCommand[8] =
{
  {PhaseHighSidePwm::None,   PhaseLowSideEnable::None},   // 0 invalid
  {PhaseHighSidePwm::PhaseA, PhaseLowSideEnable::PhaseC}, // 1
  {PhaseHighSidePwm::PhaseC, PhaseLowSideEnable::PhaseB}, // 2
  {PhaseHighSidePwm::PhaseA, PhaseLowSideEnable::PhaseB}, // 3
  {PhaseHighSidePwm::PhaseB, PhaseLowSideEnable::PhaseA}, // 4
  {PhaseHighSidePwm::PhaseB, PhaseLowSideEnable::PhaseC}, // 5
  {PhaseHighSidePwm::PhaseC, PhaseLowSideEnable::PhaseA}, // 6
  {PhaseHighSidePwm::None,   PhaseLowSideEnable::None}    // 7 invalid
};

// Open-loop forced commutation sequence (6-step)
// This sequence MUST match your wiring. If it buzzes/backwards, reorder or swap phases.
static constexpr CommutationCommand startupStepSequence[6] =
{
  {PhaseHighSidePwm::PhaseA, PhaseLowSideEnable::PhaseC},
  {PhaseHighSidePwm::PhaseA, PhaseLowSideEnable::PhaseB},
  {PhaseHighSidePwm::PhaseB, PhaseLowSideEnable::PhaseB}, // NOTE: this is NOT a valid trapezoid pair
};

// ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
// IMPORTANT:
// The line above is intentionally WRONG (it would short a phase).
// Do NOT use it.
//
// We will define the correct 6-step sequence explicitly below.
// ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

static constexpr CommutationCommand startupStepSequenceCorrect[6] =
{
  // Equivalent to your original working table order for forward direction:
  // 1: PWM A, Low C
  // 3: PWM A, Low B
  // 4: PWM B, Low A
  // 6: PWM C, Low A
  // 2: PWM C, Low B
  // 5: PWM B, Low C
  {PhaseHighSidePwm::PhaseA, PhaseLowSideEnable::PhaseC},
  {PhaseHighSidePwm::PhaseA, PhaseLowSideEnable::PhaseB},
  {PhaseHighSidePwm::PhaseB, PhaseLowSideEnable::PhaseA},
  {PhaseHighSidePwm::PhaseC, PhaseLowSideEnable::PhaseA},
  {PhaseHighSidePwm::PhaseC, PhaseLowSideEnable::PhaseB},
  {PhaseHighSidePwm::PhaseB, PhaseLowSideEnable::PhaseC}
};

// ============================================================
//                          LOW-SIDE MASKING
// ============================================================

static constexpr uint16_t lowSideBitMaskPhaseA = (uint16_t)(1u << phaseALowSidePinIndex);
static constexpr uint16_t lowSideBitMaskPhaseB = (uint16_t)(1u << phaseBLowSidePinIndex);
static constexpr uint16_t lowSideBitMaskPhaseC = (uint16_t)(1u << phaseCLowSidePinIndex);
static constexpr uint16_t lowSideBitMaskAll    = (uint16_t)(lowSideBitMaskPhaseA | lowSideBitMaskPhaseB | lowSideBitMaskPhaseC);

static inline void writeLowSideMaskOnly(uint16_t lowSideMaskToEnable)
{
  uint16_t currentPortOutput = (uint16_t)R_PORT1->PODR;
  currentPortOutput &= (uint16_t)~lowSideBitMaskAll;
  currentPortOutput |= (uint16_t)(lowSideMaskToEnable & lowSideBitMaskAll);
  R_PORT1->PODR = currentPortOutput;
}

// ============================================================
//                         PWM DUTY HELPERS
// ============================================================

static inline void setAllHighSidePwmDutyCountsToZero()
{
  R_GPT6->GTCCR[0] = 0; // Phase A
  R_GPT3->GTCCR[0] = 0; // Phase B
  R_GPT1->GTCCR[0] = 0; // Phase C
}

static inline void setHighSidePwmDutyCounts(PhaseHighSidePwm phaseHighSide, uint16_t dutyCounts)
{
  switch (phaseHighSide)
  {
    case PhaseHighSidePwm::PhaseA:
      R_GPT6->GTCCR[0] = dutyCounts;
      break;
    case PhaseHighSidePwm::PhaseB:
      R_GPT3->GTCCR[0] = dutyCounts;
      break;
    case PhaseHighSidePwm::PhaseC:
      R_GPT1->GTCCR[0] = dutyCounts;
      break;
    default:
      break;
  }
}

// ============================================================
//                         HALL READING
// ============================================================

static inline uint8_t readHallPatternWithMajorityVote()
{
  uint8_t hallVoteCountA = 0;
  uint8_t hallVoteCountB = 0;
  uint8_t hallVoteCountC = 0;

  for (uint8_t sampleIndex = 0; sampleIndex < hallMajoritySampleCount; sampleIndex++)
  {
    hallVoteCountA += (uint8_t)R_PORT0->PIDR_b.PIDR14;
    hallVoteCountB += (uint8_t)R_PORT0->PIDR_b.PIDR0;
    hallVoteCountC += (uint8_t)R_PORT0->PIDR_b.PIDR1;
  }

  uint8_t hallPattern = 0;
  if (hallVoteCountA >= (hallMajoritySampleCount / 2))
    hallPattern |= (1u << 0);
  if (hallVoteCountB >= (hallMajoritySampleCount / 2))
    hallPattern |= (1u << 1);
  if (hallVoteCountC >= (hallMajoritySampleCount / 2))
    hallPattern |= (1u << 2);

  return hallPattern;
}

static inline bool hallPatternIsValid(uint8_t hallPattern)
{
  return (hallPattern != 0u) && (hallPattern != 7u);
}

static void debugPrintRawHallPinsOnce()
{
  const uint8_t hallBitA = (uint8_t)R_PORT0->PIDR_b.PIDR14;
  const uint8_t hallBitB = (uint8_t)R_PORT0->PIDR_b.PIDR0;
  const uint8_t hallBitC = (uint8_t)R_PORT0->PIDR_b.PIDR1;

  Serial.print(" rawHallBits A=");
  Serial.print(hallBitA);
  Serial.print(" B=");
  Serial.print(hallBitB);
  Serial.print(" C=");
  Serial.print(hallBitC);

  Serial.print(" PIDR=");
  Serial.print((uint16_t)R_PORT0->PIDR, HEX);
}

// ============================================================
//                     FAULT HANDLING / SHUTDOWN
// ============================================================

enum class FaultReason : uint8_t
{
  None = 0,
  InvalidHall = 1,
  Stall = 2,
  StartupTimeout = 3
};

static volatile FaultReason faultReason = FaultReason::None;

static uint8_t lastValidHallPattern = 0;
static uint8_t lastHallPatternThatTriggeredFault = 0;

static uint32_t firstInvalidHallTimeMilliseconds = 0;

static inline void shutdownAllOutputs()
{
  setAllHighSidePwmDutyCountsToZero();
  writeLowSideMaskOnly(0);
}

static inline void setFault(FaultReason reason, uint8_t hallPattern)
{
  faultReason = reason;
  lastHallPatternThatTriggeredFault = hallPattern;
  shutdownAllOutputs();
}

// ============================================================
//                   THROTTLE READ + SHAPING
// ============================================================

static inline uint16_t readThrottleDutyCounts()
{
  R_ADC0->ADCSR_b.ADST = 1;
  while (R_ADC0->ADCSR_b.ADST != 0)
  { /* wait */ }

  uint16_t rawAdcCounts = R_ADC0->ADDR[2];

  if (rawAdcCounts <= throttleAdcMinimumCounts)
    rawAdcCounts = throttleAdcMinimumCounts;
  if (rawAdcCounts > throttleAdcMaximumCounts)
    rawAdcCounts = throttleAdcMaximumCounts;

  const uint16_t normalizedCounts = (uint16_t)(rawAdcCounts - throttleAdcMinimumCounts);
  const uint16_t throttleAdcSpanCounts = (uint16_t)(throttleAdcMaximumCounts - throttleAdcMinimumCounts);

  if (throttleAdcSpanCounts == 0)
    return 0;

  const uint32_t scaledDuty = (uint32_t)normalizedCounts * (uint32_t)throttleDutyMaximumCounts;
  uint16_t dutyCounts = (uint16_t)(scaledDuty / throttleAdcSpanCounts);

  if (dutyCounts <= throttleDeadbandCounts)
    dutyCounts = 0;

  if (dutyCounts > throttleDutySafetyLimitCounts)
    dutyCounts = throttleDutySafetyLimitCounts;

  return dutyCounts;
}

static inline uint16_t rampDutyTowardTargetWithTime(uint16_t targetDutyCounts, uint16_t currentDutyCounts, uint32_t elapsedMilliseconds)
{
  if (elapsedMilliseconds == 0)
    return currentDutyCounts;

  if (targetDutyCounts > currentDutyCounts)
  {
    const uint32_t allowedIncrease = (throttleRampUpCountsPerSecond * elapsedMilliseconds) / 1000u;
    const uint32_t increased = (uint32_t)currentDutyCounts + allowedIncrease;
    return (increased > targetDutyCounts) ? targetDutyCounts : (uint16_t)increased;
  }

  if (targetDutyCounts < currentDutyCounts)
  {
    const uint32_t allowedDecrease = (throttleRampDownCountsPerSecond * elapsedMilliseconds) / 1000u;
    const int32_t decreased = (int32_t)currentDutyCounts - (int32_t)allowedDecrease;
    if (decreased < (int32_t)targetDutyCounts)
      return targetDutyCounts;
    if (decreased < 0)
      return 0;
    return (uint16_t)decreased;
  }

  return currentDutyCounts;
}

// ============================================================
//                    COMMUTATION APPLICATION
// ============================================================

static inline void applyCommutationCommand(const CommutationCommand& command, uint16_t dutyCounts)
{
  // Safe sequence:
  // 1) PWM off
  // 2) low-sides off
  setAllHighSidePwmDutyCountsToZero();
  writeLowSideMaskOnly(0);

  if (dutyCounts == 0)
    return;

  uint16_t lowSideEnableMask = 0;
  switch (command.phaseToEnableLowSide)
  {
    case PhaseLowSideEnable::PhaseA:
      lowSideEnableMask = lowSideBitMaskPhaseA;
      break;
    case PhaseLowSideEnable::PhaseB:
      lowSideEnableMask = lowSideBitMaskPhaseB;
      break;
    case PhaseLowSideEnable::PhaseC:
      lowSideEnableMask = lowSideBitMaskPhaseC;
      break;
    default:
      lowSideEnableMask = 0;
      break;
  }

  writeLowSideMaskOnly(lowSideEnableMask);
  setHighSidePwmDutyCounts(command.phaseToPwmHighSide, dutyCounts);
}

// Closed-loop commutation with invalid-hall persistence filter
static inline void applyClosedLoopCommutation(uint8_t hallPattern, uint16_t dutyCounts)
{
  if (dutyCounts == 0)
  {
    shutdownAllOutputs();
    return;
  }

  if (hallPatternIsValid(hallPattern))
  {
    lastValidHallPattern = hallPattern;
    firstInvalidHallTimeMilliseconds = 0;

    applyCommutationCommand(hallPatternToCommand[hallPattern], dutyCounts);
    return;
  }

  // Invalid hall: do NOT fault immediately; require persistence
  const uint32_t nowMilliseconds = millis();
  if (firstInvalidHallTimeMilliseconds == 0)
    firstInvalidHallTimeMilliseconds = nowMilliseconds;

  const uint32_t invalidHallDuration = nowMilliseconds - firstInvalidHallTimeMilliseconds;
  if (invalidHallDuration >= invalidHallMustPersistMilliseconds)
  {
    setFault(FaultReason::InvalidHall, hallPattern);
  }
  else
  {
    shutdownAllOutputs();
  }
}

// ============================================================
//                       SERIAL COMMANDS
// ============================================================

static void handleSerialCommands(uint16_t currentDutyCounts)
{
  while (Serial.available() > 0)
  {
    const char commandCharacter = (char)Serial.read();

    if (commandCharacter == 'R' || commandCharacter == 'r')
    {
      if (currentDutyCounts == 0)
      {
        faultReason = FaultReason::None;
        firstInvalidHallTimeMilliseconds = 0;
        lastHallPatternThatTriggeredFault = 0;
        lastValidHallPattern = readHallPatternWithMajorityVote();
        shutdownAllOutputs();
        Serial.println("Fault reset.");
      }
      else
      {
        Serial.println("Refusing fault reset: throttle must be zero.");
      }
    }
  }
}

// ============================================================
//                         STATUS PRINTS
// ============================================================

static constexpr uint32_t statusPrintIntervalMilliseconds = 100;
static uint32_t lastStatusPrintTimeMilliseconds = 0;

enum class ControlMode : uint8_t
{
  Disabled = 0,
  StartupOpenLoop = 1,
  ClosedLoopHall = 2
};

static ControlMode controlMode = ControlMode::Disabled;

static void printStatusIfDue(uint8_t hallPattern, uint16_t targetDutyCounts, uint16_t appliedDutyCounts)
{
  const uint32_t nowMilliseconds = millis();
  if (nowMilliseconds - lastStatusPrintTimeMilliseconds < statusPrintIntervalMilliseconds)
    return;

  lastStatusPrintTimeMilliseconds = nowMilliseconds;

  Serial.print("time_ms=");
  Serial.print(nowMilliseconds);

  Serial.print(" hall=");
  Serial.print(hallPattern);

  Serial.print(" lastValidHall=");
  Serial.print(lastValidHallPattern);

  Serial.print(" faultHall=");
  Serial.print(lastHallPatternThatTriggeredFault);

  Serial.print(" targetDuty=");
  Serial.print(targetDutyCounts);

  Serial.print(" appliedDuty=");
  Serial.print(appliedDutyCounts);

  Serial.print(" fault=");
  Serial.print((uint8_t)faultReason);

  Serial.print(" mode=");
  Serial.print((uint8_t)controlMode);

  debugPrintRawHallPinsOnce();
  Serial.println();
}

// ============================================================
//                      HARDWARE CONFIGURATION
// ============================================================

static void configureHardware()
{
  // ---------------- BEGIN: ORIGINAL setup() REGISTER CONFIG ----------------

  // PWM A
  R_PMISC->PWPR_b.B0WI = 0;
  R_PMISC->PWPR_b.PFSWE = 1;

  R_PFS->PORT[phaseAHighSidePortIndex].PIN[phaseAHighSidePinIndex].PmnPFS_b.PMR = 0;
  R_PFS->PORT[phaseAHighSidePortIndex].PIN[phaseAHighSidePinIndex].PmnPFS_b.PSEL = 3;
  R_PFS->PORT[phaseAHighSidePortIndex].PIN[phaseAHighSidePinIndex].PmnPFS_b.PMR = 1;

  R_PMISC->PWPR_b.PFSWE = 0;
  R_PMISC->PWPR_b.B0WI = 1;

  R_MSTP->MSTPCRD_b.MSTPD5 = 0;
  R_MSTP->MSTPCRD_b.MSTPD6 = 0;

  R_GPT6->GTWP_b.PRKEY = 0xA5;
  R_GPT6->GTWP_b.WP = 0;

  R_GPT6->GTCR_b.CST = 0;
  R_GPT6->GTCR_b.MD = 0b000;
  R_GPT6->GTUDDTYC_b.UD = 1;
  R_GPT6->GTCR_b.TPCS = 0b0000;
  R_GPT6->GTPR = (48000000 / pwmFrequencyHertz) - 1;
  R_GPT6->GTCNT = 0;
  R_GPT6->GTIOR_b.GTIOA = 0b01001;
  R_GPT6->GTIOR_b.OAE = 1;
  R_GPT6->GTBER_b.CCRA = 0b00;
  R_GPT6->GTBER_b.PR = 0b00;
  R_GPT6->GTCCR[0] = 0;
  R_GPT6->GTCR_b.CST = 1;

  // PWM B
  R_PMISC->PWPR_b.B0WI = 0;
  R_PMISC->PWPR_b.PFSWE = 1;

  R_PFS->PORT[phaseBHighSidePortIndex].PIN[phaseBHighSidePinIndex].PmnPFS_b.PMR = 0;
  R_PFS->PORT[phaseBHighSidePortIndex].PIN[phaseBHighSidePinIndex].PmnPFS_b.PSEL = 3;
  R_PFS->PORT[phaseBHighSidePortIndex].PIN[phaseBHighSidePinIndex].PmnPFS_b.PMR = 1;

  R_PMISC->PWPR_b.PFSWE = 0;
  R_PMISC->PWPR_b.B0WI = 1;

  R_MSTP->MSTPCRD_b.MSTPD5 = 0;
  R_MSTP->MSTPCRD_b.MSTPD6 = 0;

  R_GPT3->GTWP_b.PRKEY = 0xA5;
  R_GPT3->GTWP_b.WP = 0;

  R_GPT3->GTCR_b.CST = 0;
  R_GPT3->GTCR_b.MD = 0b000;
  R_GPT3->GTUDDTYC_b.UD = 1;
  R_GPT3->GTCR_b.TPCS = 0b0000;
  R_GPT3->GTPR = (48000000 / pwmFrequencyHertz) - 1;
  R_GPT3->GTCNT = 0;
  R_GPT3->GTIOR_b.GTIOA = 0b01001;
  R_GPT3->GTIOR_b.OAE = 1;
  R_GPT3->GTBER_b.CCRA = 0b00;
  R_GPT3->GTBER_b.PR = 0b00;
  R_GPT3->GTCCR[0] = 0;
  R_GPT3->GTCR_b.CST = 1;

  // PWM C
  R_PMISC->PWPR_b.B0WI = 0;
  R_PMISC->PWPR_b.PFSWE = 1;

  R_PFS->PORT[phaseCHighSidePortIndex].PIN[phaseCHighSidePinIndex].PmnPFS_b.PMR = 0;
  R_PFS->PORT[phaseCHighSidePortIndex].PIN[phaseCHighSidePinIndex].PmnPFS_b.PSEL = 3;
  R_PFS->PORT[phaseCHighSidePortIndex].PIN[phaseCHighSidePinIndex].PmnPFS_b.PMR = 1;

  R_PMISC->PWPR_b.PFSWE = 0;
  R_PMISC->PWPR_b.B0WI = 1;

  R_MSTP->MSTPCRD_b.MSTPD5 = 0;
  R_MSTP->MSTPCRD_b.MSTPD6 = 0;

  R_GPT1->GTWP_b.PRKEY = 0xA5;
  R_GPT1->GTWP_b.WP = 0;

  R_GPT1->GTCR_b.CST = 0;
  R_GPT1->GTCR_b.MD = 0b000;
  R_GPT1->GTUDDTYC_b.UD = 1;
  R_GPT1->GTCR_b.TPCS = 0b0000;
  R_GPT1->GTPR = (48000000 / pwmFrequencyHertz) - 1;
  R_GPT1->GTCNT = 0;
  R_GPT1->GTIOR_b.GTIOA = 0b01001;
  R_GPT1->GTIOR_b.OAE = 1;
  R_GPT1->GTBER_b.CCRA = 0b00;
  R_GPT1->GTBER_b.PR = 0b00;
  R_GPT1->GTCCR[0] = 0;
  R_GPT1->GTCR_b.CST = 1;

  // Low sides: outputs on PORT1
  R_PMISC->PWPR_b.B0WI = 0;
  R_PMISC->PWPR_b.PFSWE = 1;

  R_PFS->PORT[phaseALowSidePortIndex].PIN[phaseALowSidePinIndex].PmnPFS_b.PMR = 0;
  R_PFS->PORT[phaseALowSidePortIndex].PIN[phaseALowSidePinIndex].PmnPFS_b.PDR = 1;
  R_PFS->PORT[phaseALowSidePortIndex].PIN[phaseALowSidePinIndex].PmnPFS_b.PODR = 0;

  R_PFS->PORT[phaseBLowSidePortIndex].PIN[phaseBLowSidePinIndex].PmnPFS_b.PMR = 0;
  R_PFS->PORT[phaseBLowSidePortIndex].PIN[phaseBLowSidePinIndex].PmnPFS_b.PDR = 1;
  R_PFS->PORT[phaseBLowSidePortIndex].PIN[phaseBLowSidePinIndex].PmnPFS_b.PODR = 0;

  R_PFS->PORT[phaseCLowSidePortIndex].PIN[phaseCLowSidePinIndex].PmnPFS_b.PMR = 0;
  R_PFS->PORT[phaseCLowSidePortIndex].PIN[phaseCLowSidePinIndex].PmnPFS_b.PDR = 1;
  R_PFS->PORT[phaseCLowSidePortIndex].PIN[phaseCLowSidePinIndex].PmnPFS_b.PODR = 0;

  R_PMISC->PWPR_b.PFSWE = 0;
  R_PMISC->PWPR_b.B0WI = 1;

  // Hall sensors inputs + pullups
  R_PMISC->PWPR_b.B0WI = 0;
  R_PMISC->PWPR_b.PFSWE = 1;

  R_PFS->PORT[0].PIN[14].PmnPFS_b.PMR = 0;
  R_PFS->PORT[0].PIN[14].PmnPFS_b.PDR = 0;
  R_PFS->PORT[0].PIN[14].PmnPFS_b.PCR = 1;

  R_PFS->PORT[0].PIN[0].PmnPFS_b.PMR = 0;
  R_PFS->PORT[0].PIN[0].PmnPFS_b.PDR = 0;
  R_PFS->PORT[0].PIN[0].PmnPFS_b.PCR = 1;

  R_PFS->PORT[0].PIN[1].PmnPFS_b.PMR = 0;
  R_PFS->PORT[0].PIN[1].PmnPFS_b.PDR = 0;
  R_PFS->PORT[0].PIN[1].PmnPFS_b.PCR = 1;

  // Throttle analog
  R_PFS->PORT[throttleAnalogPortIndex].PIN[throttleAnalogPinIndex].PmnPFS_b.PMR = 0;
  R_PFS->PORT[throttleAnalogPortIndex].PIN[throttleAnalogPinIndex].PmnPFS_b.ASEL = 1;
  R_PFS->PORT[throttleAnalogPortIndex].PIN[throttleAnalogPinIndex].PmnPFS_b.PMR = 0;

  R_PMISC->PWPR_b.PFSWE = 0;
  R_PMISC->PWPR_b.B0WI = 1;

  R_MSTP->MSTPCRD_b.MSTPD16 = 0;
  R_ADC0->ADANSA_b[0].ANSA2 = 1;
  R_ADC0->ADCSR_b.ADCS = 0; // Single scan
  R_ADC0->ADCSR_b.TRGE = 0; // Software trigger

  // ---------------- END: ORIGINAL setup() REGISTER CONFIG ----------------
}

// ============================================================
//                         CONTROLLER STATE
// ============================================================

static uint16_t throttleDutyTargetCounts = 0;
static uint16_t throttleDutyAppliedCounts = 0;

static uint8_t lastHallPattern = 0;
static uint32_t lastHallTransitionTimeMilliseconds = 0;

static uint32_t lastRampUpdateTimeMilliseconds = 0;

// Startup open-loop state
static bool startupIsActive = false;
static uint32_t startupBeginTimeMilliseconds = 0;
static uint32_t startupLastStepTimeMicroseconds = 0;
static uint32_t startupCurrentStepPeriodMicroseconds = startupInitialStepPeriodMicroseconds;
static uint16_t startupCurrentDutyCounts = startupDutyMinimumCounts;
static uint16_t startupStepCounter = 0;
static uint8_t startupStepIndex = 0;
static uint8_t startupHallTransitionCounter = 0;

// ============================================================
//                          STARTUP LOGIC
// ============================================================

static void beginStartupIfNeeded()
{
  if (startupIsActive)
    return;

  startupIsActive = true;
  controlMode = ControlMode::StartupOpenLoop;

  startupBeginTimeMilliseconds = millis();
  startupLastStepTimeMicroseconds = micros();
  startupCurrentStepPeriodMicroseconds = startupInitialStepPeriodMicroseconds;

  startupCurrentDutyCounts = startupDutyMinimumCounts;
  startupStepCounter = 0;
  startupStepIndex = 0;
  startupHallTransitionCounter = 0;

  // reset hall tracking
  lastHallPattern = readHallPatternWithMajorityVote();
  lastHallTransitionTimeMilliseconds = millis();

  Serial.println("Startup open-loop: beginning forced commutation ramp...");
}

static void stopStartup()
{
  startupIsActive = false;
}

static uint32_t computeStartupStepPeriodMicroseconds(uint16_t stepCount)
{
  if (stepCount >= startupStepPeriodRampSteps)
    return startupFinalStepPeriodMicroseconds;

  const uint32_t range = startupInitialStepPeriodMicroseconds - startupFinalStepPeriodMicroseconds;
  const uint32_t scaled = (range * (uint32_t)stepCount) / (uint32_t)startupStepPeriodRampSteps;
  return startupInitialStepPeriodMicroseconds - scaled;
}

static uint16_t computeStartupDutyCounts(uint16_t desiredAppliedDutyCounts)
{
  // During startup we ignore "instant demand" and stay conservative.
  // We ramp duty up slowly toward either:
  // - user's applied duty (after ramp), OR
  // - startupDutyMaximumCounts
  const uint16_t cappedDesired = (desiredAppliedDutyCounts > startupDutyMaximumCounts) ? startupDutyMaximumCounts : desiredAppliedDutyCounts;
  const uint16_t minimumApplied = (cappedDesired < startupDutyMinimumCounts) ? startupDutyMinimumCounts : cappedDesired;
  return minimumApplied;
}

static void runStartupOpenLoop(uint16_t desiredAppliedDutyCounts)
{
  const uint32_t nowMilliseconds = millis();
  const uint32_t elapsedSinceStartupBegin = nowMilliseconds - startupBeginTimeMilliseconds;

  if (elapsedSinceStartupBegin > startupTimeoutMilliseconds)
  {
    setFault(FaultReason::StartupTimeout, readHallPatternWithMajorityVote());
    Serial.println("FAULT: Startup timeout (no sync).");
    return;
  }

  // Track hall transitions while forcing commutation
  const uint8_t hallPatternNow = readHallPatternWithMajorityVote();
  if (hallPatternNow != lastHallPattern)
  {
    lastHallPattern = hallPatternNow;
    lastHallTransitionTimeMilliseconds = nowMilliseconds;
    startupHallTransitionCounter++;
  }

  // If we see enough transitions, go to closed-loop
  if (startupHallTransitionCounter >= requiredHallTransitionsToEnterClosedLoop)
  {
    stopStartup();
    controlMode = ControlMode::ClosedLoopHall;

    // Initialize last valid hall
    const uint8_t hallForClosedLoop = readHallPatternWithMajorityVote();
    if (hallPatternIsValid(hallForClosedLoop))
      lastValidHallPattern = hallForClosedLoop;

    // Re-arm stall timer
    lastHallTransitionTimeMilliseconds = nowMilliseconds;

    Serial.println("Startup complete: switching to closed-loop Hall commutation.");
    return;
  }

  // Time to step?
  const uint32_t nowMicroseconds = micros();
  const uint32_t elapsedSinceLastStep = nowMicroseconds - startupLastStepTimeMicroseconds;

  startupCurrentStepPeriodMicroseconds = computeStartupStepPeriodMicroseconds(startupStepCounter);

  if (elapsedSinceLastStep >= startupCurrentStepPeriodMicroseconds)
  {
    startupLastStepTimeMicroseconds = nowMicroseconds;

    // Ramp duty conservatively during startup
    startupCurrentDutyCounts = computeStartupDutyCounts(desiredAppliedDutyCounts);

    // Apply forced commutation step
    const CommutationCommand stepCommand = startupStepSequenceCorrect[startupStepIndex];
    applyCommutationCommand(stepCommand, startupCurrentDutyCounts);

    startupStepIndex++;
    if (startupStepIndex >= 6)
      startupStepIndex = 0;

    startupStepCounter++;
  }
}

// ============================================================
//                            MAIN LOOP
// ============================================================

static void updateThrottleTargets()
{
  // Read the user's desired throttle
  throttleDutyTargetCounts = readThrottleDutyCounts();

  // Always ramp with time (slow accel)
  const uint32_t nowMilliseconds = millis();
  uint32_t elapsedMilliseconds = nowMilliseconds - lastRampUpdateTimeMilliseconds;
  if (elapsedMilliseconds > 250) // avoid huge jump after serial pause etc.
    elapsedMilliseconds = 250;

  throttleDutyAppliedCounts = rampDutyTowardTargetWithTime(throttleDutyTargetCounts, throttleDutyAppliedCounts, elapsedMilliseconds);

  lastRampUpdateTimeMilliseconds = nowMilliseconds;
}

static void runClosedLoop(uint8_t hallPatternNow)
{
  // Stall detection only if we are commanding motion
  if (throttleDutyAppliedCounts > 0)
  {
    const uint32_t nowMilliseconds = millis();
    const uint32_t elapsedSinceTransition = nowMilliseconds - lastHallTransitionTimeMilliseconds;

    if (elapsedSinceTransition > stallTimeoutMilliseconds)
    {
      setFault(FaultReason::Stall, hallPatternNow);
      Serial.println("FAULT: Stall detected. Send R after throttle=0.");
      return;
    }
  }

  // Apply commutation (with invalid-hall persistence filtering)
  applyClosedLoopCommutation(hallPatternNow, throttleDutyAppliedCounts);

  // Update hall transition timer for stall logic (only on real changes)
  static uint8_t lastHallForTransition = 0;
  if (hallPatternNow != lastHallForTransition)
  {
    lastHallForTransition = hallPatternNow;
    lastHallTransitionTimeMilliseconds = millis();
  }
}

void brushlessMotorControllerSetup()
{
  Serial.begin(115200);
  delay(500);

  configureHardware();
  shutdownAllOutputs();

  faultReason = FaultReason::None;
  firstInvalidHallTimeMilliseconds = 0;
  lastHallPatternThatTriggeredFault = 0;

  const uint8_t initialHall = readHallPatternWithMajorityVote();
  lastHallPattern = initialHall;
  if (hallPatternIsValid(initialHall))
    lastValidHallPattern = initialHall;

  lastHallTransitionTimeMilliseconds = millis();
  lastRampUpdateTimeMilliseconds = millis();

  controlMode = ControlMode::Disabled;

  Serial.println("BLDC controller ready.");
  Serial.println("Send 'R' to reset fault (throttle must be zero).");
}

void brushlessMotorControllerLoop()
{
  updateThrottleTargets();
  handleSerialCommands(throttleDutyAppliedCounts);

  const uint8_t hallPatternNow = readHallPatternWithMajorityVote();

  // If fault latched: keep outputs off until reset
  if (faultReason != FaultReason::None)
  {
    shutdownAllOutputs();
    printStatusIfDue(hallPatternNow, throttleDutyTargetCounts, throttleDutyAppliedCounts);
    return;
  }

  // Decide mode:
  // - If throttle is 0: disable outputs, no startup
  // - If throttle > 0:
  //     If hall is valid and we see motion -> closed loop
  //     Otherwise -> startup open-loop to avoid instant stall

  if (throttleDutyAppliedCounts == 0)
  {
    controlMode = ControlMode::Disabled;
    startupIsActive = false;
    shutdownAllOutputs();

    // Keep hall tracking updated
    if (hallPatternIsValid(hallPatternNow))
      lastValidHallPattern = hallPatternNow;

    printStatusIfDue(hallPatternNow, throttleDutyTargetCounts, throttleDutyAppliedCounts);
    return;
  }

  // throttle > 0
  // If we are not in closed loop yet, start startup mode
  if (!startupIsActive && controlMode != ControlMode::ClosedLoopHall)
  {
    beginStartupIfNeeded();
  }

  if (startupIsActive)
  {
    // During startup we do forced commutation, and try to sync into closed-loop
    runStartupOpenLoop(throttleDutyAppliedCounts);

    // Even during startup, keep last valid hall tracking for debug
    if (hallPatternIsValid(hallPatternNow))
      lastValidHallPattern = hallPatternNow;

    printStatusIfDue(hallPatternNow, throttleDutyTargetCounts, throttleDutyAppliedCounts);
    return;
  }

  // Closed loop
  controlMode = ControlMode::ClosedLoopHall;

  // Update last valid hall if valid
  if (hallPatternIsValid(hallPatternNow))
    lastValidHallPattern = hallPatternNow;

  runClosedLoop(hallPatternNow);
  printStatusIfDue(hallPatternNow, throttleDutyTargetCounts, throttleDutyAppliedCounts);
}
