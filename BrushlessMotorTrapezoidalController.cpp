#include <Arduino.h>
#include <cstdint>

// ============================================================
//                    PIN / PORT CONFIG (KNOWN GOOD)
// ============================================================

// High side PWM pins
static constexpr uint8_t phaseAHighSidePortIndex = 4;
static constexpr uint8_t phaseAHighSidePinIndex  = 11;

static constexpr uint8_t phaseBHighSidePortIndex = 1;
static constexpr uint8_t phaseBHighSidePinIndex  = 11;

static constexpr uint8_t phaseCHighSidePortIndex = 1;
static constexpr uint8_t phaseCHighSidePinIndex  = 5;

// Low side GPIO pins (PORT1 PODR)
static constexpr uint8_t phaseALowSidePortIndex  = 1;
static constexpr uint8_t phaseALowSidePinIndex   = 12;

static constexpr uint8_t phaseBLowSidePortIndex  = 1;
static constexpr uint8_t phaseBLowSidePinIndex   = 6;

static constexpr uint8_t phaseCLowSidePortIndex  = 1;
static constexpr uint8_t phaseCLowSidePinIndex   = 4;

// Throttle ADC
static constexpr uint8_t throttleAnalogPortIndex = 0;
static constexpr uint8_t throttleAnalogPinIndex  = 2;

// Hall pins (P0_14, P0_0, P0_1)
static constexpr uint8_t hallOversampleCount = 4;

// PWM frequency
static constexpr uint16_t pwmFrequencyHertz = 15000;

// Throttle mapping (your known good values)
static constexpr uint16_t throttleAdcMinimumCounts = 3400;
static constexpr uint16_t throttleAdcMaximumCounts = 13800;

// In your working code you used (adc*3000)/10400, but limited by THROTTLE_limit=3199.
// Here we map to 3199 directly for full range.
static constexpr uint16_t throttleDutyMaximumCounts = 3199;

// Simple deadband
static constexpr uint16_t throttleDeadbandCounts = 20;

// ============================================================
//                      LOW SIDE BIT MASKS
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
//                      OUTPUT CONTROL
// ============================================================

static constexpr uint16_t throttleRampUpCountsPerSecond = 1000; // ajustable
static constexpr uint32_t throttleRampUpdatePeriodMilliseconds = 5;

static inline void setAllHighSidePwmDutyCountsToZero()
{
  R_GPT6->GTCCR[0] = 0; // Phase A high
  R_GPT3->GTCCR[0] = 0; // Phase B high
  R_GPT1->GTCCR[0] = 0; // Phase C high
}

static inline void shutdownAllOutputs()
{
  writeLowSideMaskOnly(0);
  setAllHighSidePwmDutyCountsToZero();
}

// ============================================================
//                      HALL READING
// ============================================================

static inline bool hallPatternIsValid(uint8_t hallPattern)
{
  return (hallPattern != 0u) && (hallPattern != 7u);
}

static inline uint8_t readHallPatternWithOversample()
{
  uint8_t hallVoteCountA = 0;
  uint8_t hallVoteCountB = 0;
  uint8_t hallVoteCountC = 0;

  for (uint8_t sampleIndex = 0; sampleIndex < hallOversampleCount; sampleIndex++)
  {
    hallVoteCountA += (uint8_t)R_PORT0->PIDR_b.PIDR14;
    hallVoteCountB += (uint8_t)R_PORT0->PIDR_b.PIDR0;
    hallVoteCountC += (uint8_t)R_PORT0->PIDR_b.PIDR1;
  }

  uint8_t hallPattern = 0;
  if (hallVoteCountA >= (hallOversampleCount / 2)) hallPattern |= (1u << 0);
  if (hallVoteCountB >= (hallOversampleCount / 2)) hallPattern |= (1u << 1);
  if (hallVoteCountC >= (hallOversampleCount / 2)) hallPattern |= (1u << 2);

  return hallPattern;
}

// ============================================================
//                      THROTTLE READING
// ============================================================

static inline uint16_t readThrottleDutyCounts()
{
  R_ADC0->ADCSR_b.ADST = 1;
  while (R_ADC0->ADCSR_b.ADST != 0) { }

  uint16_t rawAdcCounts = R_ADC0->ADDR[2];

  if (rawAdcCounts <= throttleAdcMinimumCounts) rawAdcCounts = throttleAdcMinimumCounts;
  if (rawAdcCounts >  throttleAdcMaximumCounts) rawAdcCounts = throttleAdcMaximumCounts;

  uint16_t normalizedCounts = (uint16_t)(rawAdcCounts - throttleAdcMinimumCounts);
  uint16_t throttleSpanCounts = (uint16_t)(throttleAdcMaximumCounts - throttleAdcMinimumCounts);
  if (throttleSpanCounts == 0) return 0;

  uint32_t scaledDuty = (uint32_t)normalizedCounts * (uint32_t)throttleDutyMaximumCounts;
  uint16_t dutyCounts = (uint16_t)(scaledDuty / (uint32_t)throttleSpanCounts);

  if (dutyCounts <= throttleDeadbandCounts) dutyCounts = 0;
  if (dutyCounts > throttleDutyMaximumCounts) dutyCounts = throttleDutyMaximumCounts;

  return dutyCounts;
}

// ============================================================
//                  COMMUTATION (EXACTLY LIKE WORKING writePWM)
// ============================================================
//
// Your working mapping:
//
// hall=1 -> low C, PWM A
// hall=2 -> low B, PWM C
// hall=3 -> low B, PWM A
// hall=4 -> low A, PWM B
// hall=5 -> low C, PWM B
// hall=6 -> low A, PWM C
//
// IMPORTANT: This must match your motor wiring + hall wiring.
// ============================================================

static inline void applyTrapezoidalCommutationFromHall(uint8_t hallPattern, uint16_t dutyCounts)
{
  if (dutyCounts == 0 || !hallPatternIsValid(hallPattern))
  {
    shutdownAllOutputs();
    return;
  }

  // Safe baseline each update (same concept as your working switch)
  writeLowSideMaskOnly(0);
  setAllHighSidePwmDutyCountsToZero();

  switch (hallPattern)
  {
    case 1: // 1 0 0
      writeLowSideMaskOnly(lowSideBitMaskPhaseC);
      R_GPT6->GTCCR[0] = dutyCounts; // PWM A
      break;

    case 2: // 0 1 0
      writeLowSideMaskOnly(lowSideBitMaskPhaseB);
      R_GPT1->GTCCR[0] = dutyCounts; // PWM C
      break;

    case 3: // 1 1 0
      writeLowSideMaskOnly(lowSideBitMaskPhaseB);
      R_GPT6->GTCCR[0] = dutyCounts; // PWM A
      break;

    case 4: // 0 0 1
      writeLowSideMaskOnly(lowSideBitMaskPhaseA);
      R_GPT3->GTCCR[0] = dutyCounts; // PWM B
      break;

    case 5: // 1 0 1
      writeLowSideMaskOnly(lowSideBitMaskPhaseC);
      R_GPT3->GTCCR[0] = dutyCounts; // PWM B
      break;

    case 6: // 0 1 1
      writeLowSideMaskOnly(lowSideBitMaskPhaseA);
      R_GPT1->GTCCR[0] = dutyCounts; // PWM C
      break;

    default:
      shutdownAllOutputs();
      break;
  }
}

// ============================================================
//              THROTTLE RAMP (LIKE YOUR WORKING throttlecontrol++)
// ============================================================

static uint16_t appliedDutyCounts = 0;

static inline uint16_t rampDutyTowardTarget(uint16_t targetDutyCounts)
{
  // This emulates your behavior: increase gradually, decrease faster
  if (targetDutyCounts > appliedDutyCounts)
  {
    // Increase by 1 count per loop iteration (like throttlecontrol++)
    appliedDutyCounts++;
    if (appliedDutyCounts > targetDutyCounts) appliedDutyCounts = targetDutyCounts;
  }
  else
  {
    // Decrease immediately (your code often snapped down)
    appliedDutyCounts = targetDutyCounts;
  }

  return appliedDutyCounts;
}

// ============================================================
//                     HARDWARE CONFIG (PASTE OF WORKING SETUP)
// ============================================================

static void configureHardware()
{
  // ---------------- High side PWM A (GPT6) ----------------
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
  R_GPT6->GTIOR_b.OAE = 1;          // KEEP ENABLED ALWAYS (like working code)
  R_GPT6->GTBER_b.CCRA = 0b00;
  R_GPT6->GTBER_b.PR = 0b00;
  R_GPT6->GTCCR[0] = 0;
  R_GPT6->GTCR_b.CST = 1;

  // ---------------- High side PWM B (GPT3) ----------------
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
  R_GPT3->GTIOR_b.OAE = 1;          // KEEP ENABLED ALWAYS
  R_GPT3->GTBER_b.CCRA = 0b00;
  R_GPT3->GTBER_b.PR = 0b00;
  R_GPT3->GTCCR[0] = 0;
  R_GPT3->GTCR_b.CST = 1;

  // ---------------- High side PWM C (GPT1) ----------------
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
  R_GPT1->GTIOR_b.OAE = 1;          // KEEP ENABLED ALWAYS
  R_GPT1->GTBER_b.CCRA = 0b00;
  R_GPT1->GTBER_b.PR = 0b00;
  R_GPT1->GTCCR[0] = 0;
  R_GPT1->GTCR_b.CST = 1;

  // ---------------- Low side GPIO outputs (PORT1) ----------------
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

  // ---------------- Hall sensor inputs with pullups ----------------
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

  // ---------------- Throttle analog input ----------------
  R_PFS->PORT[throttleAnalogPortIndex].PIN[throttleAnalogPinIndex].PmnPFS_b.PMR = 0;
  R_PFS->PORT[throttleAnalogPortIndex].PIN[throttleAnalogPinIndex].PmnPFS_b.ASEL = 1;
  R_PFS->PORT[throttleAnalogPortIndex].PIN[throttleAnalogPinIndex].PmnPFS_b.PMR = 1;

  R_PMISC->PWPR_b.PFSWE = 0;
  R_PMISC->PWPR_b.B0WI = 1;

  // ---------------- ADC enable channel ANSA2 ----------------
  R_MSTP->MSTPCRD_b.MSTPD16 = 0;
  R_ADC0->ADANSA_b[0].ANSA2 = 1;
  R_ADC0->ADCSR_b.ADCS = 0;
  R_ADC0->ADCSR_b.TRGE = 0;

  // Start in safe state
  shutdownAllOutputs();
}

// ============================================================
//                          MAIN
// ============================================================

void BrushlessMotorTrapezoidalControllerSetup()
{
  Serial.begin(115200);
  delay(500);

  configureHardware();
  shutdownAllOutputs();

  appliedDutyCounts = 0;
}

void BrushlessMotorTrapezoidalControllerLoop()
{
  // Read desired throttle duty
  uint16_t targetDutyCounts = readThrottleDutyCounts();

  // Apply ramp to avoid big current spikes
  uint16_t commandedDutyCounts = rampDutyTowardTarget(targetDutyCounts);

  // Read hall and commutate
  uint8_t hallPatternNow = readHallPatternWithOversample();
  applyTrapezoidalCommutationFromHall(hallPatternNow, commandedDutyCounts);
}
