#include <Arduino.h>
#include <math.h>
#include "config.h"
#include "hardware.h"
#include "hall_sensor.h"

// ==========================================
// 1. CALIBRATION STATE MACHINE
// ==========================================
enum class CalibState {
  IDLE,
  MANUAL_ZERO,
  RECORDING_IDLE,
  TELEOP,
  SETTLING,
  WAIT_CALIPER,
  SAMPLING,
  HOLDING,
  RETURNING_HOME
};

constexpr int MAX_SWEEP_WAYPOINTS = 128;

struct SweepWaypoint {
  float target_mm;
  int cycle;
  const char *dirLabel; // "FWD" or "REV"
};

// Runtime tunable parameters
float Kp             = DEFAULT_KP;
float Ki             = DEFAULT_KI;
float Kd             = DEFAULT_KD;
float pulleyDiamMM   = DEFAULT_PULLEY_DIAM_MM;
float pullDirSign    = DEFAULT_PULL_DIR_SIGN;
float maxTravelMM    = DEFAULT_MAX_TRAVEL_MM;

// PID state
float e_prev         = 0.0f;
float e_int          = 0.0f;
float setpoint_deg   = 0.0f;
unsigned long prevPidTime = 0;

// Sweep / step state
CalibState state     = CalibState::IDLE;
bool isSweepActive   = false;
bool isPausedSweep   = false;
SweepWaypoint waypoints[MAX_SWEEP_WAYPOINTS];
int numWaypoints     = 0;
int currentWpIdx     = 0;

float activeTargetMM = 0.0f;
float caliperMM      = NAN;
bool settledFlag     = false;

unsigned long stepStartTime      = 0;
unsigned long inToleranceSince   = 0;
unsigned long lastManualPrint    = 0;
unsigned long sampleStartTime    = 0;
unsigned long defaultSampleDurMs = DEFAULT_SAMPLE_MS;
unsigned long activeSampleDurMs  = DEFAULT_SAMPLE_MS;
unsigned long pendingMoveDurMs   = 0; // 0 => use defaultSampleDurMs
unsigned long moveSampleIntervalMs = PID_INTERVAL_MS;
unsigned long lastMoveSampleTime   = 0;
CalibState returnAfterRecord     = CalibState::HOLDING;
bool isAdHocRecord               = false;
bool sampleWhileMoving           = false;
bool wasInTolerance              = false;
bool stepAnySaturated            = false;

int motionSamples    = 0;

// Teleoperation state (angular velocity-ramped PID + real-time sensor stream)
constexpr unsigned long TELEOP_WATCHDOG_MS = 350;    // Auto-zero angular velocity if host stops heartbeats
constexpr float TELEOP_MAX_SPEED_DEG_S     = 720.0f; // Clamp teleop angular speed (2 rev/s)
constexpr float TELEOP_MAX_LEAD_DEG        = 45.0f;  // Prevent setpoint windup far ahead of shaft on hard stop
float teleopVelDegS                        = 0.0f;
bool teleopCoast                           = false;
unsigned long lastTeleopCmdMs              = 0;
unsigned long teleopStreamIntervalMs       = 20;     // Default 20 ms (50 Hz) real-time telemetry
unsigned long lastTeleopStreamMs           = 0;

// ==========================================
// 2. KINEMATICS HELPERS
// ==========================================
float mmToAngleDeg(float travel_mm) {
  return pullDirSign * (travel_mm / (PI * pulleyDiamMM)) * 360.0f;
}

float angleDegToMm(float angle_deg) {
  return pullDirSign * (angle_deg / 360.0f) * (PI * pulleyDiamMM);
}

void resetPidState() {
  e_prev = 0.0f;
  e_int  = 0.0f;
  prevPidTime = millis();
}

void stopMotorAndIdle(const char *reason) {
  setMotorPWM(0);
  state = CalibState::IDLE;
  isSweepActive = false;
  sampleWhileMoving = false;
  teleopVelDegS = 0.0f;
  teleopCoast = false;
  Serial.printf("# STOPPED: %s\n", reason);
}

void printCsvHeader() {
  Serial.println("HEADER,cycle,step_idx,dir,target_mm,encoder_mm,caliper_mm,target_deg,actual_deg,current_A,Bx_mT,By_mT,Bz_mT,Bmag_mT,sample_idx,temp_C,settled,saturated");
}

void printHelp() {
  Serial.println("# ==========================================================");
  Serial.println("# 7Semi MLX90393 Calibration CLI");
  Serial.println("# Commands:");
  Serial.println("#   t                -> Manual taut-finder mode (motor coasting; streams live deg/counts/mm/|B|)");
  Serial.println("#   z                -> Zero encoder at current position (prints slack angle taken up) & IDLE");
  Serial.println("#   zh               -> Zero encoder at current position & actively HOLD 0 mm with PID");
  Serial.println("#   r                -> Read Hall sensor & encoder snapshot (motor idle/unchanged)");
  Serial.println("#   m,<mm>[,sec]     -> Move to <mm>, record raw Hall data for [sec] s, and actively hold");
  Serial.println("#   mv,<mm>[,dt]     -> Move to <mm> while sampling Hall every [dt] s (default 0.01 s), then hold");
  Serial.println("#   rec,<sec>        -> Record raw Hall data for <sec> s at current point (holds if active, idle if off)");
  Serial.println("#   dur,<sec>        -> Set default recording duration per sweep point (current: " + String(defaultSampleDurMs / 1000.0f, 2) + " s)");
  Serial.println("#   s[,step[,cyc]]   -> Auto fwd+rev sweep 0->20->0 mm (default: s,5,1)");
  Serial.println("#   p[,step[,cyc]]   -> Paused sweep (measure w/ calipers, remove calipers, send n[,mm[,sec]])");
  Serial.println("#   n[,mm[,sec]]     -> Record raw Hall data (for optional sec) & advance during paused sweep 'p'");
  Serial.println("#   h                -> Gentle return to 0 mm home & release motor");
  Serial.println("#   d,<diam_mm>      -> Set effective pulley diameter in mm (current: " + String(pulleyDiamMM, 2) + ")");
  Serial.println("#   max,<mm>         -> Set max sweep travel in mm (current: " + String(maxTravelMM, 1) + ")");
  Serial.println("#   dir,<-1|1>       -> Set pull direction sign (current: " + String(pullDirSign, 0) + ")");
  Serial.println("#   range,<5|25>     -> Set MLX90393 gain: 25 = 1x (+-25/40 mT), 5 = 5x (+-5/8 mT)");
  Serial.println("#   g,Kp,Ki,Kd       -> Update PID gains live");
  Serial.println("#   tel[,ms]         -> Enter real-time angular teleop mode (default stream: 20 ms / 50 Hz)");
  Serial.println("#   v,<deg_s>        -> Set teleop angular velocity (<0 CW, >0 ACW, 0 hold; 350 ms watchdog)");
  Serial.println("#   a,<deg>          -> Set teleop target angle in deg directly (PID hold)");
  Serial.println("#   zt               -> Zero encoder & target angle in-place while staying in teleop");
  Serial.println("#   tc,<0|1>         -> Teleop motor coast (1 = free shaft, 0 = active PID hold)");
  Serial.println("#   x                -> Emergency stop (PWM = 0)");
  Serial.println("# ==========================================================");
}

// ==========================================
// 3. STEP & SWEEPTRANSITIONS
// ==========================================
void beginSamplingWindow(unsigned long durationMs = 0) {
  stepAnySaturated  = false;
  motionSamples     = 0;
  sampleStartTime   = millis();
  activeSampleDurMs = (durationMs > 0) ? durationMs : defaultSampleDurMs;
  state             = CalibState::SAMPLING;
  Serial.printf("# RECORDING raw MLX90393 data for %.2f s...\n", activeSampleDurMs / 1000.0f);
}

void beginMoveToTarget(float target_mm) {
  target_mm        = constrain(target_mm, 0.0f, HARD_MAX_TRAVEL_MM);
  activeTargetMM   = target_mm;
  caliperMM        = NAN;
  setpoint_deg     = mmToAngleDeg(target_mm);
  stepStartTime    = millis();
  inToleranceSince = 0;
  wasInTolerance   = false;
  settledFlag      = false;
  state            = CalibState::SETTLING;

  Serial.printf("# MOVE -> target=%.2f mm (setpoint=%.2f deg)\n", activeTargetMM, setpoint_deg);
}

void startReturnHome() {
  isSweepActive    = false;
  activeTargetMM   = 0.0f;
  setpoint_deg     = 0.0f;
  stepStartTime    = millis();
  inToleranceSince = 0;
  wasInTolerance   = false;
  if (state == CalibState::IDLE) {
    resetPidState();
  }
  state = CalibState::RETURNING_HOME;
  Serial.println("# RETURNING_HOME (gentle PWM clamp)...");
}

void buildAndStartSweep(float step_mm, int cycles, bool pausedMode) {
  if (step_mm <= 0.2f || step_mm > maxTravelMM) {
    Serial.println("# ERROR: Invalid step_mm");
    return;
  }
  cycles = constrain(cycles, 1, 10);

  int stepsPerHalf = static_cast<int>(roundf(maxTravelMM / step_mm));
  if (stepsPerHalf < 1) stepsPerHalf = 1;

  numWaypoints = 0;
  for (int c = 1; c <= cycles; c++) {
    // Forward: 0, step, 2*step, ..., maxTravelMM
    int startIdx = (c == 1) ? 0 : 1; // Avoid duplicating 0 mm between consecutive cycles
    for (int i = startIdx; i <= stepsPerHalf && numWaypoints < MAX_SWEEP_WAYPOINTS; i++) {
      float mm = constrain(i * step_mm, 0.0f, maxTravelMM);
      waypoints[numWaypoints++] = {mm, c, "FWD"};
    }
    // Reverse: maxTravelMM - step, ..., 0
    for (int i = stepsPerHalf - 1; i >= 0 && numWaypoints < MAX_SWEEP_WAYPOINTS; i--) {
      float mm = constrain(i * step_mm, 0.0f, maxTravelMM);
      waypoints[numWaypoints++] = {mm, c, "REV"};
    }
  }

  isSweepActive = true;
  isPausedSweep = pausedMode;
  currentWpIdx  = 0;
  resetPidState();

  Serial.printf("# SWEEP_START: mode=%s, step=%.2f mm, max=%.2f mm, cycles=%d, points=%d\n",
                pausedMode ? "PAUSED" : "AUTO", step_mm, maxTravelMM, cycles, numWaypoints);
  printCsvHeader();
  beginMoveToTarget(waypoints[0].target_mm);
}

void emitRawSampleCsv(int sampleIdx, float actual_deg, float currentAmps, const HallReading &r) {
  float encMM        = angleDegToMm(actual_deg);
  float calOut       = isnan(caliperMM) ? encMM : caliperMM;
  int cyc            = isSweepActive ? waypoints[currentWpIdx].cycle : 0;
  int idx            = isSweepActive ? currentWpIdx : 0;
  const char *dirStr = isSweepActive ? waypoints[currentWpIdx].dirLabel : "MAN";

  Serial.printf("DATA,%d,%d,%s,%.3f,%.3f,%.3f,%.2f,%.2f,%.3f,%.4f,%.4f,%.4f,%.4f,%d,%.2f,%d,%d\n",
                cyc,
                idx,
                dirStr,
                activeTargetMM,
                encMM,
                calOut,
                setpoint_deg,
                actual_deg,
                currentAmps,
                r.bx_mT,
                r.by_mT,
                r.bz_mT,
                r.bmag_mT,
                sampleIdx,
                r.temp_C,
                settledFlag ? 1 : 0,
                r.saturated ? 1 : 0);
}

void advanceAfterSampling(float actual_deg) {
  if (stepAnySaturated) {
    Serial.println("# WARNING: Hall sensor saturated! Switch to 1x gain ('range,25') or increase magnet gap.");
  }

  Serial.printf("# RECORD_DONE: %d raw samples in %.2f s\n",
                motionSamples, (millis() - sampleStartTime) / 1000.0f);

  if (isAdHocRecord) {
    isAdHocRecord = false;
    state = returnAfterRecord;
    Serial.printf("# Returned to %s at %.2f mm\n",
                  (state == CalibState::WAIT_CALIPER) ? "PAUSED" : "HOLDING",
                  angleDegToMm(actual_deg));
    return;
  }

  if (isSweepActive) {
    currentWpIdx++;
    if (currentWpIdx < numWaypoints) {
      beginMoveToTarget(waypoints[currentWpIdx].target_mm);
    } else {
      Serial.println("# SWEEP_COMPLETE");
      startReturnHome();
    }
  } else {
    state = CalibState::HOLDING;
    Serial.printf("# HOLDING at %.2f mm (send 'rec,<sec>' to record more, 'h' to home, or 'x' to stop)\n",
                  angleDegToMm(actual_deg));
  }
}

// ==========================================
// 4. SERIAL COMMAND HANDLER (NON-BLOCKING)
// ==========================================
void processSerialCommand(const String &input) {
  bool isQuietTeleopCmd = input.startsWith("v,") || input.startsWith("V,") ||
                          input.startsWith("a,") || input.startsWith("A,");
  if (!isQuietTeleopCmd) {
    Serial.println("# ACK:" + input);
  }

  if (input.equalsIgnoreCase("x")) {
    stopMotorAndIdle("User emergency stop");
  }
  else if (input.equalsIgnoreCase("?") || input.equalsIgnoreCase("help")) {
    printHelp();
  }
  else if (input.equalsIgnoreCase("t")) {
    releaseMotorCoast();
    isSweepActive   = false;
    state           = CalibState::MANUAL_ZERO;
    lastManualPrint = 0;
    Serial.println("# MANUAL_ZERO: Motor released (coast). Rotate shaft by hand until tendon is taut.");
    Serial.println("#   -> Send 'z' to zero & stay IDLE, 'zh' to zero & HOLD taut with PID, or 'x' to cancel.");
  }
  else if (input.equalsIgnoreCase("z")) {
    float prevDeg   = getEncoderAngleDeg();
    long prevCounts = getEncoderCounts();
    float prevMM    = angleDegToMm(prevDeg);
    releaseMotorCoast();
    state = CalibState::IDLE;
    isSweepActive = false;
    resetEncoder();
    resetPidState();
    Serial.printf("# ZEROED: Previous offset was %.2f deg (%ld counts, %.3f mm). Encoder reset to 0.00 mm.\n",
                  prevDeg, prevCounts, prevMM);
  }
  else if (input.equalsIgnoreCase("zh")) {
    float prevDeg   = getEncoderAngleDeg();
    long prevCounts = getEncoderCounts();
    float prevMM    = angleDegToMm(prevDeg);
    isSweepActive   = false;
    resetEncoder();
    resetPidState();
    activeTargetMM  = 0.0f;
    setpoint_deg    = 0.0f;
    state           = CalibState::HOLDING;
    Serial.printf("# ZEROED & HOLDING: Previous offset was %.2f deg (%ld counts, %.3f mm). PID holding 0.00 mm.\n",
                  prevDeg, prevCounts, prevMM);
  }
  else if (input.equalsIgnoreCase("r")) {
    HallAccumulator snap;
    for (int i = 0; i < 16; i++) {
      snap.add(readHallOnce());
      delay(3);
    }
    HallReading h = snap.mean();
    float deg = getEncoderAngleDeg();
    Serial.printf("# SNAPSHOT: enc=%.3f mm (%.2f deg) | Bx=%.4f mT, By=%.4f mT, Bz=%.4f mT, |B|=%.4f mT (std=%.4f), T=%.2f C%s\n",
                  angleDegToMm(deg), deg, h.bx_mT, h.by_mT, h.bz_mT, h.bmag_mT,
                  snap.stdBmagApprox(), h.temp_C, h.saturated ? " [SAT!]" : "");
  }
  else if (input.equalsIgnoreCase("h")) {
    startReturnHome();
  }
  else if (input.startsWith("m,") || input.startsWith("M,")) {
    int c1 = input.indexOf(',');
    int c2 = input.indexOf(',', c1 + 1);
    float target = 0.0f;
    pendingMoveDurMs = 0;
    if (c2 > 0) {
      target = input.substring(c1 + 1, c2).toFloat();
      float sec = input.substring(c2 + 1).toFloat();
      if (sec > 0.05f && sec <= 600.0f) {
        pendingMoveDurMs = static_cast<unsigned long>(sec * 1000.0f);
      }
    } else {
      target = input.substring(c1 + 1).toFloat();
    }
    isSweepActive = false;
    isAdHocRecord = false;
    sampleWhileMoving = false;
    if (state == CalibState::IDLE || state == CalibState::MANUAL_ZERO) resetPidState();
    printCsvHeader();
    beginMoveToTarget(target);
  }
  else if (input.startsWith("mv,") || input.startsWith("MV,")) {
    int c1 = input.indexOf(',');
    int c2 = input.indexOf(',', c1 + 1);
    float target = 0.0f;
    float dtSec  = 0.01f;
    if (c2 > 0) {
      target = input.substring(c1 + 1, c2).toFloat();
      float parsedDt = input.substring(c2 + 1).toFloat();
      if (parsedDt >= 0.01f && parsedDt <= 10.0f) {
        dtSec = parsedDt;
      }
    } else {
      target = input.substring(c1 + 1).toFloat();
    }
    isSweepActive        = false;
    isAdHocRecord        = false;
    sampleWhileMoving    = true;
    stepAnySaturated     = false;
    motionSamples        = 0;
    moveSampleIntervalMs = static_cast<unsigned long>(roundf(dtSec * 1000.0f));
    if (moveSampleIntervalMs < PID_INTERVAL_MS) moveSampleIntervalMs = PID_INTERVAL_MS;
    lastMoveSampleTime   = 0;
    if (state == CalibState::IDLE || state == CalibState::MANUAL_ZERO) resetPidState();
    printCsvHeader();
    Serial.printf("# MOVE_SAMPLE -> target=%.2f mm, dt=%.3f s (%lu ms)\n",
                  target, moveSampleIntervalMs / 1000.0f, moveSampleIntervalMs);
    beginMoveToTarget(target);
  }
  else if (input.startsWith("rec,") || input.startsWith("REC,")) {
    float sec = input.substring(4).toFloat();
    if (sec <= 0.05f || sec > 600.0f) {
      Serial.println("# ERROR: Duration must be between 0.1 and 600 seconds (e.g., rec,5)");
    } else {
      unsigned long durMs = static_cast<unsigned long>(sec * 1000.0f);
      printCsvHeader();
      if (state == CalibState::HOLDING || state == CalibState::WAIT_CALIPER) {
        isAdHocRecord     = true;
        returnAfterRecord = state;
        beginSamplingWindow(durMs);
      } else {
        releaseMotorCoast();
        isSweepActive     = false;
        isAdHocRecord     = false;
        stepAnySaturated  = false;
        motionSamples     = 0;
        activeTargetMM    = angleDegToMm(getEncoderAngleDeg());
        caliperMM         = NAN;
        settledFlag       = true;
        sampleStartTime   = millis();
        activeSampleDurMs = durMs;
        prevPidTime       = sampleStartTime;
        state             = CalibState::RECORDING_IDLE;
        Serial.printf("# RECORDING (idle/unpowered) raw MLX90393 data for %.2f s...\n", sec);
      }
    }
  }
  else if (input.startsWith("dur,") || input.startsWith("DUR,")) {
    float sec = input.substring(4).toFloat();
    if (sec >= 0.1f && sec <= 600.0f) {
      defaultSampleDurMs = static_cast<unsigned long>(sec * 1000.0f);
      Serial.printf("# SAMPLE_DURATION = %.2f s per sweep point\n", defaultSampleDurMs / 1000.0f);
    } else {
      Serial.println("# ERROR: Duration must be between 0.1 and 600 seconds (e.g., dur,3)");
    }
  }
  else if (input.equalsIgnoreCase("s") || input.startsWith("s,") || input.startsWith("S,")) {
    float step = DEFAULT_STEP_MM;
    int cyc    = 1;
    int c1     = input.indexOf(',');
    if (c1 > 0) {
      int c2 = input.indexOf(',', c1 + 1);
      if (c2 > 0) {
        step = input.substring(c1 + 1, c2).toFloat();
        cyc  = input.substring(c2 + 1).toInt();
      } else {
        step = input.substring(c1 + 1).toFloat();
      }
    }
    buildAndStartSweep(step, cyc, false);
  }
  else if (input.equalsIgnoreCase("p") || input.startsWith("p,") || input.startsWith("P,")) {
    float step = DEFAULT_STEP_MM;
    int cyc    = 1;
    int c1     = input.indexOf(',');
    if (c1 > 0) {
      int c2 = input.indexOf(',', c1 + 1);
      if (c2 > 0) {
        step = input.substring(c1 + 1, c2).toFloat();
        cyc  = input.substring(c2 + 1).toInt();
      } else {
        step = input.substring(c1 + 1).toFloat();
      }
    }
    buildAndStartSweep(step, cyc, true);
  }
  else if (input.equalsIgnoreCase("n") || input.startsWith("n,") || input.startsWith("N,")) {
    if (state == CalibState::WAIT_CALIPER) {
      unsigned long stepDurMs = 0;
      int c1 = input.indexOf(',');
      if (c1 > 0) {
        int c2 = input.indexOf(',', c1 + 1);
        if (c2 > 0) {
          String mmStr = input.substring(c1 + 1, c2);
          mmStr.trim();
          if (mmStr.length() > 0) caliperMM = mmStr.toFloat();
          float sec = input.substring(c2 + 1).toFloat();
          if (sec > 0.05f && sec <= 600.0f) stepDurMs = static_cast<unsigned long>(sec * 1000.0f);
        } else {
          caliperMM = input.substring(c1 + 1).toFloat();
        }
      }
      isAdHocRecord = false;
      beginSamplingWindow(stepDurMs);
    } else {
      Serial.println("# INFO: 'n' is only used when paused at a step in 'p' mode.");
    }
  }
  else if (input.startsWith("d,") || input.startsWith("D,")) {
    float d = input.substring(2).toFloat();
    if (d > 1.0f && d < 100.0f) {
      pulleyDiamMM = d;
      Serial.printf("# PULLEY_DIAM_MM = %.3f mm (%.3f deg/mm)\n", pulleyDiamMM, 360.0f / (PI * pulleyDiamMM));
    }
  }
  else if (input.startsWith("max,") || input.startsWith("MAX,")) {
    float m = input.substring(4).toFloat();
    if (m > 0.5f && m <= HARD_MAX_TRAVEL_MM) {
      maxTravelMM = m;
      Serial.printf("# MAX_TRAVEL_MM = %.2f mm\n", maxTravelMM);
    }
  }
  else if (input.startsWith("dir,") || input.startsWith("DIR,")) {
    float s = input.substring(4).toFloat();
    pullDirSign = (s < 0.0f) ? -1.0f : 1.0f;
    Serial.printf("# PULL_DIR_SIGN = %.0f\n", pullDirSign);
  }
  else if (input.startsWith("range,") || input.startsWith("RANGE,")) {
    int r = input.substring(6).toInt();
    bool high = (r >= 20);
    if (setHallRange(high)) {
      Serial.printf("# HALL_RANGE = +-%.0f mT\n", getHallFullScaleRangeMT());
    } else {
      Serial.println("# ERROR: Failed to update Hall sensor range");
    }
  }
  else if (input.startsWith("g,") || input.startsWith("G,")) {
    int c1 = input.indexOf(',');
    int c2 = input.indexOf(',', c1 + 1);
    int c3 = input.indexOf(',', c2 + 1);
    if (c1 > 0 && c2 > 0 && c3 > 0) {
      Kp = input.substring(c1 + 1, c2).toFloat();
      Ki = input.substring(c2 + 1, c3).toFloat();
      Kd = input.substring(c3 + 1).toFloat();
      Serial.printf("# GAINS: Kp=%.3f, Ki=%.3f, Kd=%.3f\n", Kp, Ki, Kd);
    }
  }
  else if (input.equalsIgnoreCase("tel") || input.startsWith("tel,") || input.startsWith("TEL,")) {
    int c1 = input.indexOf(',');
    if (c1 > 0) {
      long ms = input.substring(c1 + 1).toInt();
      if (ms >= 10 && ms <= 1000) {
        teleopStreamIntervalMs = static_cast<unsigned long>(ms);
      }
    } else {
      teleopStreamIntervalMs = 20;
    }
    isSweepActive      = false;
    sampleWhileMoving  = false;
    teleopCoast        = false;
    teleopVelDegS      = 0.0f;
    lastTeleopCmdMs    = millis();
    lastTeleopStreamMs = 0;
    float curDeg       = getEncoderAngleDeg();
    setpoint_deg       = curDeg;
    activeTargetMM     = angleDegToMm(curDeg);
    resetPidState();
    state = CalibState::TELEOP;
    Serial.println("TEL_HEADER,ms,counts,target_deg,actual_deg,encoder_mm,vel_deg_s,current_A,pwm,Bx_mT,By_mT,Bz_mT,Bmag_mT,temp_C,saturated,coast");
    Serial.printf("# TELEOP_ACTIVE: stream=%lu ms (%.1f Hz), holding %.2f deg (%.3f mm)\n",
                  teleopStreamIntervalMs, 1000.0f / teleopStreamIntervalMs, setpoint_deg, activeTargetMM);
  }
  else if (input.startsWith("v,") || input.startsWith("V,")) {
    float vel = input.substring(2).toFloat();
    vel = constrain(vel, -TELEOP_MAX_SPEED_DEG_S, TELEOP_MAX_SPEED_DEG_S);
    if (state != CalibState::TELEOP) {
      isSweepActive      = false;
      sampleWhileMoving  = false;
      teleopCoast        = false;
      float curDeg       = getEncoderAngleDeg();
      setpoint_deg       = curDeg;
      activeTargetMM     = angleDegToMm(curDeg);
      resetPidState();
      lastTeleopStreamMs = 0;
      state              = CalibState::TELEOP;
    }
    if (teleopCoast && fabsf(vel) > 0.001f) {
      teleopCoast    = false;
      setpoint_deg   = getEncoderAngleDeg();
      activeTargetMM = angleDegToMm(setpoint_deg);
      resetPidState();
    }
    teleopVelDegS   = vel;
    lastTeleopCmdMs = millis();
  }
  else if (input.startsWith("a,") || input.startsWith("A,")) {
    float deg = input.substring(2).toFloat();
    if (state != CalibState::TELEOP) {
      isSweepActive      = false;
      sampleWhileMoving  = false;
      resetPidState();
      lastTeleopStreamMs = 0;
      state              = CalibState::TELEOP;
    }
    if (teleopCoast) {
      teleopCoast = false;
      resetPidState();
    }
    teleopVelDegS   = 0.0f;
    setpoint_deg    = deg;
    activeTargetMM  = angleDegToMm(setpoint_deg);
    lastTeleopCmdMs = millis();
  }
  else if (input.equalsIgnoreCase("zt")) {
    long prevCounts = getEncoderCounts();
    float prevDeg   = getEncoderAngleDeg();
    resetEncoder();
    resetPidState();
    setpoint_deg    = 0.0f;
    activeTargetMM  = 0.0f;
    teleopVelDegS   = 0.0f;
    lastTeleopCmdMs = millis();
    if (state != CalibState::TELEOP) {
      isSweepActive      = false;
      sampleWhileMoving  = false;
      teleopCoast        = false;
      lastTeleopStreamMs = 0;
      state              = CalibState::TELEOP;
    }
    Serial.printf("# TELEOP_ZEROED: Previous %.2f deg (%ld counts) -> 0.00 deg\n", prevDeg, prevCounts);
  }
  else if (input.startsWith("tc,") || input.startsWith("TC,")) {
    int cMode     = input.substring(3).toInt();
    teleopCoast   = (cMode != 0);
    teleopVelDegS = 0.0f;
    if (teleopCoast) {
      releaseMotorCoast();
      Serial.println("# TELEOP_COAST: Motor released (real-time sensor stream active)");
    } else {
      setpoint_deg   = getEncoderAngleDeg();
      activeTargetMM = angleDegToMm(setpoint_deg);
      resetPidState();
      Serial.printf("# TELEOP_HOLD: PID active at %.2f deg (%.3f mm)\n", setpoint_deg, activeTargetMM);
    }
    if (state != CalibState::TELEOP) {
      isSweepActive      = false;
      sampleWhileMoving  = false;
      lastTeleopStreamMs = 0;
      state              = CalibState::TELEOP;
    }
  }
  else {
    Serial.println("# Unknown command. Send '?' for help.");
  }
}

void handleSerialCommands() {
  static String rxBuffer;
  static bool reserved = false;
  if (!reserved) {
    rxBuffer.reserve(128);
    reserved = true;
  }

  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      rxBuffer.trim();
      if (rxBuffer.length() > 0) {
        processSerialCommand(rxBuffer);
      }
      rxBuffer = "";
    } else if (rxBuffer.length() < 120) {
      rxBuffer += c;
    }
  }
}

// ==========================================
// 5. ARDUINO SETUP & 50 HZ CONTROL LOOP
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("\n# Booting 7Semi MLX90393 Calibration Firmware...");
  initHardware();

  if (!initHallSensor(HALL_DEFAULT_HIGH_RANGE)) {
    Serial.println("# WARNING: MLX90393 init failed! Check SDA=23, SCL=22, 3.3V, GND.");
  }

  printHelp();
}

void loop() {
  handleSerialCommands();

  if (state == CalibState::IDLE) return;

  if (state == CalibState::MANUAL_ZERO) {
    unsigned long now = millis();
    if (now - lastManualPrint >= 200) {
      lastManualPrint = now;
      long counts     = getEncoderCounts();
      float deg       = getEncoderAngleDeg();
      float mm        = angleDegToMm(deg);
      HallReading h   = readHallOnce();
      Serial.printf("# MANUAL_ZERO | deg=%7.2f | counts=%5ld | mm=%6.2f | |B|=%7.4f mT (Bx=%7.4f, By=%7.4f, Bz=%7.4f)\n",
                    deg, counts, mm, h.bmag_mT, h.bx_mT, h.by_mT, h.bz_mT);
    }
    return;
  }

  if (state == CalibState::RECORDING_IDLE) {
    unsigned long now = millis();
    if (now - prevPidTime < PID_INTERVAL_MS) return;
    prevPidTime = now;

    HallReading r = readHallOnce();
    if (r.saturated) stepAnySaturated = true;
    emitRawSampleCsv(motionSamples, getEncoderAngleDeg(), 0.0f, r);
    motionSamples++;

    if ((now - sampleStartTime) >= activeSampleDurMs) {
      if (stepAnySaturated) {
        Serial.println("# WARNING: Hall sensor saturated! Switch to 1x gain ('range,25') or increase magnet gap.");
      }
      Serial.printf("# RECORD_DONE: %d raw samples in %.2f s (motor idle)\n",
                    motionSamples, (now - sampleStartTime) / 1000.0f);
      state = CalibState::IDLE;
    }
    return;
  }

  unsigned long now   = millis();
  unsigned long dt_ms = now - prevPidTime;
  if (dt_ms < PID_INTERVAL_MS) return;

  float dt    = dt_ms / 1000.0f;
  prevPidTime = now;

  // 1. Supervisory Stall / Overcurrent Protection (from Unloaded_PID_Tracking)
  float currentAmps = readCurrentSensor();
  if (fabsf(currentAmps) >= CURRENT_LIMIT_AMPS) {
    stopMotorAndIdle("ERROR: Overcurrent/Stall cutoff (>= 3.0 A)");
    return;
  }

  // 2. Active PID Position Control (holds compliant element against spring restoring force)
  long encCounts   = getEncoderCounts();
  float actual_deg = (static_cast<float>(encCounts) / COUNTS_PER_REV) * 360.0f;

  if (state == CalibState::TELEOP) {
    if (fabsf(teleopVelDegS) > 0.001f && (now - lastTeleopCmdMs) > TELEOP_WATCHDOG_MS) {
      teleopVelDegS = 0.0f;
    }

    int pwmApplied = 0;
    if (teleopCoast) {
      setpoint_deg   = actual_deg;
      activeTargetMM = angleDegToMm(actual_deg);
      e_prev         = 0.0f;
      e_int          = 0.0f;
      releaseMotorCoast();
    } else {
      if (fabsf(teleopVelDegS) > 0.001f) {
        setpoint_deg += teleopVelDegS * dt;
        setpoint_deg = constrain(setpoint_deg,
                                 actual_deg - TELEOP_MAX_LEAD_DEG,
                                 actual_deg + TELEOP_MAX_LEAD_DEG);
      }
      activeTargetMM = angleDegToMm(setpoint_deg);

      float e     = setpoint_deg - actual_deg;
      e_int       = constrain(e_int + (e * dt), -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
      float e_der = (e - e_prev) / dt;
      e_prev      = e;

      float u    = (Kp * e) + (Ki * e_int) + (Kd * e_der);
      pwmApplied = constrain(static_cast<int>(u), -255, 255);
      setMotorPWM(pwmApplied);
    }

    if (lastTeleopStreamMs == 0 || (now - lastTeleopStreamMs) >= teleopStreamIntervalMs) {
      lastTeleopStreamMs = now;
      HallReading r = readHallOnce();
      Serial.printf("TEL,%lu,%ld,%.2f,%.2f,%.3f,%.2f,%.3f,%d,%.4f,%.4f,%.4f,%.4f,%.2f,%d,%d\n",
                    now,
                    encCounts,
                    setpoint_deg,
                    actual_deg,
                    angleDegToMm(actual_deg),
                    teleopVelDegS,
                    currentAmps,
                    pwmApplied,
                    r.bx_mT,
                    r.by_mT,
                    r.bz_mT,
                    r.bmag_mT,
                    r.temp_C,
                    r.saturated ? 1 : 0,
                    teleopCoast ? 1 : 0);
    }
    return;
  }

  float e          = setpoint_deg - actual_deg;

  e_int       = constrain(e_int + (e * dt), -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  float e_der = (e - e_prev) / dt;
  e_prev      = e;

  float u    = (Kp * e) + (Ki * e_int) + (Kd * e_der);
  int pwmOut = static_cast<int>(u);
  if (state == CalibState::RETURNING_HOME) {
    pwmOut = constrain(pwmOut, -RETURN_HOME_PWM_LIMIT, RETURN_HOME_PWM_LIMIT);
  }
  setMotorPWM(pwmOut);

  // 3. Calibration State Transitions
  bool withinTol = (fabsf(e) <= SETTLE_TOLERANCE_DEG);
  if (withinTol) {
    if (!wasInTolerance) {
      wasInTolerance   = true;
      inToleranceSince = now;
    }
  } else {
    wasInTolerance = false;
  }

  if (state == CalibState::SETTLING) {
    if (sampleWhileMoving && (lastMoveSampleTime == 0 || (now - lastMoveSampleTime) >= moveSampleIntervalMs)) {
      lastMoveSampleTime = now;
      HallReading r = readHallOnce();
      if (r.saturated) stepAnySaturated = true;
      emitRawSampleCsv(motionSamples, actual_deg, currentAmps, r);
      motionSamples++;
    }

    bool settledNow = wasInTolerance && ((now - inToleranceSince) >= SETTLE_HOLD_MS);
    bool timedOut   = (now - stepStartTime) >= SETTLE_TIMEOUT_MS;

    if (settledNow || timedOut) {
      settledFlag = settledNow;
      if (sampleWhileMoving) {
        sampleWhileMoving = false;
        if (stepAnySaturated) {
          Serial.println("# WARNING: Hall sensor saturated! Switch to 1x gain ('range,25') or increase magnet gap.");
        }
        state = CalibState::HOLDING;
        Serial.printf("# MOVE_SAMPLE_DONE: %d samples, holding at %.2f mm\n",
                      motionSamples, angleDegToMm(actual_deg));
      } else if (isSweepActive && isPausedSweep) {
        state = CalibState::WAIT_CALIPER;
        Serial.printf("# PAUSED [step %d/%d, %s]: target=%.2f mm, encoder=%.2f mm (%.2f deg).\n",
                      currentWpIdx + 1, numWaypoints, waypoints[currentWpIdx].dirLabel,
                      activeTargetMM, angleDegToMm(actual_deg), actual_deg);
        Serial.println("#   -> Measure travel, REMOVE metallic calipers from magnet, then send 'n' or 'n,<caliper_mm>'");
      } else {
        unsigned long useDur = pendingMoveDurMs;
        pendingMoveDurMs = 0;
        beginSamplingWindow(useDur);
      }
    }
  }
  else if (state == CalibState::SAMPLING) {
    // Stream 1 raw Hall sample per 10 ms PID tick while motor actively holds setpoint
    HallReading r = readHallOnce();
    if (r.saturated) stepAnySaturated = true;
    emitRawSampleCsv(motionSamples, actual_deg, currentAmps, r);
    motionSamples++;

    if ((now - sampleStartTime) >= activeSampleDurMs) {
      advanceAfterSampling(actual_deg);
    }
  }
  else if (state == CalibState::RETURNING_HOME) {
    bool homeSettled = wasInTolerance && ((now - inToleranceSince) >= 300);
    bool homeTimeout = (now - stepStartTime) >= 3000;
    if (homeSettled || homeTimeout) {
      setMotorPWM(0);
      state = CalibState::IDLE;
      Serial.printf("# HOME_COMPLETE: encoder=%.2f mm (%.2f deg), motor released.\n",
                    angleDegToMm(actual_deg), actual_deg);
    }
  }
}
