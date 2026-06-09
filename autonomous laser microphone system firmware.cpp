//AUTHORS: Rijad Gadžo and Roman Mehić
#include <Arduino.h>
#include <HardwareSerial.h>
#include <driver/dac.h>
#include <soc/rtc_cntl_reg.h>

// ==========================================
// PIN CONFIGURATIONS & DEFINITIONS
// ==========================================

// Motor Driver Pins (TMC2209)
#define PAN_STEP_PIN      16
#define PAN_DIR_PIN       19
#define TILT_STEP_PIN     17
#define TILT_DIR_PIN      18
#define MOTOR_EN_PIN      2  // Shared low-active enable

// Optocoupled UART for TMC2209
#define TMC_RX_PIN        34
#define TMC_TX_PIN        35

// Photodiode Array Pins (2x4 Matrix Architecture)
// Rows: Top (A), Bottom (B) | Columns: 1 to 4
const int receiverArray[2][4] = {
    {36, 39, 34, 35}, // Row A (Top):    Sensors 1, 2, 3, 4 (ADC1)
    {32, 33, 25, 26}  // Row B (Bottom): Sensors 5, 6, 7, 8 (Note: GPIO25 is shared with DAC, use external mux or separate ADC if AUX is active simultaneous, or assign to free ADC1 pins 36/39/32/33/34/35)
};

// Alternative assignment if GPIO25/26 are isolated for pure high-speed Audio DAC
#define AUDIO_IN_PIN      36 // Dedicated photodiode junction for audio extraction
#define AUDIO_DAC_CHANNEL DAC_CHANNEL_1 // GPIO25 for 3.5mm AUX Out

// System Calibration Parameters
#define STEP_DELAY_US     800   // Homing speed delay
#define TRACK_DELAY_US    400   // Operational tracking delay
#define MAX_PAN_STEPS     2000  // Physical limits of the mechanical gimbal
#define MAX_TILT_STEPS    1000

// ==========================================
// GLOBAL STATE VARIABLES
// ==========================================
long currentPanPos = 0;
long currentTiltPos = 0;
bool systemCalibrated = false;

// Audio Buffer and Filter Variables
#define AUDIO_BUFFER_SIZE 256
#define FILTER_TAP_NUM    8
uint8_t audioBuffer[AUDIO_BUFFER_SIZE];
volatile uint16_t bufferHead = 0;
volatile uint16_t bufferTail = 0;

// Moving average history for denoising
int filterHistory[FILTER_TAP_NUM] = {0};
int filterIndex = 0;

// Hardware Timer for Audio Sampling
hw_timer_t * audioTimer = NULL;

// ==========================================
// LOW-LEVEL MOTOR CONTROL FUNCTIONS
// ==========================================

void stepMotor(int stepPin, int dirPin, bool direction, int delayUs) {
    digitalWrite(dirPin, direction ? HIGH : LOW);
    delayMicroseconds(5);
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(delayUs);
    digitalWrite(stepPin, LOW);
    delayMicroseconds(delayUs);
}

// Sensorless Homing Mode via TMC2209 StallGuard simulation/Current Monitoring
void calibrateGimbal() {
    Serial.println("[INIT] Starting Sensorless Homing & Calibration Routine...");

    digitalWrite(MOTOR_EN_PIN, LOW); // Enable drivers

    // 1. Home Pan Axis (Move Counter-Clockwise until mechanical limit is reached)
    Serial.println("[CALIBR] Homing Pan Axis...");
    // In actual stallguard implementation, you check the DIAG pin.
    // Here we simulate the physical homing sequence to hard stop:
    for (int i = 0; i < MAX_PAN_STEPS; i++) {
        stepMotor(PAN_STEP_PIN, PAN_DIR_PIN, false, STEP_DELAY_US);
        // If DIAG pin goes HIGH, break out of loop
        delay(2);
    }
    currentPanPos = 0; // Set zero position
    Serial.println("[CALIBR] Pan Axis Zero Point Established.");

    // 2. Home Tilt Axis (Move Down until mechanical limit is reached)
    Serial.println("[CALIBR] Homing Tilt Axis...");
    for (int i = 0; i < MAX_TILT_STEPS; i++) {
        stepMotor(TILT_STEP_PIN, TILT_DIR_PIN, false, STEP_DELAY_US);
        delay(2);
    }
    currentTiltPos = 0; // Set zero position
    Serial.println("[CALIBR] Tilt Axis Zero Point Established.");

    // Move to central starting coordinate
    Serial.println("[CALIBR] Moving Gimbal to Center Target Coordinates...");
    for(int i = 0; i < (MAX_PAN_STEPS / 4); i++) {
        stepMotor(PAN_STEP_PIN, PAN_DIR_PIN, true, STEP_DELAY_US);
        currentPanPos++;
    }
    for(int i = 0; i < (MAX_TILT_STEPS / 4); i++) {
        stepMotor(TILT_STEP_PIN, TILT_DIR_PIN, true, STEP_DELAY_US);
        currentTiltPos++;
    }

    systemCalibrated = true;
    Serial.println("[READY] Calibration Complete. Optical tracking online.");
}

// ==========================================
// ACQUISITION AND SWEEP ALGORITHM
// ==========================================

// Dynamic search pattern to intercept the reflected beam on the receiver matrix
bool executingSweepPattern() {
    Serial.println("[SEARCH] Target lost. Executing geometric sweep pattern...");

    int sweepRangeX = 100;
    int sweepRangeY = 50;
    int stepDelta = 5;

    // Spiral expansion pattern to quickly find the optical spot
    for (int radius = stepDelta; radius < sweepRangeX; radius += stepDelta) {
        // Sweep Pan Right
        for (int i = 0; i < radius; i++) {
            stepMotor(PAN_STEP_PIN, PAN_DIR_PIN, true, TRACK_DELAY_US);
            currentPanPos++;
            if (analogRead(AUDIO_IN_PIN) > 500) return true; // Threshold met
        }
        // Sweep Tilt Up
        for (int i = 0; i < (radius / 2); i++) {
            stepMotor(TILT_STEP_PIN, TILT_DIR_PIN, true, TRACK_DELAY_US);
            currentTiltPos++;
            if (analogRead(AUDIO_IN_PIN) > 500) return true;
        }
        // Sweep Pan Left
        for (int i = 0; i < radius; i++) {
            stepMotor(PAN_STEP_PIN, PAN_DIR_PIN, false, TRACK_DELAY_US);
            currentPanPos--;
            if (analogRead(AUDIO_IN_PIN) > 500) return true;
        }
        // Sweep Tilt Down
        for (int i = 0; i < (radius / 2); i++) {
            stepMotor(TILT_STEP_PIN, TILT_DIR_PIN, false, TRACK_DELAY_US);
            currentTiltPos--;
            if (analogRead(AUDIO_IN_PIN) > 500) return true;
        }
    }
    return false; // Beam not found in this pass
}

// ==========================================
// CLOSED-LOOP TRACKING FEEDBACK
// ==========================================

void processTrackingFeedback() {
    int intensityTop = 0;
    int intensityBottom = 0;
    int intensityLeft = 0;
    int intensityRight = 0;

    // Read the 2x4 Photodiode Matrix
    // Top Row processing (Row A)
    for(int col = 0; col < 4; col++) {
        int val = analogRead(receiverArray[0][col]);
        intensityTop += val;
        if(col < 2) intensityLeft += val;
        else intensityRight += val;
    }

    // Bottom Row processing (Row B)
    for(int col = 0; col < 4; col++) {
        int val = analogRead(receiverArray[1][col]);
        intensityBottom += val;
        if(col < 2) intensityLeft += val;
        else intensityRight += val;
    }

    int totalIntensity = intensityTop + intensityBottom;
    int deadZoneThreshold = 150; // Prevention of jitter

    // If signal strength drops critically lower than structural parameters, re-acquire
    if (totalIntensity < 400) {
        executingSweepPattern();
        return;
    }

    // Calculate error vectors between spatial zones
    int verticalError = intensityTop - intensityBottom;
    int horizontalError = intensityLeft - intensityRight;

    // Correct Pan Axis (Horizontal Alignment)
    if (abs(horizontalError) > deadZoneThreshold) {
        if (horizontalError > 0) {
            stepMotor(PAN_STEP_PIN, PAN_DIR_PIN, false, TRACK_DELAY_US);
            currentPanPos--;
        } else {
            stepMotor(PAN_STEP_PIN, PAN_DIR_PIN, true, TRACK_DELAY_US);
            currentPanPos++;
        }
    }

    // Correct Tilt Axis (Vertical Alignment)
    if (abs(verticalError) > deadZoneThreshold) {
        if (verticalError > 0) {
            stepMotor(TILT_STEP_PIN, TILT_DIR_PIN, true, TRACK_DELAY_US);
            currentTiltPos++;
        } else {
            stepMotor(TILT_STEP_PIN, TILT_DIR_PIN, false, TRACK_DELAY_US);
            currentTiltPos--;
        }
    }
}

// ==========================================
// REAL-TIME AUDIO PROCESSING & DENOISING
// ==========================================

// Inline Digital Signal Conditioner (Low Pass / Moving Average De-noising)
uint8_t applyDenoisingFilter(int rawSample) {
    // High-pass DC offset elimination
    static int lastRaw = 0;
    static int filteredDC = 0;
    filteredDC = rawSample - lastRaw + (0.95 * filteredDC);
    lastRaw = rawSample;

    // Standard Moving Average Smoothing (Low pass mitigation of high-frequency white noise)
    filterHistory[filterIndex] = filteredDC;
    filterIndex = (filterIndex + 1) % FILTER_TAP_NUM;

    long sum = 0;
    for (int i = 0; i < FILTER_TAP_NUM; i++) {
        sum += filterHistory[i];
    }

    int average = sum / FILTER_TAP_NUM;

    // Scale and compress the 12-bit ADC reading down to 8-bit output format for internal DAC
    int outputSample = (average + 2048) >> 4;
    if (outputSample > 255) outputSample = 255;
    if (outputSample < 0) outputSample = 0;

    return (uint8_t)outputSample;
}

// Hardware Timer Interrupt Service Routine (ISR) running at 8kHz sampling rate
void IRAM_ATTR onAudioSampleTimer() {
    // Read acoustic modulation from laser receiver junction
    int rawSignal = adcEndConversion(AUDIO_IN_PIN);

    // Process signal instantly using the DSP filter
    uint8_t cleanSample = applyDenoisingFilter(rawSignal);

    // Direct low latency stream to standard 3.5mm AUX Conditioning circuit via internal DAC
    dac_output_voltage(AUDIO_DAC_CHANNEL, cleanSample);
}

// ==========================================
// CORE FIRMWARE EXECUTION
// ==========================================

void setup() {
    Serial.begin(115200);

    // Establish Hardware Pin Directions
    pinMode(PAN_STEP_PIN, OUTPUT);
    pinMode(PAN_DIR_PIN, OUTPUT);
    pinMode(TILT_STEP_PIN, OUTPUT);
    pinMode(TILT_DIR_PIN, OUTPUT);
    pinMode(MOTOR_EN_PIN, OUTPUT);

    digitalWrite(MOTOR_EN_PIN, HIGH); // Start with motors disabled during boot

    // Configure internal DAC for AUX transmission
    dac_output_enable(AUDIO_DAC_CHANNEL);

    // Run the startup sequence
    calibrateGimbal();

    // Initialize Timer for clean 8000Hz continuous audio acquisition
    audioTimer = timerBegin(0, 80, true); // Timer 0, Pre-scaler 80 (1 MHz base clock)
    timerAttachInterrupt(audioTimer, &onAudioSampleTimer, true);
    timerAlarmWrite(audioTimer, 125, true); // 125 microseconds = 8000 Hz sample rate
    timerAlarmEnable(audioTimer);

    Serial.println("[SYSTEM] Main operational cycle active.");
}

void loop() {
    if (systemCalibrated) {
        // Actively align matrix to tracking reflections
        processTrackingFeedback();
    }

    // Yield to avoid watchdog timeout triggers
    delay(1);
}
