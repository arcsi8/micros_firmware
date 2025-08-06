#include <AccelStepper.h>

// --- Configuration ---
#define DIR_PIN 4
#define STEP_PIN 3
#define ENDSTOP_PIN 2 // Use an interrupt-capable pin if possible

#define MOTOR_INTERFACE_TYPE 1 // 1 for a standalone driver

// Homing parameters
const long HOMING_SPEED_FAST = 500;  // Steps/sec for the fast seek
const long HOMING_SPEED_SLOW = 50;   // Steps/sec for the slow latch
const long HOMING_BACKOFF_MM = 5;    // How far to back off the switch
const int STEPS_PER_MM = 80;         // Your machine's steps/mm calibration

// --- State Machine Definition ---
enum HomingState {
  IDLE,
  HOMING_FAST_SEEK,
  HOMING_BACK_OFF,
  HOMING_SLOW_LATCH,
  HOMED
};
HomingState homingState = IDLE;

// Create a new instance of the AccelStepper class
AccelStepper stepper = AccelStepper(MOTOR_INTERFACE_TYPE, STEP_PIN, DIR_PIN);

void setup() {
  Serial.begin(115200);
  pinMode(ENDSTOP_PIN, INPUT_PULLUP);

  stepper.setMaxSpeed(1000); // Set a generous max speed

  Serial.println("Modern Stepper Homing Example");
  Serial.println("Send 'H' to begin homing sequence.");
}

void loop() {
  // Always run the stepper motor controller. This is non-blocking.
  if (homingState != HOMED && homingState != IDLE) {
    stepper.run();
  }
  
  // Check for serial command to start homing
  if (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'H' || c == 'h') {
      startHoming();
    }
  }

  // --- The Core State Machine ---
  switch (homingState) {
    case HOMING_FAST_SEEK:
      // If the endstop is hit, move to the next state
      if (digitalRead(ENDSTOP_PIN) == LOW) {
        Serial.println("Phase 1: Fast seek hit endstop.");
        // Stop the motor immediately and prepare for back-off
        stepper.setCurrentPosition(0);
        stepper.moveTo(HOMING_BACKOFF_MM * STEPS_PER_MM);
        homingState = HOMING_BACK_OFF;
      }
      break;

    case HOMING_BACK_OFF:
      // If the motor has finished backing off, move to the next state
      if (stepper.distanceToGo() == 0) {
        Serial.println("Phase 2: Back-off complete.");
        // Set new, slow speed and move towards the endstop again
        stepper.setSpeed(-HOMING_SPEED_SLOW); // Move in the negative direction
        homingState = HOMING_SLOW_LATCH;
      }
      break;

    case HOMING_SLOW_LATCH:
      // If the endstop is hit again, we are homed!
      if (digitalRead(ENDSTOP_PIN) == LOW) {
        Serial.println("Phase 3: Slow latch hit. Homing complete.");
        stepper.stop(); // Stop the motor gently
        stepper.setCurrentPosition(0); // This is our new, accurate ZERO
        homingState = HOMED;
        Serial.println("System is HOMED. Ready for commands.");
      }
      break;
    
    case HOMED:
    case IDLE:
      // Do nothing, wait for commands
      break;
  }
}

// Function to kick off the homing sequence
void startHoming() {
  Serial.println("Homing sequence started...");
  
  // Set the motor to move towards the endstop (negative direction)
  // We set a very large negative number as the target. The endstop will stop it.
  stepper.setSpeed(-HOMING_SPEED_FAST);
  stepper.moveTo(-999999); 
  
  homingState = HOMING_FAST_SEEK;
}