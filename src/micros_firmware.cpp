// Arduino Stepper Motor and Endstop Control via Serial Interface
// Designed for Arduino Mega 2560 or compatible boards.

// Include the AccelStepper library for advanced stepper control
#include <AccelStepper.h>

// --- Stepper Motor Pin Definitions ---
// Define pins for X, Y, Z motors (Step, Direction, Enable)
// PWM pins are digital pins with PWM capability.
// Note: Enable pin is active LOW (LOW to enable, HIGH to disable)

//microscope lighting
#define CAM_LIGHT_1A   12 //PWM 12
#define CAM_LIGHT_10MA 11 //PWM 11


// X Motor
#define X_STEP_PIN    9   // PWM9
#define X_DIR_PIN     10  // PWM10
#define X_ENABLE_PIN  8   // PWM8
// Diag pin (A15) is typically for TMC drivers' stall detection, not directly used for basic control here.

// Y Motor
#define Y_STEP_PIN    6   // PWM6
#define Y_DIR_PIN     7   // PWM7
#define Y_ENABLE_PIN  5   // PWM5
// Diag pin (A14)

// Z Motor
#define Z_STEP_PIN    3   // PWM3
#define Z_DIR_PIN     4   // PWM4
#define Z_ENABLE_PIN  2   // PWM2
// Diag pin (A13)

// --- Endstop Pin Definitions ---
// Assuming "Switch" type endstops with pullup resistors installed on the board.
// This means the switch connects the pin to GND when triggered, so it reads LOW when hit.
const int A_ENDSTOP_PIN = 22; //optical 1 X
const int B_ENDSTOP_PIN = 23; //optical 2 X
const int C_ENDSTOP_PIN = 24; //Y left ENST
const int D_ENDSTOP_PIN = 25; //Y right ENST
const int E_ENDSTOP_PIN = 26; //Z downside
const int F_ENDSTOP_PIN = 27; //Z upside

bool A_ENST_STATE = false;
bool B_ENST_STATE = false;
bool C_ENST_STATE = false;
bool D_ENST_STATE = false;
bool E_ENST_STATE = false;
bool F_ENST_STATE = false;

bool A_ENST_STATE_MEM = false;
bool B_ENST_STATE_MEM = false;
bool C_ENST_STATE_MEM = false;
bool D_ENST_STATE_MEM = false;
bool E_ENST_STATE_MEM = false;
bool F_ENST_STATE_MEM = false;

// Define the state of the endstop when it is triggered (LOW for normally open switches with pull-up)
#define ENDSTOP_HIT_STATE LOW




// --- Stepper Motor Objects ---
// AccelStepper(mode, pin1, pin2, pin3, pin4)
// mode: 1 for Driver (STEP/DIR), 2 for 2-wire, 4 for 4-wire, etc.
// For A4988/DRV8825 drivers, use AccelStepper::DRIVER (mode 1)
AccelStepper stepperX(AccelStepper::DRIVER, X_STEP_PIN, X_DIR_PIN);
AccelStepper stepperY(AccelStepper::DRIVER, Y_STEP_PIN, Y_DIR_PIN);
AccelStepper stepperZ(AccelStepper::DRIVER, Z_STEP_PIN, Z_DIR_PIN);

// --- Stepper Motor Parameters (Adjust as needed) ---
const float DEFAULT_MAX_SPEED = 1000.0;     // steps/second
const float DEFAULT_ACCELERATION = 500.0;   // steps/second^2
const float HOMING_SPEED = 200;             // Speed for homing routine
const float HOMING_SPEED_SEEK = 400;           
const int HOMING_BACKOFF_STEPS = 500;        // Steps to move off endstop after homing
const int MAX_HOMING_TRAVEL = 20000;        // Max steps to search for endstop during homing


const int Z_MAX_TRAVEL_DISTANCE = 4400; //manually measured

// --- Global Variables ---
String serialCommand = ""; // String to hold incoming serial data
bool motorsEnabled = false; // Track motor enable state
//Testing variables
bool TEST_ENST = false; //Is ENST test in progress?

bool initial_homing = true; //used for debug initial homing sequence

//float position_x = 0.0;
//float position_y = 0.0;
//float position_z = 0.0;


enum HomingState {
  IDLE,
  HOMING_FAST_SEEK,
  HOMING_BACK_OFF,
  HOMING_SLOW_LATCH,
  HOMED
};

// --- Function Prototypes ---
void setMotorEnabled(bool enable);
void homeMotor(AccelStepper& stepper, int endstopPin, char axisChar);
void printEndstopStatus();
void processCommand(String command);
void testENST();
void stateMachineHoming(AccelStepper& stepper, HomingState& state, int enstpin1, int enstpin2,int hitState);
void moveStepperinf(AccelStepper& stepper, HomingState& state);


HomingState homingStateY = IDLE;
HomingState homingStateX = IDLE;
HomingState homingStateZ = IDLE;
bool homingY = false;
bool homingX = false;
bool homingZ = false;

/////////////////////////////////////////////////////////////////////////////////////
//                                                                                 //
/////////////////////////////////////////////////////////////////////////////////////
void setup() {
  Serial.begin(115200); // Initialize serial communication at 115200 baud
  while (!Serial); // Wait for serial port to connect (for Leonardo/Micro)
  Serial.println("Arduino Stepper Control Ready!");
  Serial.println("Enter commands: M <axis> <steps>, H <axis>, S, E, D, SS <axis> <speed>, SA <axis> <accel>");

  // Initialize Enable pins as OUTPUT and set HIGH (disabled by default)
  pinMode(X_ENABLE_PIN, OUTPUT);
  pinMode(Y_ENABLE_PIN, OUTPUT);
  pinMode(Z_ENABLE_PIN, OUTPUT);
  digitalWrite(X_ENABLE_PIN, HIGH); // Disable X
  digitalWrite(Y_ENABLE_PIN, HIGH); // Disable Y
  digitalWrite(Z_ENABLE_PIN, HIGH); // Disable Z

  // Initialize Endstop pins as INPUT_PULLUP
  // (Assuming external pull-up on board, so internal pullup is not strictly needed but safe)
  pinMode(A_ENDSTOP_PIN, INPUT_PULLUP);
  pinMode(B_ENDSTOP_PIN, INPUT_PULLUP);
  pinMode(C_ENDSTOP_PIN, INPUT_PULLUP);
  pinMode(D_ENDSTOP_PIN, INPUT_PULLUP);
  pinMode(E_ENDSTOP_PIN, INPUT_PULLUP);
  pinMode(F_ENDSTOP_PIN, INPUT_PULLUP);
  
  A_ENST_STATE_MEM = digitalRead(A_ENDSTOP_PIN);
  B_ENST_STATE_MEM = digitalRead(B_ENDSTOP_PIN);
  C_ENST_STATE_MEM = digitalRead(C_ENDSTOP_PIN);
  D_ENST_STATE_MEM = digitalRead(D_ENDSTOP_PIN);
  E_ENST_STATE_MEM = digitalRead(E_ENDSTOP_PIN);
  F_ENST_STATE_MEM = digitalRead(F_ENDSTOP_PIN);

  Serial.println("state test...");
  Serial.println("Buffer:");
  Serial.println(A_ENST_STATE);
  Serial.println(B_ENST_STATE);
  Serial.println(C_ENST_STATE);
  Serial.println(D_ENST_STATE);
  Serial.println(E_ENST_STATE);
  Serial.println(F_ENST_STATE);
  Serial.println("MEM:");
  Serial.println(A_ENST_STATE_MEM);
  Serial.println(B_ENST_STATE_MEM);
  Serial.println(C_ENST_STATE_MEM);
  Serial.println(D_ENST_STATE_MEM);
  Serial.println(E_ENST_STATE_MEM);
  Serial.println(F_ENST_STATE_MEM);


  //set camera lighting as output
  pinMode(CAM_LIGHT_1A,OUTPUT);
  pinMode(CAM_LIGHT_10MA,OUTPUT);
   
  // Set initial motor parameters
  stepperX.setMaxSpeed(DEFAULT_MAX_SPEED);
  stepperX.setAcceleration(DEFAULT_ACCELERATION);
  stepperY.setMaxSpeed(DEFAULT_MAX_SPEED);
  stepperY.setAcceleration(DEFAULT_ACCELERATION);
  stepperZ.setMaxSpeed(DEFAULT_MAX_SPEED);
  stepperZ.setAcceleration(DEFAULT_ACCELERATION);


 

  

  
  stepperZ.setPinsInverted(true, false, false);

  // Enable motors by default (or wait for 'E' command)
  setMotorEnabled(true);

  Serial.println("Current position:");
  Serial.print("X: "); Serial.print(stepperX.currentPosition());
  Serial.print("Y: "); Serial.print(stepperY.currentPosition());

  //Serial.println("initial homing sequence started...");
  //moveStepperinf(stepperY,homingStateY);
  //moveStepperinf(stepperX,homingStateX); //start homing y
  //homingY=true;
  //homingX=true;
}

void loop() {




  // Run the stepper motors (must be called continuously)
  stepperX.run();
  stepperY.run();
  stepperZ.run();

  A_ENST_STATE = digitalRead(A_ENDSTOP_PIN);
  B_ENST_STATE = digitalRead(B_ENDSTOP_PIN);
  C_ENST_STATE = digitalRead(C_ENDSTOP_PIN);
  D_ENST_STATE = digitalRead(D_ENDSTOP_PIN);
  E_ENST_STATE = digitalRead(E_ENDSTOP_PIN);
  F_ENST_STATE = digitalRead(F_ENDSTOP_PIN);

  analogWrite(CAM_LIGHT_1A, 255);
  //analogWrite(CAM_LIGHT_10MA, 255);


  // Read incoming serial data
  while (Serial.available()) {
    char inChar = Serial.read();
    if (inChar == '\n' || inChar == '\r') { // Command ends with newline or carriage return
      if (serialCommand.length() > 0) {
        processCommand(serialCommand);
        serialCommand = ""; // Clear the command buffer
      }
    } else {
      serialCommand += inChar; // Append character to command
    }
  }


  if (TEST_ENST)
  {
    testENST();
  }
  

  //if(homingY){
 //   stateMachineHoming(stepperY,homingStateY,C_ENDSTOP_PIN,D_ENDSTOP_PIN,'Y',LOW);
  //}
  //if (homingX)
  //{
   // stateMachineHoming(stepperX,homingStateX,A_ENDSTOP_PIN,B_ENDSTOP_PIN,'X',HIGH);
    //Serial.println(digitalRead(A_ENDSTOP_PIN));
    //Serial.println(digitalRead(B_ENDSTOP_PIN));
 // }
  if (homingZ)
  {
    stateMachineHoming(stepperZ,homingStateZ,E_ENDSTOP_PIN,F_ENDSTOP_PIN,'Z',LOW);
  }
  
  
}

void stateMachineHoming(AccelStepper& stepper, HomingState& state, int enstpin1,int enstpin2,char axis,int hitState){
   switch (state) {
    case HOMING_FAST_SEEK:
      // If the endstop is hit, move to the next state
      if (digitalRead(enstpin1) == hitState || digitalRead(enstpin2) == hitState) {
        Serial.println("Phase 1: Fast seek hit endstop.");
        // Stop the motor immediately and prepare for back-off
        stepper.setCurrentPosition(0);
       
        stepper.moveTo(HOMING_BACKOFF_STEPS);
    
        state = HOMING_BACK_OFF;
      }
      break;

    case HOMING_BACK_OFF:
      
      // If the motor has finished backing off, move to the next state
      if (stepper.distanceToGo() == 0) {
        Serial.println("Phase 2: Back-off complete.");
        // Set new, slow speed and move towards the endstop again
        stepper.setMaxSpeed(HOMING_SPEED);
        
        
        stepper.moveTo(-(HOMING_BACKOFF_STEPS+100)); // Move in the negative direction
      
    
         
        state = HOMING_SLOW_LATCH;
      }
      break;

    case HOMING_SLOW_LATCH:
      // If the endstop is hit again, we are homed!
      if (digitalRead(enstpin1) == hitState  || digitalRead(enstpin2) == hitState) {
        Serial.println("Phase 3: Slow latch hit. Homing complete.");
        stepper.stop(); // Stop the motor gently
        stepper.setCurrentPosition(0); // This is our new, accurate ZERO
        state = HOMED;
      }
      break;
    
    case HOMED:
      Serial.println("axis is HOMED. Ready for commands.");
      
      //alternative: pass the bool object and change it
      if (axis == 'Y'){
         homingY = false;
      }else if (axis == 'X'){
         homingX = false;
      }else{
        homingZ = false;
      }
      stepper.stop();
      stepper.setCurrentPosition(0);
      break;
    case IDLE:
      // Do nothing, wait for commands
      break;
  }
}

void moveStepperinf(AccelStepper& stepper, HomingState& state){
  
   if (state == IDLE || state == HOMED) {
      Serial.println("Starting Y-axis homing sequence...");
  // Set the motor to move towards the endstop (negative direction)
  // We set a very large negative number as the target. The endstop will stop it.
      stepper.setMaxSpeed(HOMING_SPEED_SEEK);
      
      
      stepper.moveTo(-MAX_HOMING_TRAVEL); 
      
      
  
      state = HOMING_FAST_SEEK;
   }else{
      Serial.println("homing is in progress");
   }
};




void write_pos(){
  Serial.println("X Y Z");
  Serial.print(stepperX.currentPosition()); Serial.print(" ");
  Serial.print(stepperY.currentPosition()); Serial.print(" ");
  Serial.print(stepperZ.currentPosition());
};




/**
 * @brief Enables or disables all stepper motors.
 * @param enable true to enable, false to disable.
 */
void setMotorEnabled(bool enable) {
  if (enable) {
    digitalWrite(X_ENABLE_PIN, LOW); // LOW to enable
    digitalWrite(Y_ENABLE_PIN, LOW);
    digitalWrite(Z_ENABLE_PIN, LOW);
    motorsEnabled = true;
    Serial.println("Motors Enabled.");
  } else {
    digitalWrite(X_ENABLE_PIN, HIGH); // HIGH to disable
    digitalWrite(Y_ENABLE_PIN, HIGH);
    digitalWrite(Z_ENABLE_PIN, HIGH);
    motorsEnabled = false;
    Serial.println("Motors Disabled.");
  }
}

/**
 * @brief Homes a specific stepper motor using its endstop.
 * @param stepper The AccelStepper object for the motor.
 * @param endstopPin The digital pin connected to the endstop.
 * @param axisChar The character representing the axis (e.g., 'X', 'Y', 'Z').
 */
void homeMotor(AccelStepper& stepper, int endstopPin, char axisChar) {
  if (!motorsEnabled) {
    Serial.print("Cannot home "); Serial.print(axisChar); Serial.println(": Motors are disabled. Enable them first (E).");
    return;
  }

  Serial.print("Homing "); Serial.print(axisChar); Serial.println(" axis...");

  // Set homing speed (negative direction to move towards endstop)
  stepper.setSpeed(-HOMING_SPEED);
  stepper.setAcceleration(DEFAULT_ACCELERATION); // Use default acceleration for homing

  // Move until endstop is hit or max travel reached
  long initialPosition = stepper.currentPosition();
  long targetPosition = initialPosition - MAX_HOMING_TRAVEL; // Move far enough to hit endstop

  stepper.moveTo(targetPosition);

  bool endstopHit = false;
  while (stepper.distanceToGo() != 0 && !endstopHit) {
    stepper.runSpeedToPosition(); // Run the stepper
    if (digitalRead(endstopPin) == ENDSTOP_HIT_STATE) {
      endstopHit = true;
      Serial.print(axisChar); Serial.println(" endstop hit!");
    }
    yield(); // Allow other tasks (like serial reading) to run
  }

  if (!endstopHit) {
    Serial.print("Warning: "); Serial.print(axisChar); Serial.println(" endstop not hit within max travel.");
    stepper.stop(); // Stop the motor if endstop not found
  }

  // Back off from the endstop
  Serial.print("Backing off "); Serial.print(axisChar); Serial.println(" endstop...");
  stepper.moveTo(stepper.currentPosition() + HOMING_BACKOFF_STEPS);
  stepper.setSpeed(HOMING_SPEED); // Use positive speed for backing off
  while (stepper.distanceToGo() != 0) {
    stepper.runSpeedToPosition();
    yield();
  }

  // Set current position as 0 (or desired home offset)
  stepper.setCurrentPosition(0);
  Serial.print(axisChar); Serial.println(" axis homed to 0.");
}

/**
 * @brief Prints the current status of all endstops.
 */
/* void printEndstopStatus() {
  Serial.println("--- Endstop Status ---");
  Serial.print("ENST1 (X): "); Serial.println(digitalRead(ENDSTOP_X_PIN) == ENDSTOP_HIT_STATE ? "TRIGGERED" : "OPEN");
  Serial.print("ENST2 (Y): "); Serial.println(digitalRead(ENDSTOP_Y_PIN) == ENDSTOP_HIT_STATE ? "TRIGGERED" : "OPEN");
  Serial.print("ENST3 (Z): "); Serial.println(digitalRead(ENDSTOP_Z_PIN) == ENDSTOP_HIT_STATE ? "TRIGGERED" : "OPEN");
  Serial.print("ENST4: "); Serial.println(digitalRead(ENDSTOP_4_PIN) == ENDSTOP_HIT_STATE ? "TRIGGERED" : "OPEN");
  Serial.print("ENST5: "); Serial.println(digitalRead(ENDSTOP_5_PIN) == ENDSTOP_HIT_STATE ? "TRIGGERED" : "OPEN");
  Serial.print("ENST6: "); Serial.println(digitalRead(ENDSTOP_6_PIN) == ENDSTOP_HIT_STATE ? "TRIGGERED" : "OPEN");
  Serial.println("----------------------");
} */

/**
 * @brief Processes the received serial command.
 * @param command The command string to process.
 */

void testENST(){
  

  if (A_ENST_STATE != A_ENST_STATE_MEM){
    if (A_ENST_STATE == HIGH){
      Serial.println("A is triggered");
    }else{
      Serial.println("A is released");
    }
    A_ENST_STATE_MEM = A_ENST_STATE;

    delay(50);
  }


    if (B_ENST_STATE != B_ENST_STATE_MEM){
    if (B_ENST_STATE == HIGH){
      Serial.println("B is triggered ");
    }else{
      Serial.println("B is released ");
    }
    B_ENST_STATE_MEM = B_ENST_STATE;

    delay(50);
  }


    if (C_ENST_STATE != C_ENST_STATE_MEM){
    if (C_ENST_STATE == LOW){
      Serial.println("C is triggered");
    }else{
      Serial.println("C is released");
    }
    C_ENST_STATE_MEM = C_ENST_STATE;

    delay(50);
  }

   if (D_ENST_STATE != D_ENST_STATE_MEM){
    if (D_ENST_STATE == LOW){
      Serial.println("D is triggered");
    }else{
      Serial.println("D is released");
    }
    D_ENST_STATE_MEM = D_ENST_STATE;

    delay(50);
  }


   if (E_ENST_STATE != E_ENST_STATE_MEM){
    if (E_ENST_STATE == LOW){
      Serial.println("E is triggered");
    }else{
      Serial.println("E is released");
    }
    E_ENST_STATE_MEM = E_ENST_STATE;

    delay(50);
  }


   if (F_ENST_STATE != F_ENST_STATE_MEM){
    if (F_ENST_STATE == LOW){
      Serial.println("F is triggered");
    }else{
      Serial.println("F is released");
    }
    F_ENST_STATE_MEM = F_ENST_STATE;

    delay(50);
  }

}



void processCommand(String command) {
  command.trim(); // Remove leading/trailing whitespace
  command.toUpperCase(); // Convert to uppercase for case-insensitive comparison

  Serial.print("Processing command: ");
  Serial.println(command);

  
  if (command.startsWith("M ")) { // Move command: M <axis> <steps>
    char axis = command.charAt(2);
    long steps = command.substring(4).toInt();
    
    if (!motorsEnabled) {
      Serial.println("Motors are disabled. Enable them first (E).");
      return;
    }

    if (axis == 'X') {
      stepperX.moveTo(stepperX.currentPosition() + steps);
      Serial.print("Moving X by "); Serial.print(steps); Serial.println(" steps.");
    } else if (axis == 'Y') {
      stepperY.moveTo(stepperY.currentPosition() + steps);
      Serial.println(stepperY.currentPosition() + steps);
      Serial.print("Moving Y by "); Serial.print(steps); Serial.println(" steps.");
    } else if (axis == 'Z') {
      stepperZ.moveTo(stepperZ.currentPosition() + steps);
      Serial.print("Moving Z by "); Serial.print(steps); Serial.println(" steps.");
    } else {
      Serial.println("Invalid axis for M command. Use X, Y, or Z.");
    }
  } else if (command.startsWith("H ")) { // Home command: H <axis>
    char axis = command.charAt(2);
    if (axis == 'X') {
      //homeMotor(stepperX, ENDSTOP_X_PIN, 'X');
    } else if (axis == 'Y') {
      //homeMotor(stepperY, ENDSTOP_Y_PIN, 'Y');
    } else if (axis == 'Z') {
     // homeMotor(stepperZ, ENDSTOP_Z_PIN, 'Z');
    } else {
      Serial.println("Invalid axis for H command. Use X, Y, or Z.");
    }
  } else if (command == "S") { // Status command
    //printEndstopStatus();
  } else if (command == "E") { // Enable motors
    setMotorEnabled(true);
  } else if (command == "D") { // Disable motors
    setMotorEnabled(false);
  } else if (command.startsWith("SS ")) { // Set Speed command: SS <axis> <speed>
    char axis = command.charAt(3);
    float speed = command.substring(5).toFloat();
    if (speed <= 0) {
      Serial.println("Speed must be positive.");
      return;
    }
    if (axis == 'X') {
      stepperX.setMaxSpeed(speed);
      Serial.print("Set X max speed to "); Serial.print(speed); Serial.println(" steps/s.");
    } else if (axis == 'Y') {
      stepperY.setMaxSpeed(speed);
      Serial.print("Set Y max speed to "); Serial.print(speed); Serial.println(" steps/s.");
    } else if (axis == 'Z') {
      stepperZ.setMaxSpeed(speed);
      Serial.print("Set Z max speed to "); Serial.print(speed); Serial.println(" steps/s.");
    } else {
      Serial.println("Invalid axis for SS command. Use X, Y, or Z.");
    }
  } else if (command.startsWith("SA ")) { // Set Acceleration command: SA <axis> <accel>
    char axis = command.charAt(3);
    float accel = command.substring(5).toFloat();
    if (accel <= 0) {
      Serial.println("Acceleration must be positive.");
      return;
    }
    if (axis == 'X') {
      stepperX.setAcceleration(accel);
      Serial.print("Set X acceleration to "); Serial.print(accel); Serial.println(" steps/s^2.");
    } else if (axis == 'Y') {
      stepperY.setAcceleration(accel);
      Serial.print("Set Y acceleration to "); Serial.print(accel); Serial.println(" steps/s^2.");
    } else if (axis == 'Z') {
      stepperZ.setAcceleration(accel);
      Serial.print("Set Z acceleration to "); Serial.print(accel); Serial.println(" steps/s^2.");
    } else {
      Serial.println("Invalid axis for SA command. Use X, Y, or Z.");
    }
  } else if(command.startsWith("T ")){
    char test_code = command.charAt(2);
    switch (test_code)
    {
      case 'E':
      Serial.println("test ENST");
      TEST_ENST = true;
        break;
      case 'S':
       TEST_ENST = false;
       Serial.println("tests stopped");
        break;
    }
  }else if(command.startsWith("L"))
  {
    if (!motorsEnabled) {
      Serial.print("Cannot home, motors are disabled ");
      homingY=false;
      homingX=false;
      homingZ=false;
      return;
    }else{
      Serial.println("Homing sequence started...");
     // moveStepperinf(stepperY,homingStateY);
      //moveStepperinf(stepperX,homingStateX);
      moveStepperinf(stepperZ,homingStateZ); //start homing y
     // homingY=true;
     // homingX=true;
      homingZ=true;
    }
  }
  else if (command.startsWith("P"))
  {
    write_pos();
  }
  else{
    Serial.println("Unknown command. Please use M, H, S, E, D, SS, SA, T");
  }
}