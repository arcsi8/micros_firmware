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
bool C_ENST_STATE = true;
bool D_ENST_STATE = true;
bool E_ENST_STATE = true;
bool F_ENST_STATE = true;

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


//(Steps per Rev * Microsteps) / mm per Rev = Steps per mm

const float STEPS_PER_MM_Z = 20; //for 1/8 microstepping

const int HOMING_BACKOFF_MM = 100;
const int MAX_HOMING_TRAVEL_MM = 200000;



//const long HOMING_BACKOFF_STEPS = HOMING_BACKOFF_MM * STEPS_PER_MM_Z;
//const long MAX_HOMING_TRAVEL = MAX_HOMING_TRAVEL_MM * STEPS_PER_MM_Y;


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

//Max values where ENST state change happen
float max_distance_x_step = 0;
float max_distance_y_step = 0;
float max_distance_z_step = 0;

float max_distance_x_mm = 0;
float max_distance_y_mm = 0;
float max_distance_z_mm = 0;

float ENST_MARGIN_X_Y = 0.10; // Margin %

long WORKING_AREA_START_X = 0;
long WORKING_AREA_END_X = 0;

long WORKING_AREA_START_Y = 0;
long WORKING_AREA_END_Y = 0;

enum MeasureState{
  NODATA,
  MEASURE_SEEK,
  MEASURE_BACKOFF,
  MEASURE_CORRECTION,
  MEASURED
};

struct Measurement{
  MeasureState state = NODATA;
  bool active = false;
  long max_pos = 0;
  bool measured = false;
  int hit_state;
  
  Measurement(int hit_state){
  this->hit_state = hit_state;
}
};

Measurement measurementY(LOW);
Measurement measurementX(HIGH);
Measurement measurementZ(LOW);

// MeasureState measureStateY = NODATA;
// MeasureState measureStateX = NODATA;
// MeasureState measureStateZ = NODATA;

// bool measuringY = false;
// bool measuringX = false;
// bool measuringZ = false;


// bool measuredY = false;
// bool measuredX = false;
// bool measuredZ = false;

enum HomingState {
  IDLE,
  HOMING_FAST_SEEK,
  HOMING_BACK_OFF,
  HOMING_SLOW_LATCH,
  HOMED
};

HomingState homingStateY = IDLE;
HomingState homingStateX = IDLE;
HomingState homingStateZ = IDLE;
bool homingY = false;
bool homingX = false;
bool homingZ = false;


enum InitState {
  NOT_INITIALIZED,
  INIT_HOMING,
  INIT_MEASURING,
  INITIALIZED
};
struct InitData //the following parameter combination will trigger an initial homing sequence
{
  InitState state = NOT_INITIALIZED;
  bool initial_homing = true;
  bool homed = false;
  bool checker = true;

  InitData(bool reinit)
  {
    if (reinit) {
      state = INIT_HOMING;
      initial_homing = true;
      homed = false;
      checker = true;
    }else{
      state = NOT_INITIALIZED;
      initial_homing = true;
      homed = false;
      checker = true;
    }
    
  }
};

InitData initialization(false);

// --- Function Prototypes ---
void setMotorEnabled(bool enable);
void homeMotor(AccelStepper& stepper, int endstopPin, char axisChar);
void printEndstopStatus();
void processCommand(String command);
void testENST();
void stateMachineHoming(AccelStepper& stepper, HomingState& state, int enstpin1_state, int enstpin2_state,int hitState);
void stateMachineMeasure(AccelStepper& stepper, Measurement& measurment, int enstpin1, int enstpin2,int hitState);
void moveStepperinf(AccelStepper& stepper, HomingState& state);
void moveStepperinf(AccelStepper& stepper, MeasureState& state);
void calcWorkingArea(long max_pos,char axis);
void stateMachineInit(InitData& initData);

bool ENST_PROTECTION_X = true;
bool ENST_PROTECTION_Y = true;
bool ENST_PROTECTION_Z = true;

volatile uint8_t enst_last_sample = 0x3F; // only bits 0..5 used
unsigned long enst_last_change_ms[6] = {0,0,0,0,0,0};
const unsigned long ENST_DEBOUNCE_MS = 5;


//bool init_start_pos = false;

uint8_t bit_test[6];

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


  enst_last_sample = PINA & 0x3F;

  A_ENST_STATE = enst_last_sample & 1;
  B_ENST_STATE = (enst_last_sample >> 1) & 1;
  C_ENST_STATE = (enst_last_sample >> 2) & 1;
  D_ENST_STATE = (enst_last_sample >> 3) & 1;
  E_ENST_STATE = (enst_last_sample >> 4) & 1;
  F_ENST_STATE = (enst_last_sample >> 5) & 1;

  A_ENST_STATE_MEM = A_ENST_STATE;
  B_ENST_STATE_MEM = B_ENST_STATE;
  C_ENST_STATE_MEM = C_ENST_STATE;
  D_ENST_STATE_MEM = D_ENST_STATE;
  E_ENST_STATE_MEM = E_ENST_STATE;
  F_ENST_STATE_MEM = F_ENST_STATE;





  // Initialize Endstop pins as INPUT_PULLUP
  // (Assuming external pull-up on board, so internal pullup is not strictly needed but safe)
  pinMode(A_ENDSTOP_PIN, INPUT_PULLUP);
  pinMode(B_ENDSTOP_PIN, INPUT_PULLUP);
  pinMode(C_ENDSTOP_PIN, INPUT_PULLUP);
  pinMode(D_ENDSTOP_PIN, INPUT_PULLUP);
  pinMode(E_ENDSTOP_PIN, INPUT_PULLUP);
  pinMode(F_ENDSTOP_PIN, INPUT_PULLUP);
  
  // A_ENST_STATE_MEM = digitalRead(A_ENDSTOP_PIN);
  // B_ENST_STATE_MEM = digitalRead(B_ENDSTOP_PIN);
  // C_ENST_STATE_MEM = digitalRead(C_ENDSTOP_PIN);
  // D_ENST_STATE_MEM = digitalRead(D_ENDSTOP_PIN);
  // E_ENST_STATE_MEM = digitalRead(E_ENDSTOP_PIN);
  // F_ENST_STATE_MEM = digitalRead(F_ENDSTOP_PIN);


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
  stepperX.setEnablePin(X_ENABLE_PIN);
  
  stepperY.setMaxSpeed(DEFAULT_MAX_SPEED);
  stepperY.setAcceleration(DEFAULT_ACCELERATION);
  stepperY.setEnablePin(Y_ENABLE_PIN);
  
  stepperZ.setMaxSpeed(DEFAULT_MAX_SPEED);
  stepperZ.setAcceleration(DEFAULT_ACCELERATION);
  stepperZ.setEnablePin(Z_ENABLE_PIN);
  
  
  stepperZ.setPinsInverted(true, false, true);
  stepperX.setPinsInverted(false,false,true);
  stepperY.setPinsInverted(false,false,true);


  // Enable motors by default (or wait for 'E' command)
  

  Serial.println("Current position:");
  Serial.print("X: "); Serial.print(stepperX.currentPosition());
  Serial.print("Y: "); Serial.print(stepperY.currentPosition());

 


  F_ENST_STATE_MEM = F_ENST_STATE;


  Serial.print("\n");
  Serial.println(enst_last_sample,BIN);


  setMotorEnabled(true);
  initialization.state = INIT_HOMING;

}

void loop() {

  uint8_t enst_now = PINA & 0x3F;
  uint8_t changed = enst_now ^ enst_last_sample;
  


  if (initialization.state != INITIALIZED)
  {
    stateMachineInit(initialization);
    // if (B_ENST_STATE == HIGH){ //move this to setup for reset compatibility
    //   stepperX.move(-100);
    // }
    // if (D_ENST_STATE == LOW){
    //   stepperY.move(-100);
    // }
  }

  // Run the stepper motors (must be called continuously)
  stepperX.run();
  stepperY.run();
  stepperZ.run();
  if (measurementX.active) {
    ENST_PROTECTION_X =  false;
    stepperX.setAcceleration(65535);
    stateMachineMeasure(stepperX, measurementX, A_ENST_STATE, B_ENST_STATE);
  }
   if (measurementY.active) {

    ENST_PROTECTION_Y =  false;
    stepperY.setAcceleration(65535);
    stateMachineMeasure(stepperY, measurementY, C_ENST_STATE, D_ENST_STATE);
  }

  if (changed) {
    unsigned long now = millis();
    // For each bit 0..5 check change with debounce
    for (uint8_t i = 0; i < 6; ++i) {
      uint8_t mask = (1 << i);
      if (changed & mask) {
        if (now - enst_last_change_ms[i] >= ENST_DEBOUNCE_MS) {
          enst_last_change_ms[i] = now;
          // Update the corresponding variables and handle the event
          bool pressed = ((enst_now & mask) == 0); // INPUT_PULLUP: LOW = pressed
          switch (i) {
            case 0: //X axis
              A_ENST_STATE = pressed ? LOW: HIGH; 
              A_ENST_STATE_MEM = A_ENST_STATE; /* handle A */ 
              if (A_ENST_STATE == HIGH){
                Serial.println(ENST_PROTECTION_X ? "on" : "off");
                if(ENST_PROTECTION_X)
                {
                  stepperX.disableOutputs();
                  stepperX.stop();
                  //stepperX.move(0);
                  //stepperX.enableOutputs();
                  Serial.println("hoppa, egy fal");
                  
                }
                Serial.println("A trig");
              }
              else
              {
                Serial.println("A release");
              }
              break;

            case 1: //x axis
              B_ENST_STATE = pressed ? LOW : HIGH; 
              B_ENST_STATE_MEM = B_ENST_STATE; /* handle B */ 
              if (B_ENST_STATE == HIGH){
                Serial.println(ENST_PROTECTION_X ? "on" : "off");
                if(ENST_PROTECTION_X)
                {
                  stepperX.disableOutputs();
                  stepperX.stop();
                  //stepperX.enableOutputs();
                  Serial.println("hoppa, egy fal");
                }
                Serial.println("B trig");
              }
              else
              {
                Serial.println("B release");
              }
              break;

            case 2: //y axis
              C_ENST_STATE = pressed ? LOW : HIGH; 
              C_ENST_STATE_MEM = C_ENST_STATE; /* handle C */ 
              if (C_ENST_STATE == LOW) {
                Serial.println(ENST_PROTECTION_Y ? "on" : "off");
                if (ENST_PROTECTION_Y)
                {
                  stepperY.disableOutputs();
                  stepperY.stop();
                  Serial.println("hoppa, egy fal");
                }
                Serial.println("C trig");
              } else {
                Serial.println("C release");
              }
              break;

            case 3: //y axis
              D_ENST_STATE = pressed ? LOW : HIGH; 
              D_ENST_STATE_MEM = D_ENST_STATE; /* handle D */ 
                if (D_ENST_STATE == LOW){
                  if (ENST_PROTECTION_Y)
                  {
                  stepperY.disableOutputs();
                  stepperY.stop();
                  Serial.println("hoppa, egy fal");
                  }
                  Serial.println("D trig");
                }
                else
                {
                  Serial.println("D release");
                }
              break;

            case 4:  //z axis
              E_ENST_STATE = pressed ? LOW : HIGH; 
              E_ENST_STATE_MEM = E_ENST_STATE; /* handle E */ 
                if (E_ENST_STATE == LOW){
                  stepperZ.disableOutputs();
                  stepperZ.stop();
                  Serial.println("E trig");
                }
                else
                {
                  Serial.println("E release");
                }
              break;

            case 5: //z axis
              F_ENST_STATE = pressed ? LOW : HIGH; 
              F_ENST_STATE_MEM = F_ENST_STATE; /* handle F */ 
              if (F_ENST_STATE == LOW){
                stepperZ.disableOutputs();
                stepperZ.stop();
                Serial.println("F trig");
              }
              else
              {
                Serial.println("F release");
              }
              break;
          }
        }
      }
    }
    
    enst_last_sample = enst_now; // commit after handling
    Serial.println(enst_last_sample,BIN);
  }
  
 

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
  

  if(homingY){
    ENST_PROTECTION_Y = false;
    if (D_ENDSTOP_PIN == LOW)
    {
      stepperY.move(-100);
    }
    stateMachineHoming(stepperY,homingStateY,C_ENST_STATE,D_ENST_STATE,'Y',LOW);
   
  }
  if (homingX)
  {
   ENST_PROTECTION_X = false;
    if (D_ENDSTOP_PIN == HIGH)
    {
      stepperX.move(-100);
    }
    stateMachineHoming(stepperX,homingStateX,A_ENST_STATE,B_ENST_STATE,'X',HIGH);
   
    //Serial.println(digitalRead(A_ENDSTOP_PIN));
   // Serial.println(digitalRead(B_ENDSTOP_PIN));
   }
  if (homingZ)
  {
    ENST_PROTECTION_Z = false;
    stateMachineHoming(stepperZ,homingStateZ,E_ENST_STATE,F_ENST_STATE,'Z',LOW);
  }
  

 
  //Serial.println(enst_last_sample,BIN);
  analogWrite(CAM_LIGHT_1A, 65535);
  //analogWrite(CAM_LIGHT_10MA, 255);
  stepperX.run();
  stepperY.run();
  stepperZ.run();
}


void stateMachineInit(InitData& initData){

    
   
    
  switch (initData.state)
  {
  case INIT_HOMING:
        
        if (!homingX && !homingY && !homingZ) {
        Serial.println("Init: Starting Homing Phase...");
        //enst_clear(); // Note: This is still non-blocking and may cause issues.
        moveStepperinf(stepperY,homingStateY);
        moveStepperinf(stepperX,homingStateX);
        moveStepperinf(stepperZ,homingStateZ); 
        homingY=true;
        homingX=true;
        homingZ=true;
        }
        if (homingStateX == HOMED && homingStateY == HOMED && homingStateZ == HOMED) {
        Serial.println("Init: Homing Phase Complete.");
        initData.state = INIT_MEASURING; // Only now, transition to the next state.
        }
    break;

  case INIT_MEASURING:
    if (!measurementX.active && !measurementY.active) {
        Serial.println("Init: Starting Measuring Phase...");
        moveStepperinf(stepperY,measurementY);
        measurementY.active = true;
        moveStepperinf(stepperX,measurementX);
        measurementX.active = true;
    }
    if (measurementX.state == MEASURED && measurementY.state == MEASURED) {
        Serial.println("Init: Measuring Phase Complete.");
        initData.state = INITIALIZED; // Transition to the final state.
    } 
    
    break;
  case INITIALIZED:
    initialization.checker = false;
    initialization.initial_homing = false;
    Serial.println("Initialization complete. System ready.");
    break;
  
  }
} 



void stateMachineMeasure(AccelStepper& stepper, Measurement& measurement, int enstpin1_state, int enstpin2_state){
  //stepper.enableOutputs();
  

  switch (measurement.state)
  {
  case MEASURE_SEEK:

    if (enstpin2_state == measurement.hit_state) {

      stepper.move(-HOMING_BACKOFF_STEPS);
      measurement.max_pos = stepper.currentPosition(); //use uint 16 and check if conversion is feasible
      measurement.state = MEASURE_BACKOFF;

    }

    break;

  case MEASURE_BACKOFF:
    if (stepper.distanceToGo() == 0) {
        Serial.println("Current backoff pos: "+ String(stepper.currentPosition()));
        Serial.println("Phase 2: Measuring back-off complete.");
        // Set new, slow speed and move towards the endstop again
        stepper.setMaxSpeed(HOMING_SPEED);
        
        stepper.move(HOMING_BACKOFF_STEPS+100);


        measurement.state = MEASURE_CORRECTION;
    }
    break;
  
  case MEASURE_CORRECTION:
   if (enstpin2_state == measurement.hit_state) {
        Serial.println("Phase 3: correction");
        measurement.max_pos = stepper.currentPosition();
        Serial.println("Current  pos: "+String(measurement.max_pos));
        stepper.move(-((long)round(measurement.max_pos*0.10)));

        //stepper.stop(); // Stop the motor gently

        measurement.state = MEASURED;
      }
      break;

  case MEASURED:
   
     if (stepper.distanceToGo() == 0) {
          Serial.println("Final pos: "+String(measurement.max_pos));
          stepper.setAcceleration(DEFAULT_ACCELERATION);
          //measuringX = false;
          //measuringY = false;
          if (&stepper == &stepperX) {
            measurement.active = false; // Now we can safely turn off the state machine
            ENST_PROTECTION_X = true; // Re-enable protection
            Serial.println("X measurement sequence finished, starting homing...");
            measurement.measured = true;
            calcWorkingArea(measurement.max_pos, 'X');
            moveStepperinf(stepperX,homingStateX);
            homingX = true;
            
          }else if (&stepper == &stepperY)
          {
            measurement.active = false; // Now we can safely turn off the state machine
            ENST_PROTECTION_Y = true; // Re-enable protection
            Serial.println("Y measurement sequence finished, starting homing...");
            measurement.measured = true;
            calcWorkingArea(measurement.max_pos, 'Y');
            moveStepperinf(stepperY,homingStateY);
            homingY = true;
          }
          
          
          
          // Add else-if for Y and Z here if you implement them later
      }
  break;
  
  }

};





void stateMachineHoming(AccelStepper& stepper, HomingState& state, bool enstpin1_state,bool enstpin2_state,char axis,int hitState){
  stepper.enableOutputs(); 
  switch (state) {
    case HOMING_FAST_SEEK:
      // If the endstop is hit, move to the next state
      if (enstpin1_state == hitState) {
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
      if (enstpin1_state == hitState ) {
        Serial.println("Phase 3: Slow latch hit. Homing complete.");
        stepper.stop(); // Stop the motor gently
        stepper.setCurrentPosition(0); // This is our new, accurate ZERO
        state = HOMED;
      }
      break;
    
    case HOMED:
      bool isMovingToStart = false;
      Serial.println(axis + "axis is HOMED. Ready for commands.");
      stepper.setCurrentPosition(0);
      stepper.setMaxSpeed(DEFAULT_MAX_SPEED);
      stepper.setAcceleration(DEFAULT_ACCELERATION);
      //alternative: pass the bool object and change it
      if (axis == 'Y'){
        homingY = false;
        ENST_PROTECTION_Y = true;
        
        if (measurementY.measured){
          stepper.moveTo(WORKING_AREA_START_Y);
          isMovingToStart = true;
        }
        
         
      }else if (axis == 'X'){
        homingX = false;
        ENST_PROTECTION_X = true;
        
        if (measurementX.measured){ //make start positioning conditional
          stepper.moveTo(WORKING_AREA_START_X);
          isMovingToStart = true;
        }
        
         
      }else{
        homingZ = false;
        ENST_PROTECTION_Z = true;
        stepper.stop();
      }
     
     
      
      
      stepper.enableOutputs();
      break;
    case IDLE:
      ENST_PROTECTION_X = true;
      ENST_PROTECTION_Y = true;
      ENST_PROTECTION_Z = true;

      // Do nothing, wait for commands
      break;
  }
}

void calcWorkingArea(long max_pos,char axis){
  switch (axis)
  {
  case 'X':
    max_distance_x_step = max_pos;

    WORKING_AREA_END_X = max_pos * (1 - ENST_MARGIN_X_Y);
    WORKING_AREA_START_X = (max_pos*ENST_MARGIN_X_Y);

    Serial.println("Max distance X: "+String(max_distance_x_step));
    Serial.println("Working area X: "+String(WORKING_AREA_START_X)+" - "+String(WORKING_AREA_END_X));
    break;

  case 'Y':
    max_distance_y_step = max_pos;

    WORKING_AREA_END_Y = max_pos * (1 - ENST_MARGIN_X_Y);
    WORKING_AREA_START_Y = (max_pos*ENST_MARGIN_X_Y);

    Serial.println("Max distance Y: "+String(max_distance_y_step));
    Serial.println("Working area Y: "+String(WORKING_AREA_START_Y)+" - "+String(WORKING_AREA_END_Y));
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
   }
   else{
      Serial.println("homing is in progress");
   }
   
};
void moveStepperinf(AccelStepper& stepper, Measurement& measurement){

   if (measurement.state == NODATA || measurement.state == MEASURED) {
      if (&stepper == &stepperX)
      {
        Serial.println("measuring X is in progress");
      }
      else if (&stepper == &stepperY)
      {
        Serial.println("measuring Y is in progress");
      }else
      {
        Serial.println("measuring Z is in progress");
      }
        
  // Set the motor to move towards the endstop (negative direction)
  // We set a very large negative number as the target. The endstop will stop it.
      stepper.setMaxSpeed(HOMING_SPEED_SEEK);
      
      stepper.moveTo(MAX_HOMING_TRAVEL); 
      
      measurement.state = MEASURE_SEEK;
   }
   else{
      Serial.println("measure is in progress");
   }
   
};

//update enst clear to be blocking in setup
void enst_clear(){ //only call this before homing and on startup
  bool needs_clearing = false;
  if (A_ENST_STATE == HIGH)
  {
    stepperX.move(100);
    needs_clearing = true;
  }
  if (B_ENST_STATE == HIGH)
  {
    stepperX.move(-100);
    needs_clearing = true;
  }
  if (C_ENST_STATE == LOW)
  {
    stepperY.move(100);
    needs_clearing = true;
  }
  if (D_ENST_STATE == LOW)
  {
    stepperY.move(-100);
    needs_clearing = true;
  }
  if (E_ENST_STATE == LOW)
  {
    stepperZ.move(1000);
    needs_clearing = true;
  }
  if (F_ENST_STATE == LOW)
  {
    stepperZ.move(-1000);
    needs_clearing = true;
  }
}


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
      stepperX.move(steps);
      //stepperX.moveTo(stepperX.currentPosition() + steps);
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
      moveStepperinf(stepperY,homingStateY);
      moveStepperinf(stepperX,homingStateX);
      moveStepperinf(stepperZ,homingStateZ); //start homing y
      homingY=true;
      homingX=true;
      homingZ=true;
    }
  }
  else if (command.startsWith("P"))
  {
    write_pos();
    Serial.println("\nState:");
    String out = String((int)homingStateX) + " " + String((int)homingStateY) + " " + String((int)homingStateZ);
    Serial.println(out);
  }
  else if(command.startsWith("O")){
    float distance_mm = 10;
    long steps_to_move = distance_mm * STEPS_PER_MM_Z; 
    stepperX.move(steps_to_move);
  }
  else if (command.startsWith("Q"))
  {
    Serial.println("Measuring sequence started...");
    moveStepperinf(stepperY,measurementY);
    measurementY.active = true;
    moveStepperinf(stepperX,measurementX);
    measurementX.active = true;
  }else if (command.startsWith("I"))
  {
    if (!motorsEnabled) {
      Serial.print("Cannot initialize, motors are disabled ");
      return;
    }else{
      initialization = InitData(true);
      Serial.println("Initialization sequence started...");
    }
  }
  
  else{
    Serial.println("Unknown command. Please use M, H, S, E, D, SS, SA, T");
  }
}