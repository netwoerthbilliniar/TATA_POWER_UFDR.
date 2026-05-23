#include <AccelStepper.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// =====================================================
// PINS
// =====================================================

// Stepper
#define EN_PIN 42
#define DIR_PIN 43
#define STEP_PIN 44

// Limit Switches
#define LIMIT_SWITCH_UP 18
#define LIMIT_SWITCH_DOWN 19

#define OBSTACLE_DISTANCE_CM 40  // beep & stop if obstacle closer than this
// Bluetooth
#define bluetooth Serial2

// =====================================================
// DC MOTOR PINS
// =====================================================

#define lm_LEN 4
#define lm_REN 5
#define lm_LPWM 6
#define lm_RPWM 7

#define rm_LEN 8
#define rm_REN 9
#define rm_LPWM 10
#define rm_RPWM 11

// =====================================================
// MOSFET — HEADLIGHT, SIGNAL, SENSORBOARD
// =====================================================
#define signal_PIN 39
#define led_PIN 38
#define SensorBord_PIN 40

// =====================================================
// FAULT SENSOR PINS
// =====================================================
#define FAULT_SENSOR_A0 A0
#define FAULT_SENSOR_A1 A1

// =====================================================
// PUSH BUTTON
// =====================================================
#define MODE_BUTTON_PIN 2  // Must be pin 2 or 3 on Mega

// =====================================================
// LCD
// =====================================================
LiquidCrystal_I2C lcd(0x27, 16, 2);

// =====================================================
// STEPPER
// =====================================================
AccelStepper stepper(1, STEP_PIN, DIR_PIN);

// =====================================================
// MENU SYSTEM  ← ADD THIS BLOCK
// =====================================================
enum MenuOption {
  MENU_CALIBRATION,
  MENU_BT_MODE,
  MENU_AUTO_MODE
};
// =====================================================
// L COMMAND STATE MACHINE  ← ADD
// =====================================================
enum LState {
  L_IDLE,
  L_GOING_DOWN,
  L_CHECKING,
  L_GOING_UP,
  L_DONE
};
LState lState = L_IDLE;
unsigned long lPauseStart = 0;
bool lFaultFound = false;
bool obstaclePaused = false;
bool previousFaultState = false;
unsigned long obstacleIgnoreUntil = 0;

unsigned long autoPausedTime = 0;
unsigned long autoPauseStart = 0;

unsigned long obstaclePauseStart = 0;
unsigned long totalPausedTime = 0;

// L fault timing
bool lFaultActive = false;
unsigned long lFaultStart = 0;

// Q fault timing
bool qFaultActive = false;
unsigned long qFaultStart = 0;

// =====================================================
// Q COMMAND STATE MACHINE  ← ADD
// =====================================================
enum QState {
  Q_IDLE,
  Q_FORWARD,
  Q_HOMING,
  Q_GOING_DOWN,
  Q_CHECKING,
  Q_GOING_UP,
  Q_DONE
};
QState qState = Q_IDLE;
unsigned long qTimer = 0;
bool qFaultFound = false;
bool qCommandActive = false;
bool lCommandActive = false;
bool inMenu = true;                        // start in menu
MenuOption menuOption = MENU_CALIBRATION;  // first item shown
unsigned long menuItemStart = 0;           // when current item started showing
unsigned long buttonPressStart = 0;        // when button was pressed
bool buttonHeld = false;                   // is button currently held

bool stepperMoving = false;  // true when stepper is going DOWN or returning HOME
bool forceHomingReset = false;

// =====================================================
// CALIBRATION STATES
// =====================================================
enum RobotCalibration {
  CHECK_BUZZER_LIGHT,
  LED_CHECK,
  MOTOR_CHECK,
  ULTRASONIC_CHECK,
  HOME_CHECK,
  SENSOR_CHECK
};
RobotCalibration check = CHECK_BUZZER_LIGHT;

// =====================================================
// AUTO MODE STATES
// =====================================================
enum RobotState {
  ROBOT_FORWARD,
  FIND_HOME,
  RELEASE_HOME,
  FIND_GROUND_INITIAL,
  RETURN_HOME,
  FIND_GROUND_CHECK,
  AUTO_CHECKING,
  RETURN_HOME_CHECK,
  FAULT_DETECTED  // only A0/A1 triggers this

};
RobotState state = ROBOT_FORWARD;

// =====================================================
// CONTROL MODES
// =====================================================
enum ControlMode {
  CALIBRATION_MODE,
  MANUAL_MODE,
  AUTO_MODE
};
ControlMode controlMode = MANUAL_MODE;

// =====================================================
// GLOBAL VARIABLES
// =====================================================

char btCommand;
unsigned long lastCommandTime = 0;
unsigned long moveTimer = 0;
unsigned long autoCheckTimer = 0;
bool homingDone = false;
bool robotPaused = false;
bool moveCommandSent = false;

// Signal
bool playSignal = false;

// Ultrasonic
int trigPin = 48;
int echopin = 49;

// Stepper
long groundPosition = 0;



// Button
//volatile bool modeChangeRequested = false;

// Manual LCD refresh
unsigned long lastLCDUpdate = 0;
unsigned long switchTimer = 0;
unsigned long lcdTimer = 0;

// =====================================================
// BUTTON ISR
// =====================================================
// void onButtonPress() {
//   modeChangeRequested = true;
// }

// =====================================================
// SETUP
// =====================================================
void setup() {

  Serial.begin(115200);
  bluetooth.begin(9600);

  // Ultrasonic
  pinMode(trigPin, OUTPUT);
  pinMode(echopin, INPUT);

  // MOSFET
  pinMode(signal_PIN, OUTPUT);
  pinMode(led_PIN, OUTPUT);
  pinMode(SensorBord_PIN, OUTPUT);
  SensorBord_ON();

  // Stepper driver
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);

  // Limit switches
  pinMode(LIMIT_SWITCH_UP, INPUT_PULLUP);
  pinMode(LIMIT_SWITCH_DOWN, INPUT_PULLUP);

  // Stepper
  stepper.setMaxSpeed(1200);
  stepper.setAcceleration(3000);

  // LCD
  lcd.init();
  lcd.backlight();

  // DC Motors
  pinMode(lm_LEN, OUTPUT);
  pinMode(lm_REN, OUTPUT);
  pinMode(lm_LPWM, OUTPUT);
  pinMode(lm_RPWM, OUTPUT);
  pinMode(rm_LEN, OUTPUT);
  pinMode(rm_REN, OUTPUT);
  pinMode(rm_LPWM, OUTPUT);
  pinMode(rm_RPWM, OUTPUT);

  digitalWrite(lm_LEN, HIGH);
  digitalWrite(lm_REN, HIGH);
  digitalWrite(rm_LEN, HIGH);
  digitalWrite(rm_REN, HIGH);

  // Push button
  pinMode(MODE_BUTTON_PIN, INPUT_PULLUP);
  //attachInterrupt(digitalPinToInterrupt(MODE_BUTTON_PIN), onButtonPress, FALLING);

  showMessage("UFDR:", "READY TO GO");
  Serial.println("SYSTEM READY");

  //homing after robot startup
  showMessage("STARTUP:", "HOMING...");
  Serial.println("STARTUP: forced homing");

  forceHomingReset = true;  // ← ADD: ensure clean state

  homingDone = false;  // force reset — don't trust previous state

  while (!homingDone) {
    homing();
  }

  showMessage("STARTUP:", "HOMING DONE!");
  Serial.println("STARTUP: homing complete");
  delay(1000);

  menuItemStart = millis();  // ← start menu timer // show READY TO GO for 2 sec

  moveTimer = millis();
}

// =====================================================
// ULTRASONIC
// =====================================================
long readUltrasonicDistance() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  return pulseIn(echopin, HIGH, 30000);
}

int getDistanceCM() {
  return readUltrasonicDistance() / 58;
}

// =====================================================
// FAULT CHECK — A0 > 100 AND A1 > 150
// =====================================================
bool checkFault() {
  int valA0 = analogRead(FAULT_SENSOR_A0);
  int valA1 = analogRead(FAULT_SENSOR_A1);
  //Serial.print("A0:"); Serial.print(valA0);
  //Serial.print(" A1:"); Serial.println(valA1);
  return (valA0 > 100 && valA1 > 100);
}

// =====================================================
// LOOP
// =====================================================
void loop() {


  updateSignal();

  // DON'T HANDLE MENU BUTTON
  // WHILE Q/L OBSTACLE PAUSE ACTIVE
  if (!obstaclePaused) {
    handleModeButton();
  }

  // ── RUN L AND Q STATE MACHINES ── ← ADD THESE 2 LINES
  runLCommand();
  runQCommand();

  // ── MENU ACTIVE — show menu, skip everything else ──
  if (inMenu) {
    updateMenu();
    return;  // ← nothing else runs while in menu
  }

  // A0/A1 fault check in AUTO
  // if (controlMode == AUTO_MODE && state != FAULT_DETECTED) {
  //   if (checkFault()) {
  //     Stop();
  //     playSignal = true;        // ← buzzer beep
  //     setHeadlightON();
  //     state = FAULT_DETECTED;
  //     Serial.println("A0/A1 FAULT TRIGGERED");
  //   }
  // }

  switch (controlMode) {
    case CALIBRATION_MODE:
      debugState("CALIBRATION MODE");
      caliCount();
      break;
    case MANUAL_MODE:
      debugState("MANUAL MODE");
      updateManualLCD();
      handleBluetooth();
      break;
    case AUTO_MODE:
      debugState("AUTO MODE");
      autoModeHandler();
      break;
  }
}

// =====================================================
// Q COMMAND — NON BLOCKING STATE MACHINE
// =====================================================
void runQCommand() {

  if (!qCommandActive) return;

  switch (qState) {


    case Q_FORWARD:
      {
        int dist = getDistanceCM();

        // =====================================
        // OBSTACLE DETECTED
        // =====================================
        if (millis() > obstacleIgnoreUntil && dist > 0 && dist < OBSTACLE_DISTANCE_CM) {

          Stop();

          // FIRST ENTRY ONLY
          if (!obstaclePaused) {

            obstaclePaused = true;

            obstaclePauseStart = millis();

            playSignal = true;

            showMessage("OBSTACLE!", "PRESS BUTTON");

            Serial.println("Q: obstacle detected");
          }
        }

        // =====================================
        // PAUSED STATE
        // =====================================
        if (obstaclePaused) {

          Stop();

          // WAIT FOR BUTTON
          if (digitalRead(MODE_BUTTON_PIN) == LOW) {

            delay(20);

            if (digitalRead(MODE_BUTTON_PIN) == LOW) {

              unsigned long pausedDuration =
                millis() - obstaclePauseStart;

              totalPausedTime += pausedDuration;

              obstaclePaused = false;

              // Ignore obstacle briefly
              obstacleIgnoreUntil = millis() + 3000;

              showMessage("Q:", "CONTINUE");

              Serial.println("Q: continue");
            }
          }

          break;
        }

        // =====================================
        // NORMAL MOVEMENT
        // =====================================
        Forward(60, 70);

        // REAL 10 SEC MOVEMENT
        if (millis() - qTimer - totalPausedTime >= 10000) {

          Stop();

          totalPausedTime = 0;

          showMessage("Q:", "HOMING...");

          homingDone = false;

          forceHomingReset = true;

          qState = Q_HOMING;
        }

        break;
      }



    // ── STEP 2: homing ──
    case Q_HOMING:
      homing();
      if (homingDone) {
        showMessage("Q:", "GOING DOWN...");
        Serial.println("Q: going down");
        qState = Q_GOING_DOWN;
      }
      break;

    // ── STEP 3: stepper goes down ──
    case Q_GOING_DOWN:
      stepperMoving = true;

      stepper.setSpeed(800);
      stepper.runSpeed();

      if (stepper.currentPosition() > 15000) {
        showMessage("SOFT LIMIT!", "GOING BACK");
        Serial.println("Q: soft limit");
        qState = Q_GOING_UP;
        stepper.moveTo(0);
        break;
      }

      if (digitalRead(LIMIT_SWITCH_DOWN) == HIGH) {
        groundPosition = stepper.currentPosition();
        Serial.print("Q: ground at ");
        Serial.println(groundPosition);
        qTimer = millis();
        qFaultFound = false;
        qState = Q_CHECKING;
        showMessage("Q:", "CHECKING 10s..");
      }
      break;


    case Q_CHECKING:
      {
        int remaining =
          10 - (millis() - qTimer) / 1000;

        // LCD refresh
        if (millis() - lcdTimer >= 500) {

          lcdTimer = millis();

          int a0 = analogRead(A0);
          int a1 = analogRead(A1);

          showMessage(
            "A0:" + String(a0),
            "A1:" + String(a1) + " " + String(remaining) + "s");

          Serial.print("A0:");
          Serial.print(a0);

          Serial.print(" A1:");
          Serial.println(a1);
        }

        // =====================================
        // FAULT DETECT FIRST TIME
        // =====================================
        if (checkFault() && !qFaultActive) {

          qFaultActive = true;

          qFaultStart = millis();

          previousFaultState = true;

          Stop();

          digitalWrite(signal_PIN, HIGH);

          setHeadlightON();

          Serial.println("Q: FAULT DETECTED");
        }

        // =====================================
        // FAULT MODE
        // =====================================
        if (qFaultActive) {

          bool currentFault = checkFault();

          // buzzer OFF after 5 sec
          if (millis() - qFaultStart >= 5000) {

            digitalWrite(signal_PIN, LOW);
          }

          // NEW fault again
          if (currentFault && !previousFaultState) {

            Serial.println("Q: NEW FAULT AGAIN");

            qFaultStart = millis();

            digitalWrite(signal_PIN, HIGH);
          }

          // BUTTON PRESS -> RETURN HOME
          if (digitalRead(MODE_BUTTON_PIN) == LOW) {

            delay(20);

            if (digitalRead(MODE_BUTTON_PIN) == LOW) {

              qFaultActive = false;

              digitalWrite(signal_PIN, LOW);

              Serial.println("Q: BUTTON PRESSED -> RETURN HOME");

              qState = Q_GOING_UP;

              stepper.moveTo(0);
            }
          }

          previousFaultState = currentFault;

          break;
        }

        // =====================================
        // NORMAL 10 SEC COMPLETE
        // =====================================
        if (millis() - qTimer >= 10000) {

          Serial.println("Q: CHECK PASSED");

          qState = Q_GOING_UP;

          stepper.moveTo(0);
        }

        break;
      }


      // ── STEP 5: return stepper home ──

    case Q_GOING_UP:

      static bool qReturnStarted = false;

      // FIRST ENTRY
      if (!qReturnStarted) {

        qReturnStarted = true;

        setHeadlightOFF();

        showMessage("Q:", "GOING UP...");

        Serial.println("Q: returning home");

        // IMPORTANT
        stepper.setMaxSpeed(1200);
        stepper.setAcceleration(3000);

        stepper.moveTo(0);
      }

      stepper.run();

      // HOME REACHED
      if (stepper.distanceToGo() == 0) {

        qReturnStarted = false;

        stepperMoving = false;

        homingDone = true;

        Serial.println("Q: home reached");

        qState = Q_DONE;
      }

      break;

    // ── STEP 6: enter AUTO ──
    case Q_DONE:
      qCommandActive = false;
      qState = Q_IDLE;
      moveTimer = millis();
      state = ROBOT_FORWARD;
      controlMode = AUTO_MODE;
      showMessage("MODE:", "AUTO");
      Serial.println(">> AUTO MODE via Q");
      break;

    default:
      break;
  }
}
// =====================================================
// L COMMAND — NON BLOCKING STATE MACHINE
// =====================================================
void runLCommand() {

  if (!lCommandActive) return;

  switch (lState) {

    // ── STEP 1: ensure home first ──
    case L_IDLE:
      ensureStepperHome();
      Stop();
      showMessage("SENSOR:", "GOING DOWN..");
      Serial.println("L: going down");
      lFaultFound = false;
      lState = L_GOING_DOWN;
      break;

    // ── STEP 2: move stepper down ──
    case L_GOING_DOWN:
      stepperMoving = true;
      stepper.setSpeed(800);
      stepper.runSpeed();

      if (stepper.currentPosition() > 15000) {
        showMessage("LIMIT!", "GOING BACK UP");
        Serial.println("L: soft limit");
        lState = L_GOING_UP;
        stepper.moveTo(0);
        break;
      }

      if (digitalRead(LIMIT_SWITCH_DOWN) == HIGH) {
        groundPosition = stepper.currentPosition();
        Serial.print("L: ground at ");
        Serial.println(groundPosition);
        lPauseStart = millis();
        lState = L_CHECKING;
      }
      break;

    // ── STEP 3: 10 sec A0/A1 check ──
    case L_CHECKING:
      {

        int remaining =
          10 - (millis() - lPauseStart) / 1000;

        // LCD refresh every 500ms
        if (millis() - lcdTimer >= 500) {

          lcdTimer = millis();

          int a0 = analogRead(A0);
          int a1 = analogRead(A1);

          showMessage(
            "A0:" + String(a0),
            "A1:" + String(a1) + " " + String(remaining) + "s");

          Serial.print("A0:");
          Serial.print(a0);

          Serial.print(" A1:");
          Serial.println(a1);
        }

        // ───────── FAULT DETECT ─────────
        if (checkFault() && !lFaultActive) {

          lFaultActive = true;

          lFaultStart = millis();

          Stop();

          digitalWrite(signal_PIN, HIGH);

          setHeadlightON();

          Serial.println("L: FAULT DETECTED");
        }

        // ───────── HOLD BUZZER 5 SEC ─────────
        if (lFaultActive) {

          if (millis() - lFaultStart >= 5000) {

            digitalWrite(signal_PIN, LOW);

            lFaultActive = false;

            Serial.println("L: RETURN HOME");

            lState = L_GOING_UP;

            stepper.moveTo(0);
          }

          break;
        }

        // ───────── NORMAL 10 SEC COMPLETE ─────────
        if (millis() - lPauseStart >= 10000) {

          Serial.println("L: CHECK PASSED");

          lState = L_GOING_UP;

          stepper.moveTo(0);
        }

        break;
      }
    // ── STEP 4: return stepper home ──
    case L_GOING_UP:
      if (!moveCommandSent) {
        digitalWrite(signal_PIN, LOW);
        setHeadlightOFF();
        showMessage("SENSOR:", "GOING UP...");
        stepper.moveTo(0);
        moveCommandSent = true;
      }
      stepper.run();
      if (stepper.distanceToGo() == 0) {
        moveCommandSent = false;
        stepperMoving = false;
        homingDone = true;
        Serial.println("L: home reached");
        lState = L_DONE;
      }
      break;

    // ── STEP 5: done → back to MANUAL ──
    case L_DONE:
      lCommandActive = false;
      lState = L_IDLE;
      Stop();
      controlMode = MANUAL_MODE;
      showMessage("MODE:", "MANUAL");
      Serial.println(">> MANUAL MODE");
      break;
  }
}

// =====================================================
// DEBUG
// =====================================================
void debugState(String msg) {
  static String lastMsg = "";
  if (msg != lastMsg) {
    Serial.println("----------------");
    Serial.println(msg);
    Serial.println("----------------");
    lastMsg = msg;
  }
}

// =====================================================
// MOTOR FUNCTIONS
// =====================================================
void Forward(int lm_Rpm, int rm_Rpm) {
  analogWrite(lm_LPWM, lm_Rpm);
  analogWrite(lm_RPWM, 0);
  analogWrite(rm_LPWM, rm_Rpm);
  analogWrite(rm_RPWM, 0);
  setHeadlightON();
}
void Reverse(int lm_Rpm, int rm_Rpm) {
  analogWrite(lm_LPWM, 0);
  analogWrite(lm_RPWM, lm_Rpm);
  analogWrite(rm_LPWM, 0);
  analogWrite(rm_RPWM, rm_Rpm);
  setHeadlightON();
}
void Stop() {
  analogWrite(lm_LPWM, 0);
  analogWrite(lm_RPWM, 0);
  analogWrite(rm_LPWM, 0);
  analogWrite(rm_RPWM, 0);
  setHeadlightOFF();
}
void Left(int lm_Rpm, int rm_Rpm) {
  analogWrite(lm_LPWM, 0);
  analogWrite(lm_RPWM, lm_Rpm);
  analogWrite(rm_LPWM, rm_Rpm);
  analogWrite(rm_RPWM, 0);
  setHeadlightON();
}
void Right(int lm_Rpm, int rm_Rpm) {
  analogWrite(lm_LPWM, lm_Rpm);
  analogWrite(lm_RPWM, 0);
  analogWrite(rm_LPWM, 0);
  analogWrite(rm_RPWM, rm_Rpm);
  setHeadlightON();
}

// =====================================================
// LCD
// =====================================================
void showMessage(String line1, String line2) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(line1);
  lcd.setCursor(0, 1);
  lcd.print(line2);
}

// =====================================================
// HOMING
// =====================================================
void homing() {

  static bool findHome = true;
  static bool releaseHome = false;
  //static unsigned long switchTimer = 0;




  // ── RESET if requested ── ← ADD THIS BLOCK
  if (forceHomingReset) {
    findHome = true;
    releaseHome = false;
    switchTimer = 0;
    forceHomingReset = false;
  }


  // STEP 1 — move UP until switch triggers
  if (findHome) {
    stepper.setSpeed(-400);
    stepper.runSpeed();

    if (digitalRead(LIMIT_SWITCH_UP) == HIGH) {
      if (switchTimer == 0) switchTimer = millis();
      if (millis() - switchTimer >= 20) {
        findHome = false;
        releaseHome = true;
        switchTimer = 0;
      }
    } else {
      switchTimer = 0;
    }
  }

  // STEP 2 — move DOWN slightly until switch releases
  if (releaseHome) {
    stepper.setSpeed(400);
    stepper.runSpeed();

    if (digitalRead(LIMIT_SWITCH_UP) == LOW) {
      if (switchTimer == 0) switchTimer = millis();
      if (millis() - switchTimer >= 20) {
        stepper.setCurrentPosition(0);
        releaseHome = false;
        findHome = true;
        homingDone = true;
        switchTimer = 0;
        Serial.println("HOMING DONE");
      }
    } else {
      switchTimer = 0;
    }
  }
}

// =====================================================
// MOSFET
// =====================================================
void setHeadlightON() {
  digitalWrite(led_PIN, HIGH);
}
void setHeadlightOFF() {
  digitalWrite(led_PIN, LOW);
}

void updateSignal() {
  static bool signalActive = false;
  static unsigned long signalStartTime = 0;

  if (playSignal && !signalActive) {
    digitalWrite(signal_PIN, HIGH);
    signalStartTime = millis();
    signalActive = true;
    playSignal = false;
  }
  if (signalActive && millis() - signalStartTime >= 500) {
    digitalWrite(signal_PIN, LOW);
    signalActive = false;
  }
}

void SensorBord_ON() {
  digitalWrite(SensorBord_PIN, HIGH);
}
void SensorBord_OFF() {
  digitalWrite(SensorBord_PIN, LOW);
}

void handleModeButton() {

  bool btnDown = (digitalRead(MODE_BUTTON_PIN) == LOW);

  // ── BUTTON JUST PRESSED ──
  if (btnDown && !buttonHeld) {
    buttonHeld = true;
    buttonPressStart = millis();
  }

  // ── SHORT PRESS (1 sec) — select menu item ──
  if (buttonHeld && inMenu && (millis() - buttonPressStart >= 1000)) {

    buttonHeld = false;
    inMenu = false;

    switch (menuOption) {

      case MENU_CALIBRATION:
        check = CHECK_BUZZER_LIGHT;
        controlMode = CALIBRATION_MODE;
        showMessage("MODE:", "CALIBRATION");
        Serial.println(">> CALIBRATION MODE");
        break;

      case MENU_BT_MODE:
        controlMode = MANUAL_MODE;
        showMessage("MODE:", "BT MANUAL");
        Serial.println(">> BT MANUAL MODE");
        break;

      case MENU_AUTO_MODE:
        Stop();
        controlMode = AUTO_MODE;
        moveTimer = millis();
        autoPausedTime = 0;
        obstaclePaused = false;
        state = homingDone ? ROBOT_FORWARD : FIND_HOME;
        showMessage("MODE:", "AUTO");
        Serial.println(">> AUTO MODE");
        break;
    }
  }

  // ── LONG PRESS (5 sec) — exit any mode back to menu ──
  if (buttonHeld && !inMenu && (millis() - buttonPressStart >= 5000)) {

    buttonHeld = false;

    // ── STEPPER SAFETY CHECK ──
    if (stepperMoving) {

      showMessage("WAIT:", "SENSOR HOME..");
      Serial.println("5sec hold: waiting for stepper home");

      stepper.moveTo(0);

      while (stepper.distanceToGo() != 0) {
        stepper.run();
      }

      stepperMoving = false;
      moveCommandSent = false;

      Serial.println("Stepper home — now changing mode");
    }

    Stop();

    digitalWrite(EN_PIN, LOW);

    inMenu = true;
    menuOption = MENU_CALIBRATION;
    menuItemStart = millis();

    controlMode = CALIBRATION_MODE;

    showMessage("> CALIBRATION", "HOLD1s=SELECT");

    Serial.println(">> BACK TO MENU");
  }

  // ── BUTTON RELEASED ──
  if (!btnDown && buttonHeld) {
    buttonHeld = false;
  }
}
// =====================================================
// MENU DISPLAY — scrolls every 5 sec
// =====================================================
void updateMenu() {

  if (!inMenu) return;

  // Scroll to next item every 5 sec
  if (millis() - menuItemStart >= 5000) {
    menuItemStart = millis();

    // Advance to next menu item
    menuOption = (MenuOption)((menuOption + 1) % 3);
  }

  // Show current item — refresh every 500ms only
  static unsigned long lastMenuDraw = 0;
  static MenuOption lastDrawn = MENU_AUTO_MODE;  // force first draw

  if (menuOption != lastDrawn) {
    lastMenuDraw = millis();
    lastDrawn = menuOption;

    switch (menuOption) {
      case MENU_CALIBRATION:
        showMessage("> CALIBRATION", "Hold 1s=SELECT");
        break;
      case MENU_BT_MODE:
        showMessage("> BT MODE", "Hold 1s=SELECT");
        break;
      case MENU_AUTO_MODE:
        showMessage("> AUTO MODE", "Hold 1s=SELECT");
        break;
    }
  }
}


// =====================================================
// MANUAL LCD
// Line 1: HOME status
// Line 2: A0/A1 fault status
// Refreshes every 500ms
// =====================================================
void updateManualLCD() {

  // DON'T overwrite LCD while L or Q running
  if (lCommandActive || qCommandActive) return;

  if (millis() - lastLCDUpdate < 500) return;

  lastLCDUpdate = millis();

  showMessage("MODE:", "BT MANUAL");
}
// =====================================================
// CALIBRATION
// =====================================================
void caliCount() {

  

  switch (check) {

    // 1. BUZZER
    case CHECK_BUZZER_LIGHT:
      showMessage("CHECK:", "BUZZER...");
      playSignal = true;
      delay(1000);
      check = LED_CHECK;
      break;

    // 2. LED
    case LED_CHECK:
      showMessage("CHECK:", "LED...");
      setHeadlightON();
      delay(1000);
      setHeadlightOFF();
      check = MOTOR_CHECK;
      break;

    // 3. MOTORS
    case MOTOR_CHECK:
      showMessage("CHECK:", "MOTORS...");
      Forward(65, 80);
      delay(1000);
      Stop();
      delay(500);
      Reverse(65, 80);
      delay(1000);
      Stop();
      delay(500);
      Left(170, 170);
      delay(1000);
      Stop();
      delay(500);
      Right(170, 170);
      delay(1000);
      Stop();
      delay(500);
      check = ULTRASONIC_CHECK;
      break;

    // 4. ULTRASONIC
    case ULTRASONIC_CHECK:
      showMessage("CHECK:", "ULTRASONIC..");
      if (getDistanceCM() < 20) playSignal = true;
      delay(1000);
      check = HOME_CHECK;
      break;

    // 5. HOMING
    case HOME_CHECK:
      static bool homeMsgShown = false;

      if (!homeMsgShown) {
        showMessage("CHECK:", "HOMING...");
        homeMsgShown = true;
        homingDone = false;  // ← ADD: force fresh homing
        forceHomingReset = true;
      }
      homing();
      if (homingDone) {
        showMessage("HOMING:", "DONE!");
        delay(1000);
        homeMsgShown = false;
        check = SENSOR_CHECK;
      }

      break;

    // 6. A0/A1 SENSOR CHECK
    // Shows live values on LCD
    // Waits for button press to confirm and continue
    // 6. A0/A1 SENSOR CHECK
    case SENSOR_CHECK:
      {

        static unsigned long sensorStart = 0;
        static bool sensorStarted = false;

        if (!sensorStarted) {
          sensorStart = millis();
          sensorStarted = true;
        }

        // Non-blocking refresh every 300ms
        if (millis() - lastLCDUpdate >= 300) {
          lastLCDUpdate = millis();
          int a0 = analogRead(FAULT_SENSOR_A0);
          int a1 = analogRead(FAULT_SENSOR_A1);
          showMessage("A0:" + String(a0), "A1:" + String(a1));
        }

        // After 10 sec → go to MANUAL
        if (millis() - sensorStart >= 10000) {
          sensorStarted = false;
          showMessage("CALI:", "DONE->MANUAL");
          controlMode = MANUAL_MODE;
          check = CHECK_BUZZER_LIGHT;
          inMenu = false;
          Serial.println("CALIBRATION DONE -> MANUAL");
        }

        break;
      }
  }
}

// =====================================================
// AUTO MODE HANDLER
// =====================================================
void autoModeHandler() {

  switch (state) {


    case ROBOT_FORWARD:
      {
        int dist = getDistanceCM();

        Serial.print("dist: ");
        Serial.println(dist);

        // =====================================
        // OBSTACLE DETECTED
        // =====================================
        if (millis() > obstacleIgnoreUntil && dist > 0 && dist < OBSTACLE_DISTANCE_CM) {

          Stop();

          // FIRST ENTRY ONLY
          if (!obstaclePaused) {

            obstaclePaused = true;

            obstaclePauseStart = millis();

            playSignal = true;

            showMessage("OBSTACLE!", "PRESS BUTTON");

            Serial.println("AUTO: obstacle detected");
          }
        }

        // =====================================
        // WAIT FOR BUTTON
        // =====================================
        if (obstaclePaused) {

          if (digitalRead(MODE_BUTTON_PIN) == LOW) {

            delay(20);

            if (digitalRead(MODE_BUTTON_PIN) == LOW) {

              obstaclePaused = false;

              obstacleIgnoreUntil = millis() + 3000;

              autoPausedTime += millis() - obstaclePauseStart;

              showMessage("AUTO:", "CONTINUE");

              Serial.println("AUTO: continue");
            }
          }

          break;
        }

        // =====================================
        // NORMAL MOVEMENT
        // =====================================
        Forward(60, 75);

        if (millis() - moveTimer - autoPausedTime >= 5000) {

          Stop();

          autoPausedTime = 0;

          moveCommandSent = false;

          state = homingDone
                    ? FIND_GROUND_CHECK
                    : FIND_HOME;
        }

        break;
      }

    
    // 2. Find home switch
    case FIND_HOME:
      homing();
      if (homingDone) state = FIND_GROUND_INITIAL;
      break;

    // 3. Initial ground reference
    // Soft limit → return home silently (no fault state, no LCD message)
    case FIND_GROUND_INITIAL:
      stepperMoving = true;
      stepper.setSpeed(800);
      stepper.runSpeed();

      if (stepper.currentPosition() > 15000) {
        Serial.println("SOFT LIMIT — returning home silently");
        moveCommandSent = false;
        state = RETURN_HOME;
      }

      if (digitalRead(LIMIT_SWITCH_DOWN) == HIGH) {
        delay(20);
        if (digitalRead(LIMIT_SWITCH_DOWN) == HIGH) {
          groundPosition = stepper.currentPosition();
          Serial.print("GROUND POSITION: ");
          Serial.println(groundPosition);
          moveCommandSent = false;
          state = RETURN_HOME;
        }
      }
      break;

    // 4. Return to home after initial ground
    case RETURN_HOME:
      if (!moveCommandSent) {
        stepper.moveTo(0);
        moveCommandSent = true;
      }
      stepper.run();
      if (stepper.distanceToGo() == 0) {
        stepperMoving = false;
        homingDone = true;
        moveTimer = millis();
        state = ROBOT_FORWARD;
        moveCommandSent = false;
      }
      break;

    // 5. Periodic ground check
    // Soft limit or ground drop → return home silently (no fault, no LCD)
    case FIND_GROUND_CHECK:
      stepperMoving = true;

      // LCD MESSAGE
      if (millis() - lcdTimer >= 500) {

        lcdTimer = millis();

        showMessage("SENSOR:", "GOING DOWN");
      }

      // Stepper going DOWN
      stepper.setSpeed(800);
      stepper.runSpeed();

      // Soft limit protection
      if (stepper.currentPosition() > 15000) {

        Serial.println("SOFT LIMIT HIT");

        moveCommandSent = false;

        state = RETURN_HOME_CHECK;
      }


      // REPLACE WITH:
      if (digitalRead(LIMIT_SWITCH_DOWN) == HIGH) {
        delay(20);
        if (digitalRead(LIMIT_SWITCH_DOWN) == HIGH) {
          long currentGround = stepper.currentPosition();
          Serial.print("CURRENT GROUND: ");
          Serial.println(currentGround);
          Stop();

          autoCheckTimer = millis();

          moveCommandSent = false;

          state = AUTO_CHECKING;

          //state = RETURN_HOME_CHECK;
        }
      }
      break;

    // 6. Return home after ground check
    case RETURN_HOME_CHECK:

      // LCD MESSAGE
      if (millis() - lcdTimer >= 500) {

        lcdTimer = millis();

        showMessage("SENSOR:", "GOING UP");
      }

      if (!moveCommandSent) {
        stepper.moveTo(0);
        moveCommandSent = true;
      }
      stepper.run();
      if (stepper.distanceToGo() == 0) {
        stepperMoving = false;
        moveTimer = millis();
        state = ROBOT_FORWARD;
        moveCommandSent = false;
      }
      break;

    // 7. FAULT — ONLY A0/A1 triggers this state
    // Full stop + stepper disabled + LCD shows fault
    // Only way out is button press → MANUAL

    // =====================================================
    // AUTO SENSOR CHECK
    // =====================================================
    case AUTO_CHECKING:
      {

        int remaining =
          10 - (millis() - autoCheckTimer) / 1000;

        // LCD refresh every 500ms only
        if (millis() - lcdTimer >= 500) {

          lcdTimer = millis();

          int a0 = analogRead(A0);
          int a1 = analogRead(A1);

          showMessage(
            "A0:" + String(a0),
            "A1:" + String(a1) + " " + String(remaining) + "s");

          Serial.print("A0:");
          Serial.print(a0);

          Serial.print(" A1:");
          Serial.println(a1);
        }

        // FAULT DETECT
        if (checkFault()) {

          Stop();

          setHeadlightON();

          Serial.println("AUTO: FAULT DETECTED");

          state = FAULT_DETECTED;

          break;
        }

        // 10 sec complete
        if (millis() - autoCheckTimer >= 10000) {

          Serial.println("AUTO: CHECK PASSED");

          moveCommandSent = false;

          state = RETURN_HOME_CHECK;
        }

        break;
      }
      ///////

    case FAULT_DETECTED:
      {

        static bool faultStarted = false;

        static unsigned long faultStartTime = 0;

        Stop();

        // ───────── FIRST ENTRY ─────────
        if (!faultStarted) {

          faultStarted = true;

          faultStartTime = millis();

          digitalWrite(signal_PIN, HIGH);

          Serial.println("CRITICAL: A0/A1 Sensor Fault!");
        }

        // ───────── LIVE SENSOR VALUES ─────────
        int a0 = analogRead(A0);
        int a1 = analogRead(A1);

        Serial.print("A0:");
        Serial.print(a0);

        Serial.print(" A1:");
        Serial.println(a1);

        // LCD
        // showMessage(
        //   "A0:" + String(a0),
        //   "A1:" + String(a1)
        // );
        if (millis() - lcdTimer >= 1000) {

          lcdTimer = millis();

          int a0 = analogRead(A0);
          int a1 = analogRead(A1);

          showMessage(
            "A0:" + String(a0),
            "A1:" + String(a1));

          Serial.print("A0:");
          Serial.print(a0);

          Serial.print(" A1:");
          Serial.println(a1);
        }

        // ───────── AFTER 5 SEC ─────────
        if (millis() - faultStartTime >= 5000) {

          digitalWrite(signal_PIN, LOW);


          // wait for push button press


          // ───────── CONTINUOUS FAULT CHECK ─────────
          bool currentFault = checkFault();


          // ───── NEW FAULT DETECTED AGAIN ─────
          if (currentFault && !previousFaultState) {

            Serial.println("NEW FAULT DETECTED AGAIN");

            faultStartTime = millis();

            digitalWrite(signal_PIN, HIGH);
          }


          // ───── 5 SEC COMPLETE ─────
          if (currentFault) {

            if (millis() - faultStartTime >= 5000) {

              digitalWrite(signal_PIN, LOW);
            }
          }


          // ───── FAULT CLEARED ─────
          // ───── BUTTON ALWAYS ALLOWED ─────
          if (digitalRead(MODE_BUTTON_PIN) == LOW) {

            delay(20);

            if (digitalRead(MODE_BUTTON_PIN) == LOW) {

              Serial.println("BUTTON PRESSED -> AUTO RESTART");

              faultStarted = false;

              digitalWrite(signal_PIN, LOW);

              moveCommandSent = false;

              moveTimer = millis();

              state = RETURN_HOME_CHECK;

              showMessage("AUTO:", "RESTARTING");
            }
          }

          // save previous state
          previousFaultState = currentFault;  // if (digitalRead(MODE_BUTTON_PIN) == LOW) {

          
        }

        break;
      }


  }
}


// =====================================================
// ENSURE STEPPER IS HOME BEFORE ANY COMMAND
// Call at start of any BT command that needs safe state
// =====================================================
void ensureStepperHome() {
  if (stepper.currentPosition() == 0) return;  // already home, skip

  showMessage("SENSOR:", "GOING HOME..");
  Serial.println("ensureHome: returning stepper");

  stepper.moveTo(0);
  while (stepper.distanceToGo() != 0) {
    stepper.run();
  }

  stepperMoving = false;
  moveCommandSent = false;
  Serial.println("ensureHome: done");
}

// =====================================================
// BLUETOOTH HANDLER
// =====================================================
void handleBluetooth() {

  while (bluetooth.available()) {

    char cmd = bluetooth.read();
    if (cmd == '\n' || cmd == '\r' || cmd == ';') continue;

    btCommand = toupper(cmd);
    lastCommandTime = millis();

    Serial.print("CMD: ");
    Serial.println(btCommand);

    switch (btCommand) {

        // MANUAL MOVEMENT
        // case 'F':  ensureStepperHome(); Forward(80, 80);  break;
        // case 'R':  ensureStepperHome(); Reverse(80, 80);  break;
        // case 'A':  ensureStepperHome(); Left(180, 180);     break;
        // case 'C':  ensureStepperHome(); Right(180, 180);    break;
        // case 'S':  ensureStepperHome(); Stop();           break;


      case 'F':
        if (!lCommandActive && !qCommandActive)
          Forward(80, 80);
        break;

      case 'R':
        if (!lCommandActive && !qCommandActive)
          Reverse(80, 80);
        break;

      case 'A':
        if (!lCommandActive && !qCommandActive)
          Left(180, 180);
        break;

      case 'C':
        if (!lCommandActive && !qCommandActive)
          Right(180, 180);
        break;

      case 'S':
        Stop();
        break;

      // ── L: now starts state machine ──
      case 'L':
        ensureStepperHome();
        lCommandActive = true;
        lState = L_IDLE;
        lFaultFound = false;
        Serial.println("L: state machine started");
        break;

      // ── Q: now starts state machine ──
      case 'Q':
        ensureStepperHome();
        qCommandActive = true;
        qState = Q_FORWARD;
        qTimer = millis();
        qFaultFound = false;
        Serial.println("Q: state machine started");
        break;

      // M: Return to MANUAL
      case 'M':
        lCommandActive = false;
        qCommandActive = false;

        lState = L_IDLE;
        qState = Q_IDLE;
        ensureStepperHome();
        // ── STEPPER SAFETY ── ← ADD THIS BLOCK
        if (stepperMoving) {
          showMessage("WAIT:", "STEPPER HOME..");
          stepper.moveTo(0);
          while (stepper.distanceToGo() != 0) {
            stepper.run();
          }
          stepperMoving = false;
          moveCommandSent = false;
        }
        Stop();
        digitalWrite(EN_PIN, LOW);
        controlMode = MANUAL_MODE;
        showMessage("MODE:", "MANUAL");
        Serial.println(">> MANUAL MODE via M");
        break;
    }
  }
}