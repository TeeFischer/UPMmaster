// this declaration of the function is necessary because it contains optional arguments
void moveTillForce(String directionInput, float offsetForce = 100, float backUpDistance = 0);
void blockingMove(float _pos);

#include <SPI.h>
#include <Controllino.h>
#include "waage.h"
#include "fastStepper.h"
#include "DHT22.h"
#include <CRC32.h>  // Bibliothek für Prüfsumme von Rob Tillaart  https://github.com/RobTillaart/CRC

#define debugRunCommands false
#define debugComms false
#define eStopPin CONTROLLINO_I18
#define pinDATA CONTROLLINO_D18  // Pin for ambient sensor (SDA, or almost any other I/O pin)
// motor pins are defined in fastStepper.h
// scale (force sensor) pins are defined in waage.h

volatile bool eStop = false;
volatile bool digital_eStop = false;
volatile bool eStop_old = false;
bool isHoming = false;

// User Settings
#define maxForce     180000  // maxmimum force at which the machine should e-stop
#define touchdownForce  100  // (in gramms) force that has to be exceeded to count a touchdown
#define pressForce   150000  // (in gramms) target force for the press test
#define slowTestSpeed  0.01  // (in mm/s) slow speed for accurate tests
#define slowTestsEvery  100  // every Nth test is carried out with the (slow) testSpeed
#define step_size     0.001  //Setting: mm to move, to correct the force (set to 0.001 for stiff materials)

unsigned long time = 0;
bool setupComplete = false;

bool autoWaage = true;  //defines wether the scale is read in the loop or just on demand

DHT22 dht22(pinDATA);  // setup the ambient sensor object

// Interrupt Service Routine (ISR)
void endstopISR() {
  // this statements checks wether the machine is homing
  // during homing it is normal to hit the endstop, otherwise cut the motor off
  if(!isHoming){
    stopMotor();
    Serial.println("Error: Endstop Hit, Motor stopped");
  }
  else{
    Serial.println("Info: Endstop Hit");
  }
}

void setup() {
  pinMode(endstopPin, INPUT);

  // Interrupt für den Button-Pin einrichten
  // attachInterrupt(pin, ISR, mode)
  // mode: FALLING = wenn der Schalter von HIGH auf LOW geht
  attachInterrupt(digitalPinToInterrupt(endstopPin), endstopISR, RISING);

  Serial.begin(115200); delay(10);
  Serial.println();
  Serial.println("Starting...");

  //calibrate the scale on start-up
  for(uint8_t i=1; i<4; i++){
    Serial.print("Debug: Scale Startup Try ");
    Serial.println(i);

    if( waage_setup()){
      setupComplete = true;
      break;
    }
  }

  //calibrate();

  setupStepper();
  // set motor settings (currently very high)
  setSpeed(maxSpeed);       

  if(!setupComplete){
    Serial.println("Error: Scale not initiated!");
  }
  Serial.println("Load_cell: grams Position: mm");
}

// main loop: This loop currently
//      - checks wether eStop is hit
//      - stops motor if eStop is hit
//      - sends the data via serial comms
//      - recieves commands via serial
void loop() {

  //read the eStop Input Pin and write the result to eStop variable
  if(digitalRead(eStopPin) == LOW){
    eStop = true;
  } else{
    if(eStop){
      eStop_old = false;
      Serial.println("Info: Physical eStop cleared!");
    }
    eStop = false;
  }

  // if eStop is triggered, stop the motor
  if(eStop || digital_eStop){
    stopMotor();
    if (!eStop_old){
      Serial.println("Error: E-STOP pressed! Motor halted");
      eStop_old = true;
    }
    
  }
  // if the estop is not pressed continue the current routine
  else{
#if debugRunCommands
    Serial.print(getTargetPosition());
    Serial.println("Run in main loop()");
#endif
  
    // get (smoothed) value from the scale (if available)
    if (waage_hasUpdate() && autoWaage ) {						 
      getScaleAndPosition();
    }
  }

  // receive command from serial terminal (if available)
  if (Serial.available() > 0) {
    char inByte = Serial.read();

#if debugComms
    Serial.print("Pong: ");
    Serial.println(inByte);
#endif

    if      (inByte == 't') tareScale(); //tare
    else if (inByte == 'r') calibrate(); //calibrate
    else if (inByte == 'c') changeSavedCalFactor(); //edit calibration value manually
    else if (inByte == 'a') setAutoWaage(); // change the state of the automatic read out of the scale
    else if (inByte == 'h') home(); //homing
    else if (inByte == 'm') moveRelativeMenu(); //move a relative distance
    else if (inByte == 'f') moveAbsoluteMenu(); //move fast to a specified position
    else if (inByte == 'k') pressTestForceMainz(); //carry out a compression test
    else if (inByte == 'z') setMotorSpeed(); //read the set speed from the stepper
    else if (inByte == 'e') clear_eStop(); //clear eStop
  }  // end of recieve commands
}  // end of (main) loop()

// This function carrys out a compression test until a specified force is reached and holds the force
void pressTestForceMainz(){
  float input = 0;
  Serial.print("Compression Test Mainz (Standard force: ");
  Serial.print(pressForce);
  Serial.println(" gramms)\nHow much force in gramms?");

  // this loop blocks all movement and communication
  while(true){
    if (Serial.available() > 0) {
      input = Serial.parseFloat();
    }
    if(input != 0){
      break;
    }
  }

  // Confirm the entered number to the user
  if(input == 0){
    Serial.println("Error: No cycles were entered!");
  }
  else{
    input = floor(input);
    // Gib die Eingabe aus
    Serial.print("You entered: ");
    Serial.println(input);
  }

  Serial.println("Starting Compression Test...");
  tareScale();

  Serial.println("Scale tared. Moving till touchdown...");
  setSpeed(slowTestSpeed*10);
  moveTillForce("down", touchdownForce);
  float specimenHeight = getPosition();

  float backupPoint = specimenHeight - 0.1;

  // back up from specimen
  String output = "Debug: BackupPoint: " + String(backupPoint) + ", CurrentPoint: " + String(getPosition());
  Serial.println(output);
  blockingMove(backupPoint);
  
  setSpeed(slowTestSpeed);
  moveTillForce("down", input);
  Serial.println("Test running...");
  
  holdForce(input, 100);
}  // end of pressTestForce()

// this function makes tiny steps to keep the force within a tolerance to the specified holding force
void holdForce(float holdingForce, float tolerance){
  while(digitalRead(eStopPin) == 1){
    if (waage_hasUpdate()) {
      float measuredForce = getScaleAndPosition();
      if (measuredForce > maxForce){
        stopMotor();
        digital_eStop = true;
        String output = "Stopped due to MaxForce; Measured Force:" + String(measuredForce, 0);
        Serial.println(output);
        break;
      }

      if (!(isMotorRunning())) {
        if (measuredForce < holdingForce - tolerance ){
          step_relative(step_size);
          String output = "Too little force; Measured Force:" + String(measuredForce, 0);
          Serial.println(output);
        }
        else if (measuredForce > holdingForce + tolerance ){
          step_relative(-step_size);
          String output = "Too much force; Measured Force:" + String(measuredForce, 0);
          Serial.println(output);
        }
      }

    }
#if debugRunCommands
    Serial.println("Run in blockingMove()");
#endif
  }
  
  stopMotor();
}  // end of holdForce()

// this function pulls the latest data from the load cell and 
// sends Load, Position and Time via serial comms
float getScaleAndPosition() {
  CRC32 crc;

  float measurement = LoadCell.getData();
  float position = getPosition();
  unsigned long timestamp = millis();

  // Rohdaten-String im CSV-Format (einfach zu parsen)
  String data = String(measurement, 2) + "," + 
                String(position, 2) + "," + 
                String(timestamp);

  // Prüfsumme (CRC32) berechnen
  //uint32_t checksum = CRC32::calculate(data.c_str(), data.length());
  crc.add(data.c_str(), data.length());
  uint32_t checksum = crc.calc();

  // Gesamtausgabe mit Start- und Endmarkierungen
  String output = "<" + data + "," + String(checksum, HEX) + ">";

  Serial.println(output);
  return measurement;
}

// this function pulls the latest data from the load cell and 
// sends it via serial comms
float getScaleMeasurement(){
  float measurement = LoadCell.getData();
  Serial.print("Load:");
  Serial.println(measurement);
  return measurement;
}

void clear_eStop(){
  if(digital_eStop ){
    digital_eStop = false;
    eStop_old = false;
    Serial.println("Info: Digital eStop cleared!");
  }
  else {
    Serial.println("Info: Digital eStop was clear.");
  }
}

void tareScale(){
  LoadCell.tare();
  Serial.println("Tare complete");
} // end of tareScale()

void setMotorSpeed(){
  float input = 0;
  Serial.println("Enter speed (in steps/second):");
  
  while(true){
    if (Serial.available() > 0) {
      input = Serial.parseFloat();
    }
    if(input != 0){
      break;
    }
  }

  if(input == 0){
    Serial.println("Error: No movement was entered!");
  }
  // Gib die Eingabe aus
  Serial.print("You entered: ");
  Serial.println(input);

  setSpeed(float(input));
} // end of setMotorSpeed()

// change the state of the automatic read out of the scale
void setAutoWaage(){
  autoWaage = !autoWaage;
  if(autoWaage){
    Serial.println("Info: Scale printout active!");
  }
  else{
    Serial.println("Info: Scale printout deactivated!");
  }
}

void moveRelativeMenu(){
  float input = 0;
  Serial.println("Enter relative distance (in mm):");
  
  while(true){
    if (Serial.available() > 0) {
      input = Serial.parseFloat();
    }
    if(input != 0){
      break;
    }
  }

  if(input == 0){
    Serial.println("Error: No movement was entered!");
  }
  else{
    // Gib die Eingabe aus
    Serial.print("You entered: ");
    Serial.println(input);

    setSpeed(maxSpeed);
    step_relative(input);
  }
  
}

void moveTillForce(String directionInput, float offsetForce = 100, float backUpDistance = 0){
  // check the direction input
  int8_t direction = 1;
  if (directionInput == "down"){
    direction = 1;
  }else if (directionInput == "up") {
    direction = -1;
  }else{
    Serial.println("Error: Wrong Direction Input");
  }

  // this idle loop waits for the next scale value
  while (!waage_hasUpdate()) {}

  // measure the current force, to substract it later
  float startForce = LoadCell.getData();
  Serial.print("Debug: startForce= ");
  Serial.println(startForce);

  float measurement = LoadCell.getData();
  float upperLimit = startForce + offsetForce;
  float lowerLimit = startForce - offsetForce;

  // move until force increases (or decreases) (or eStop is hit)
  moveToPosition(maxDistance * direction);

  while((measurement < upperLimit && measurement > lowerLimit) && digitalRead(eStopPin) == 1){
    if (waage_hasUpdate()) {
      measurement = LoadCell.getData();
      getScaleAndPosition();
    }
#if debugRunCommands
    Serial.println("Run in moveTillForce()");
#endif
  }
  stopMotor();
  Serial.println("Debug: Force reached!");

  if (!(backUpDistance == 0)){
    float forcePoint = getPosition();

    moveToPosition(forcePoint - backUpDistance);
  }

}  //end of moveTillForce()

void moveAbsoluteMenu(){
  float input = 0;
  Serial.println("Enter absolute point (in mm):");
  
  // this loop waits for user input
  while(true){
    if (Serial.available() > 0) {
      input = Serial.parseFloat();
    }
    if(input != 0){
      break;
    }
  }

  // 0 can occur if user enters a String that cannot be parsed into a number
  // therefore "0" is not a valid input yet
  if(input == 0){
    Serial.println("Info: No movement was entered!");
  }
  else{

    // Gib die Eingabe aus
    Serial.print("You entered: ");
    Serial.println(input);

    moveToPosition(input);
  }
}  // end of moveFast()

void home(){
  isHoming = true;

  Serial.println("Homing...");
  
  loosePosition();
  setSpeed(maxSpeed);
  moveToPosition(-maxDistance);

  // step backwards until endstop is hit
  while(digitalRead(endstopPin) == 0 && digitalRead(eStopPin) == 1){
    if (waage_hasUpdate()) {
      getScaleAndPosition();
    }
#if debugRunCommands
    Serial.println("Run 1 in home()");
#endif
  }
  stopMotor();
  // First Hit, zero the position
  setPosition(0);

  // step out of the sensor range
  blockingMove(2);

  // step backwards until endstop is hit
  moveToPosition(-1);

  while(digitalRead(endstopPin) == 0 && digitalRead(eStopPin) == 1){
    if (waage_hasUpdate()) {
      getScaleAndPosition();
    }
#if debugRunCommands
    Serial.println("Run 3 in home()");
#endif
  }
  stopMotor();
  // Second Hit, zero the position
  setPosition(0);

  // step out of the sensor range
  blockingMove(0.2);

  // set the home position
  setHomePosition(0);
  isHoming = false;
  Serial.println("System Homed!");
}  // end of home()

void blockingMove(float _pos){
  moveToPosition(_pos);

  while(isMotorRunning() && digitalRead(eStopPin) == 1){
    if (waage_hasUpdate()) {
      float measuredForce = getScaleAndPosition();
      if (measuredForce > maxForce){
        stopMotor();
        digital_eStop = true;
        String output = "Stopped due to MaxForce; Measured Force:" + String(measuredForce, 0);
        Serial.println(output);
      }
    }
#if debugRunCommands
    Serial.println("Run in blockingMove()");
#endif
  }
  
  stopMotor();
}  // end of blockingMove()
