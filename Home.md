# Laboratory Report for Lab 9 of BAE305 Spring 2025
# Lab 9 – Take Control: The PID Feedback Controller
* By: Abbie Davidson, Jilly Fortwengler, and Natalie Willett
* April 9th, 2025

# Introduction

The goal of this lab was to implement a control system that maintains the robot a specified distance from an object. Using our circuit and code from lab 8, we modified our code with a potential-integral-derivative (PID) controller so our robot was able to maintain a distance from an object in front of it. Finally, we created a repository in github to store the lab report. This report is stored in this repository as a wiki.

# Materials
From our SparkFun Inventor’s kit:
- RedBoard
- Ultrasonic sensor
- Two motors
- Motor Driver

# Methods
## Assembly Procedures

**Part 1**

The first part of the lab required us to modify our robot sketch from Lab 8 to include a PID control using the distance measured by our ultrasonic sensor. To do this, we included the PID_V2 library in our code, created the PID instance, and initialized the PID. Then, we ran the PID and wrote the setpoint, measurement, and output values to the serial port. The source code (from Lab 8) before modifications is shown below figures 1 & 2 and the modified code is shown in Test Results. The hardware did not change from Lab 8, but a picture of our robot can be seen in figures 1 and 2.


<p align="center">
<img width=50% src="https://github.com/natwillett/BAE305-SP25-Lab-9/blob/main/Figure%201.png">
</p>
<p align="center">
  <em>Figure 1: Profile View of Robot</em>
</p>
<p align="center">
<img width=50% src="https://github.com/natwillett/BAE305-SP25-Lab-9/blob/main/Figure%202.png">
</p>
<p align="center">
  <em>Figure 2: Top View of Robot</em>
</p>


```cpp
#include <SoftwareSerial.h>


SoftwareSerial mySerial(2, 3); // HC-05 Tx connected to Arduino #2 & HC-05 Rx to Arduino #3


const byte numChars = 16;      
char receivedChars[numChars];  // an array to store the received data
char tempChars[numChars];


char botDir[numChars] = {0};         // char type variable for the direction of the robot
int botSpeed = 0;           //stores the speed of the whole robot
boolean newData = false;


//the right motor will be controlled by the motor A pins on the motor driver
const int AIN1 = 13;           //control pin 1 on the motor driver for the right motor
const int AIN2 = 12;            //control pin 2 on the motor driver for the right motor
const int PWMA = 11;            //speed control pin on the motor driver for the right motor


//the left motor will be controlled by the motor B pins on the motor driver
const int PWMB = 10;           //speed control pin on the motor driver for the left motor
const int BIN2 = 9;           //control pin 2 on the motor driver for the left motor
const int BIN1 = 8;           //control pin 1 on the motor driver for the left motor


const int trigPin = 6;        //trigger pin for distance snesor
const int echoPin = 7;        //echo pin for distance sensor
//const int RED = 5;
//const int GREEN = 4;




String botDirection;           //the direction that the robot will drive in (this change which direction the two motors spin in)
String motorSpeedStr;


int motorSpeed;               //speed integer for the motors
float duration, distance;     //duration and distance for the distance sensor


int counter = 0;


/********************************************************************************/
void setup()
{
  mySerial.begin(9600);       //Default Baud Rate for software serial communications


  //set the motor control pins as outputs
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);


  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
 
  //set the distance sensor trigger pin as output and the echo pin as input
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);


  // pinMode(RED,OUTPUT);
 // pinMode(GREEN,OUTPUT);


  Serial.begin(9600);           //begin serial communication with the computer
  //prompt the user to enter a command
  Serial.println("Enter a direction followed by speed.");
  Serial.println("f = forward, b = backward, r = turn right, l = turn left, s = stop");
  Serial.println("Example command: f 50 or s 0");
}


/********************************************************************************/
void loop()
{
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);


  duration = pulseIn(echoPin, HIGH);
  distance = (duration*340/10000)/2; // Units are cm
  counter = counter + 1;
  if (counter%200 == 0)
  {
    mySerial.print("Distance: ");
    mySerial.println(distance);
    Serial.print("Distance: ");
    Serial.println(distance);
    delayMicroseconds(100);
  }


  if (Serial.available() > 0)                         //if the user has sent a command to the RedBoard
  {
    botDirection = Serial.readStringUntil(' ');       //read the characters in the command until you reach the first space
    motorSpeedStr = Serial.readStringUntil('\n');           //read the characters in the command until you reach the second space
    motorSpeed = motorSpeedStr.toInt();
    Serial.print(botDirection);
    Serial.print(" ");
    Serial.println(motorSpeedStr);
  }


  recvWithEndMarker();
  if (newData == true)
  {
    strcpy(tempChars, receivedChars);
    parseData();
    botDirection = botDir;
    motorSpeed = botSpeed;
    newData = false;
    Serial.println(botDirection);
    Serial.println(motorSpeed);
  }


  if (distance > 10)
  {                                                     //if the switch is in the ON position
    if (botDirection == "f")                         //if the entered direction is forward
    {
      rightMotor(-motorSpeed);                                //drive the right wheel forward
      leftMotor(motorSpeed);                                 //drive the left wheel forward
//      digitalWrite(GREEN,HIGH);
//      digitalWrite(RED,LOW);
    }
    else if (botDirection == "b")                    //if the entered direction is backward
    {
      rightMotor(motorSpeed);                               //drive the right wheel forward
      leftMotor(-motorSpeed);                                //drive the left wheel forward
//      digitalWrite(GREEN,HIGH);
//      digitalWrite(RED,LOW);
    }
    else if (botDirection == "r")                     //if the entered direction is right
    {
      rightMotor(motorSpeed);                               //drive the right wheel forward
      leftMotor(motorSpeed);                                 //drive the left wheel forward
//      digitalWrite(GREEN,HIGH);
//      digitalWrite(RED,LOW);
    }
    else if (botDirection == "l")                   //if the entered direction is left
    {
      rightMotor(-motorSpeed);                                //drive the right wheel forward
      leftMotor(-motorSpeed);                                //drive the left wheel forward
//      digitalWrite(GREEN,HIGH);
//      digitalWrite(RED,LOW);
    }
    else if (botDirection == "s")
    {
      rightMotor(0);
      leftMotor(0);
//      digitalWrite(GREEN,LOW);
//      digitalWrite(RED,HIGH);
    }
  }
  else if (distance < 10)
  {
    if (botDirection == "b")
    {
      rightMotor(motorSpeed);                               //drive the right wheel forward
      leftMotor(-motorSpeed);                                //drive the left wheel forward
    }
    else
    {
      Serial.print("Object Detected at ");
      Serial.print(distance);
      Serial.println(" cm");
      rightMotor(0);                                  //turn the right motor off
      leftMotor(0);                                   //turn the left motor off
    }
  }
}
/********************************************************************************/
void rightMotor(int motorSpeed)                       //function for driving the right motor
{
  if (motorSpeed > 0)                                 //if the motor should drive forward (positive speed)
  {
    digitalWrite(AIN1, HIGH);                         //set pin 1 to high
    digitalWrite(AIN2, LOW);                          //set pin 2 to low
  }
  else if (motorSpeed < 0)                            //if the motor should drive backward (negative speed)
  {
    digitalWrite(AIN1, LOW);                          //set pin 1 to low
    digitalWrite(AIN2, HIGH);                         //set pin 2 to high
  }
  else                                                //if the motor should stop
  {
    digitalWrite(AIN1, LOW);                          //set pin 1 to low
    digitalWrite(AIN2, LOW);                          //set pin 2 to low
  }
  analogWrite(PWMA, abs(motorSpeed));                 //now that the motor direction is set, drive it at the entered speed
}


/********************************************************************************/
void leftMotor(int motorSpeed)                        //function for driving the left motor
{
  if (motorSpeed > 0)                                 //if the motor should drive forward (positive speed)
  {
    digitalWrite(BIN1, HIGH);                         //set pin 1 to high
    digitalWrite(BIN2, LOW);                          //set pin 2 to low
  }
  else if (motorSpeed < 0)                            //if the motor should drive backward (negative speed)
  {
    digitalWrite(BIN1, LOW);                          //set pin 1 to low
    digitalWrite(BIN2, HIGH);                         //set pin 2 to high
  }
  else                                                //if the motor should stop
  {
    digitalWrite(BIN1, LOW);                          //set pin 1 to low
    digitalWrite(BIN2, LOW);                          //set pin 2 to low
  }
  analogWrite(PWMB, abs(motorSpeed));                 //now that the motor direction is set, drive it at the entered speed
}


/********************************************************************************/
void recvWithEndMarker() {
    static byte ndx = 0;
    char endMarker = '\n';
    char rc;
    while (mySerial.available() > 0 && newData == false){
      rc = mySerial.read();
      if (rc != endMarker) {
        receivedChars[ndx] = rc;
        ndx++;
        if (ndx >= numChars){
          ndx = numChars - 1;
        }
      }
      else {
        receivedChars[ndx] = '\0'; // terminate the string
        ndx = 0;
        newData = true;
      }
    }
}
/*****************************************************************************************/
void parseData() {      // split the data into its parts


    char * strtokIndx; // this is used by strtok() as an index
    strtokIndx = strtok(tempChars," ");      // get the first part - the string
    strcpy(botDir, strtokIndx); // copy it to messageFromPC
 
    strtokIndx = strtok(NULL, " "); // this continues where the previous call left off
    //strcpy(botSpeed, strtokIndx); // Use this line for sending speed as text
    botSpeed = atoi(strtokIndx);     // Use this line for sending sepeed as an integer


}
 
```

**Part 2**

In the second part of the lab, we needed to incorporate the PID controller into the robot movement. The function needed to use the distance to determine movement direction and duration. To do this, we used a map function and created a series of if statements to decide what to send to the circuit. For example, if the ultrasonic sensor measured 50, but our set point was 10, our robot would determine that it needs to move forward until the distance away from the object is 10. Then, we adjusted our system by modifying three constants: Kp, Ki, and Kd. Increasing Kp made the robot respond to errors quicker, but often led to overshooting and instability. Ki worked to eliminate steady-state error, and Kd smoothed out the response by reacting to changes in error. The code we created can be found in test results.

**Part 3**

Our class was unable to do part three of this lab since we did not have the equipment to implement a wall follower. If we had completed this part of the lab, we would have adjusted our PID controller and the orientation of the ultrasonic sensor to maintain a set distance away from a wall. We would have had to change our code so that the wheels could move at different speeds depending on the output from the PID.


## Test Equipment

- A computer running Arduino IDE
- Chrome browser

## Test Procedures

**Part 1**

To test if the code from part one was working correctly, we ran our code in Arduino IDE while connected to our circuit. Then, we observed the output from the serial monitor to confirm there weren’t any compilation errors and that the measurement, setpoint, and output were displaying. We also confirmed that our distance sensor was operating correctly by measuring the distance it was reporting.

**Part 2**

To test our system that now has PID control, we set up our robot at a distance greater than 10 cm away from a wall. Then, we would run our code, which told the robot to move forward until it was within 10 cm from the wall. Then the robot was supposed to move backward. After we ran the code, we would observe the behavior of the robot. While testing in part 2, we ran into an issue with one motor. It would only move backward when an object with 10 cm of the ultrasonic sensor, but it would not move forward under any circumstance. One motor worked properly, and the code to control both motors was practically the same. We knew the problem was in the code and not the motor, because we disconnected our motor and plugged in a known working motor and it experienced the same problem. We had Dr. Jarro help us troubleshoot and he was unable to find the problem.

Aside from that issue, we would iteratively test and tune our system by changing the constants Kp, Ki, and Kd. As previously mentioned, these three constants changed the behavior of the robot in response to errors. Increasing Kp made the robot respond to errors quicker, but caused it to overshoot and become unstable. Ki worked to eliminate steady-state error and Kd smoothed out the response to changes in error. We were happy with our robot when it responded quickly, efficiently, and smoothly with very little mistakes. We wanted it to move forward until it was 10 cm away from the wall and for it to move backward when it got too close.

**Part 3**

We were not able to implement a wall follower since we did not have access to the required equipment. However, if we were to successfully modify our code to include a wall follower, we would have tested it by placing a wall in front of the distance sensor. Then, we would move the wall forward and backward to observe the behavior of the robot. We want it to maintain a constant distance away, so if the robot could not meet that requirement, we would have changed our code in response to its failure.

# Test Results

**Part 1**

For Part 1, we modified existing code to implement a PID control using the distance measurement from the ultrasonic sensor. As discussed in test procedures, we observed the output from the serial monitor to make sure all values were displayed correctly with our altered code and we had no compilation errors. Our altered code for this portion of the lab is shown below. 

```cpp


#include <PID_v2.h>  // inclue the PID library downloaded from Arduino IDE


PID myPID(&measurement, &output, &setpoint, Kp, Ki, Kd, DIRECT);   //create a PID instance that connects the variables


//the right motor will be controlled by the motor A pins on the motor driver
const int AIN1 = 13;           //control pin 1 on the motor driver for the right motor
const int AIN2 = 12;            //control pin 2 on the motor driver for the right motor
const int PWMA = 11;            //speed control pin on the motor driver for the right motor


//the left motor will be controlled by the motor B pins on the motor driver
const int PWMB = 10;           //speed control pin on the motor driver for the left motor
const int BIN2 = 9;           //control pin 2 on the motor driver for the left motor
const int BIN1 = 8;           //control pin 1 on the motor driver for the left motor


int switchPin = 7;             //switch to turn the robot on and off


const int driveTime = 100;      //this is the number of milliseconds that it takes the robot to drive 1 inch
                               //it is set so that if you tell the robot to drive forward 25 units, the robot drives about 25 inches


const int turnTime = 8;        //this is the number of milliseconds that it takes to turn the robot 1 degree
                               //it is set so that if you tell the robot to turn right 90 units, the robot turns about 90 degrees


                               //Note: these numbers will vary a little bit based on how you mount your motors, the friction of the
                               //surface that your driving on, and fluctuations in the power to the motors.
                               //You can change the driveTime and turnTime to make them more accurate


const int trigPin = 6;
const int echoPin =7;




float duration, distance;


String botDirection;           //the direction that the robot will drive in (this change which direction the two motors spin in)
//String distance;               //the distance to travel in each direction
String speed;
/********************************************************************************/
void setup()
{


myPID.SetTunings(Kp, Ki, Kd);    //tune PID to initialize the mode to be automatic
myPID.SetMode(AUTOMATIC);


 // pinMode(switchPin, INPUT_PULLUP);   //set this as a pullup to sense whether the switch is flipped


  //set the motor control pins as outputs
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);


  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);


  Serial.begin(9600);           //begin serial communication with the computer


  //prompt the user to enter a command
  Serial.println("Enter a direction followed by a speed.");
  Serial.println("f = forward, b = backward, r = turn right, l = turn left");
  Serial.println("1 = low, 2 = medium, 3 = fast");
  Serial.println("Example command: f 2 ");


  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
}


/********************************************************************************/
void loop()
{
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);


  duration = pulseIn(echoPin, HIGH);
  distance = (duration*.0343)/2;
  Serial.print("Distance: ");
  Serial.println(distance);
  delay(100);




myPID.Compute(); //computes the output of the PID according to the tuning and inputs and write the output to its pointer.


Serial.print(setpoint);
Serial.print(" ");
Serial.print(measurement=distance);
Serial.print(" ");
Serial.println(output);




if (distance > 10)
  {                                                   //if the switch is in the ON position
    if (Serial.available() > 0)                         //if the user has sent a command to the RedBoard
   
      botDirection = Serial.readStringUntil(' ');       //read the characters in the command until you reach the first space
      //distance = Serial.readStringUntil(' ');          
      speed = Serial.readStringUntil(' ');//read the characters in the command until you reach the double space


      //print the command that was just received in the serial monitor
      Serial.print(botDirection);
      Serial.print(" ");
      Serial.println(speed);


       int mSpeed = 0;
       if (speed == "1")
       {
        mSpeed = 100; // Set low speed
      }
       else if (speed == "2")
       {
        mSpeed = 125; // Set medium speed
      }
      else if (speed == "3")
      {
        mSpeed = 200; // Set high speed
      }


      if (botDirection == "f")                         //if the entered direction is forward
      {
        rightMotor(mSpeed);                                //drive the right wheel forward
        leftMotor(mSpeed);                                 //drive the left wheel forward
        //delay(driveTime * distance.toInt());            //drive the motors long enough travel the entered distance
       // rightMotor(0);                                  //turn the right motor off
        //leftMotor(0);                                   //turn the left motor off
      }
      else if (botDirection == "b")                    //if the entered direction is backward
      {
        rightMotor(-1 *mSpeed);                               //drive the right wheel forward
        leftMotor(-1 * mSpeed);                                //drive the left wheel forward
       // delay(driveTime * distance.toInt());            //drive the motors long enough travel the entered distance
       // rightMotor(0);                                  //turn the right motor off
       // leftMotor(0);                                   //turn the left motor off
      }
      else if (botDirection == "r")                     //if the entered direction is right
      {
        rightMotor(-mSpeed);                               //drive the right wheel forward
        leftMotor(mSpeed);                                 //drive the left wheel forward
       // delay(turnTime * distance.toInt());             //drive the motors long enough turn the entered distance
        //rightMotor(0);                                  //turn the right motor off
        //leftMotor(0);                                   //turn the left motor off
      }
      else if (botDirection == "l")                   //if the entered direction is left
      {
        rightMotor(mSpeed);                                //drive the right wheel forward
        leftMotor(-mSpeed);                                //drive the left wheel forward
       // delay(turnTime * distance.toInt());             //drive the motors long enough turn the entered distance
        //rightMotor(0);                                  //turn the right motor off
       // leftMotor(0);                                   //turn the left motor off
      }
    }
 
 else
  {
   rightMotor(0);                                  //turn the right motor off
   leftMotor(0);                                   //turn the left motor off
  }
}


/********************************************************************************/
void rightMotor(int motorSpeed)                       //function for driving the right motor
{
  if (motorSpeed > 0)                                 //if the motor should drive forward (positive speed)
  {
    digitalWrite(AIN1, HIGH);                         //set pin 1 to high
    digitalWrite(AIN2, LOW);                          //set pin 2 to low
  }
  else if (motorSpeed < 0)                            //if the motor should drive backward (negative speed)
  {
    digitalWrite(AIN1, LOW);                          //set pin 1 to low
    digitalWrite(AIN2, HIGH);                         //set pin 2 to high
  }
  else                                                //if the motor should stop
  {
    digitalWrite(AIN1, LOW);                          //set pin 1 to low
    digitalWrite(AIN2, LOW);                          //set pin 2 to low
  }
  analogWrite(PWMA, abs(motorSpeed));                 //now that the motor direction is set, drive it at the entered speed
}


/********************************************************************************/
void leftMotor(int motorSpeed)                        //function for driving the left motor
{
  if (motorSpeed > 0)                                 //if the motor should drive forward (positive speed)
  {
    digitalWrite(BIN1, HIGH);                         //set pin 1 to high
    digitalWrite(BIN2, LOW);                          //set pin 2 to low
  }
  else if (motorSpeed < 0)                            //if the motor should drive backward (negative speed)
  {
    digitalWrite(BIN1, LOW);                          //set pin 1 to low
    digitalWrite(BIN2, HIGH);                         //set pin 2 to high
  }
  else                                                //if the motor should stop
  {
    digitalWrite(BIN1, LOW);                          //set pin 1 to low
    digitalWrite(BIN2, LOW);                          //set pin 2 to low
  }
  analogWrite(PWMB, abs(motorSpeed));                 //now that the motor direction is set, drive it at the entered speed
}


```

**Part 2**

For Part 2, we implemented the PID controller into the robot movement so that when an object is put in front, the robot will move to maintain the setpoint, or desired distance. Our modified code for this section is shown below. 

```cpp


#include <PID_v2.h>  // inclue the PID library downloaded from Arduino IDE




double setpoint = 15;             // sets values as double to inclue numbers with decimal points   setpoint is 10cm
double measurement;
double output;
double Kp = 0.5; //proportional gain
double Ki = 0.005; //integral gain
double Kd = 0;   //derivative gain


PID myPID(&measurement, &output, &setpoint, Kp, Ki, Kd, DIRECT);   //create a PID instance that connects the variables




//the right motor will be controlled by the motor A pins on the motor driver
const int AIN1 = 13;           //control pin 1 on the motor driver for the right motor
const int AIN2 = 12;            //control pin 2 on the motor driver for the right motor
const int PWMA = 11;            //speed control pin on the motor driver for the right motor


//the left motor will be controlled by the motor B pins on the motor driver
const int PWMB = 10;           //speed control pin on the motor driver for the left motor
const int BIN2 = 9;           //control pin 2 on the motor driver for the left motor
const int BIN1 = 8;           //control pin 1 on the motor driver for the left motor


int switchPin = 7;             //switch to turn the robot on and off


const int driveTime = 100;      //this is the number of milliseconds that it takes the robot to drive 1 inch
                               //it is set so that if you tell the robot to drive forward 25 units, the robot drives about 25 inches


const int turnTime = 8;        //this is the number of milliseconds that it takes to turn the robot 1 degree
                               //it is set so that if you tell the robot to turn right 90 units, the robot turns about 90 degrees


                               //Note: these numbers will vary a little bit based on how you mount your motors, the friction of the
                               //surface that your driving on, and fluctuations in the power to the motors.
                               //You can change the driveTime and turnTime to make them more accurate


const int trigPin = 6;
const int echoPin =7;




float duration, distance;


String botDirection;           //the direction that the robot will drive in (this change which direction the two motors spin in)
//String distance;               //the distance to travel in each direction
String speed;
/********************************************************************************/
void setup()
{


  myPID.SetTunings(Kp, Ki, Kd);    //tune PID to initialize the mode to be automatic
  myPID.SetMode(AUTOMATIC);


  //set the motor control pins as outputs
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);


  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);


  Serial.begin(9600);           //begin serial communication with the computer


  //prompt the user to enter a command
  //Serial.println("Enter a direction followed by a speed.");
  //Serial.println("f = forward, b = backward, r = turn right, l = turn left");
  //Serial.println("1 = low, 2 = medium, 3 = fast");
  //Serial.println("Example command: f 2 ");


  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
}


/********************************************************************************/
void loop()
{
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);


  duration = pulseIn(echoPin, HIGH);
  distance = (duration*.0343)/2;
  delay(10);


  measurement = distance;
  myPID.Compute(); //computes the output of the PID according to the tuning and inputs and write the output to its pointer.


  int PIDoutput = map(output, 0, 255, 100, 255); // minvalue of arduino is 0, but doesnt move until 100 so new minvalue is 100. max is 255.
  int mSpeed = PIDoutput ;


  Serial.print(setpoint);
  Serial.print(" ");
  Serial.print(measurement);
  Serial.print(" ");
  Serial.println(mSpeed);


  if (distance > setpoint)
  {                      
   
    rightMotor(mSpeed);                                //drive the right wheel forward
    leftMotor(mSpeed);                                 //drive the left wheel forward      
  }
  else
  {  
    rightMotor(-mSpeed);                               //drive the right wheel backward
    leftMotor(-mSpeed);
  }    


}
/********************************************************************************/
void rightMotor(int motorSpeed)                       //function for driving the right motor
{
  if (motorSpeed > 0);                                 //if the motor should drive forward (positive speed)
  {
    digitalWrite(AIN1, HIGH);                         //set pin 1 to high
    digitalWrite(AIN2, LOW);                          //set pin 2 to low
  }
  if (motorSpeed < 0)                            //if the motor should drive backward (negative speed)
  {
    digitalWrite(AIN1, LOW);                          //set pin 1 to low
    digitalWrite(AIN2, HIGH);                         //set pin 2 to high
  }
  else                                                //if the motor should stop
  {
    digitalWrite(AIN1, LOW);                          //set pin 1 to low
    digitalWrite(AIN2, LOW);                          //set pin 2 to low
  }
  analogWrite(PWMA, abs(motorSpeed));                 //now that the motor direction is set, drive it at the entered speed
}




/********************************************************************************/
void leftMotor(int motorSpeed)                        //function for driving the left motor
{
  if (motorSpeed > 0)                                 //if the motor should drive forward (positive speed)
  {
    digitalWrite(BIN1, HIGH);                         //set pin 1 to high
    digitalWrite(BIN2, LOW);                          //set pin 2 to low
  }
  else if (motorSpeed < 0)                            //if the motor should drive backward (negative speed)
  {
    digitalWrite(BIN1, LOW);                          //set pin 1 to low
    digitalWrite(BIN2, HIGH);                         //set pin 2 to high
  }
  else                                                //if the motor should stop
  {
    digitalWrite(BIN1, LOW);                          //set pin 1 to low
    digitalWrite(BIN2, LOW);                          //set pin 2 to low
  }
  analogWrite(PWMB, abs(motorSpeed));                 //now that the motor direction is set, drive it at the entered speed
}



```

**Part 3**

For part 3, we were going to modify the PID controller and the orientation of the ultrasonic sensor so our system would follow a wall and maintain the same distance while it moves forward or backward. However, we were unable to complete this portion of the lab due to the lab not having some materials that would be necessary.

# Discussion

For this lab report, we worked on implementing a control system that maintains our robot a specified distance from an object using a PID controller on the arduino. PID is a proportional-integral-derivative controller, which is an advanced feedback control method. Our feedback loop is shown in figure 3 below. 

<p align="center">
<img width=50% src="https://github.com/natwillett/BAE305-SP25-Lab-9/blob/main/Figure%20X.png">
</p>
<p align="center">
  <em>Figure 3: Feedback Loop</em>
</p>


In this setup, the setpoint represents the distance we want the robot to maintain from the wall. So our ultrasonic sensor reads the value from the process (our process is our sensor, wheels, and motor driver), and gives us a real measured value. Our system takes the setpoint and subtracts the real value from it to get the error value. If our robot is too close to the wall, the error value will be positive (for example, if our setpoint is 15 and our ultrasonic sensor measures 5, our error will be 15-5 which is +10). If the error value is positive, the robot will move backwards away from the wall to try to get the real value as close to the setpoint as possible. If our robot is too far away, the error will be negative and we will move forward. For our purposes we made the setpoint 11 cm.

PID is made up of three parts, the amplifier (Kp), the integrator (Ki), and a differentiator (Kd). These three parts are added together to form the output. The amplifier is the constant Kp multiplied by error, the integrator is the constant Ki times the cumulative sum of the error over time (area under the curve), and the differentiator is the rate of change of the error multiplied by the constant Kd. This output, which is the speed in our case, should be between the minimum speed we found in lab 8 (72), and the maximum speed allowed by the arduino (255). We used the PID_V2 Arduino library, which allowed us to define the setpoint, measurement, and output as pointer variables and use ``` .Compute()``` to update the output value in each loop iteration. This output goes to the actuator, which in our system includes the motor driver and wheels, creating a continuous feedback loop.

From the results of this lab, we learned how each of the PID constants affect the robot’s behavior. While our code specifically was not able to make the robot respond accurately, we learned from those around us who were testing their values. Increasing Kp made the robot respond faster to errors, but could lead to overshooting and instability. Ki helped eliminate steady-state error, and Kd smoothed out the response by reacting to changes in error. We saw the trade-offs between responsiveness and stability, and through tuning, we were able to achieve smoother, more accurate motion. 

# Conclusion

We used a PID controller on the robot to move automatically to adjust the distance to the setpoint. The feedback loop adjusted the control output based on the distance error calculated, its integral, and derivative to minimize the difference.This means as the robot measures distance, it calculates the error between the measured distance value and setpoint distance to determine how far to move to minimize this error to zero. We adjusted the constants associated with the PID controller that contributed to stability and precision. 
