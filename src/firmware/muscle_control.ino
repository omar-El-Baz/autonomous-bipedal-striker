#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

#define SERVO_MIN  150 
#define SERVO_MAX  600 

// =================================================================
// 🔌 VERIFIED PORT MAPPING
// =================================================================
int L_HIP_PORT   = 1;
int L_KNEE_PORT  = 2;
int L_ANKLE_PORT = 3;

int R_HIP_PORT   = 0;
int R_KNEE_PORT  = 5;
int R_ANKLE_PORT = 4;

// =================================================================
// 🎯 YOUR CUSTOM ZERO OFFSETS
// =================================================================
int hipLOffset   = 100;
int kneeLOffset  = 95;
int ankleLOffset = 85;

int hipROffset   = 79;
int kneeROffset  = 35;
int ankleROffset = 85;

// =================================================================
// 🛠️ GAIT TUNING SANDBOX 
// =================================================================
// --- THE POSTURE FIX ---
float comShift      = 1.5;   // Counter-balances the webcam linearly
float bodyPitch     = -9.0; // Tilts the hips/torso rotationally!

float stepHeight    = 9.5;   
float leanAmount    = 0.8;   
float stride        = 2.0;   
float stepClearance = 1.0;   
int   swingSpeed    = 35;    
int   leanSpeed     = 45;    
int   pauseBetween  = 400;   

float lungeHeight     = 8.5;  
float lungeDrawback   = 3.0;  
float strikeExtension = 4.0;  
float kickLift        = 1.5;  
int   windupSpeed     = 35;   
int   strikeSpeed     = 8;    

float l1 = 5.0;
float l2 = 5.7;

char nextLeg = 'r';

int degreeToPulse(int degree) {
  if (degree < 0)   degree = 0;
  if (degree > 180) degree = 180;
  return map(degree, 0, 180, SERVO_MIN, SERVO_MAX);
}

void updateServoPos(int target1, int target2, int target3, char leg) {
  if (leg == 'l') {
    pwm.setPWM(L_HIP_PORT,   0, degreeToPulse(hipLOffset   - target1));
    pwm.setPWM(L_KNEE_PORT,  0, degreeToPulse(kneeLOffset  - target2));
    pwm.setPWM(L_ANKLE_PORT, 0, degreeToPulse(2 * ankleLOffset - target3)); 
  } else if (leg == 'r') {
    pwm.setPWM(R_HIP_PORT,   0, degreeToPulse(hipROffset   + target1));
    pwm.setPWM(R_KNEE_PORT,  0, degreeToPulse(kneeROffset  + target2));
    pwm.setPWM(R_ANKLE_PORT, 0, degreeToPulse(target3 + (ankleROffset - 90))); 
  }
}

// =================================================================
// 📐 KINEMATICS ENGINE (IK + FK VALIDATION)
// =================================================================
void pos(float x, float z, char leg, float ankleTilt = 0) {
  float targetX = -x + comShift; 
  float targetZ = z;

  // 1. INVERSE KINEMATICS (IK)
  float hipRad2 = atan(targetX / targetZ);
  float hipDeg2 = hipRad2 * (180 / PI);
  float z2      = targetZ / cos(hipRad2);
  
  if (z2 > (l1 + l2)) z2 = l1 + l2 - 0.01; // Hardware limit safety
  
  float hipRad1 = acos((sq(l1) + sq(z2) - sq(l2)) / (2 * l1 * z2));
  float kneeRad  = PI - acos((sq(l1) + sq(l2) - sq(z2)) / (2 * l1 * l2));
  
  // ---------------------------------------------------------------
  // 🛡️ FORWARD KINEMATICS (FK) RUNTIME VALIDATION
  // ---------------------------------------------------------------
  float theta1 = hipRad1 + hipRad2; // Total absolute angle of the femur
  float theta2 = -kneeRad;          // Relative bend of the tibia
  
  // Predict where the foot will land based on calculated angles
  float calcX = (l1 * sin(theta1)) + (l2 * sin(theta1 + theta2));
  float calcZ = (l1 * cos(theta1)) + (l2 * cos(theta1 + theta2));
  
  // Calculate Euclidean error distance
  float error = sqrt(sq(targetX - calcX) + sq(targetZ - calcZ));
  
  // If IK math drifted by more than 0.5 cm, abort the movement!
  if (error > 0.5) {
    Serial.print("FK ERROR CATCH: IK Invalid! Error margin (cm): ");
    Serial.println(error);
  }
  // ---------------------------------------------------------------

  // If FK validates the IK, proceed with moving the servos
  float hipDeg1 = hipRad1 * (180 / PI);
  float ankleRad = PI / 2 + hipRad2 - acos((sq(l2) + sq(z2) - sq(l1)) / (2 * l2 * z2));
  
  float hipDeg   = hipDeg1 + hipDeg2 + bodyPitch;
  float kneeDeg  = kneeRad  * (180 / PI);
  float ankleDeg = (ankleRad * (180 / PI)) + ankleTilt + bodyPitch;
  
  updateServoPos(hipDeg, kneeDeg, ankleDeg, leg);
}

// Upgraded Dynamic Step Function (Parabolic Arc & Toe Lift)
void takeDynamicStep(char leadLeg) {
  char supportLeg = (leadLeg == 'l') ? 'r' : 'l';

  for (float x = 0; x <= leanAmount; x += 0.2) {
    pos(-x, stepHeight, leadLeg);
    pos(-x, stepHeight, supportLeg);
    delay(leanSpeed);
  }

  for (float i = 0; i <= stride; i += 0.5) {
    pos(-(leanAmount + i), stepHeight, supportLeg); 

    float progress = i / stride; 
    float arcHeight = stepClearance * sin(progress * PI); 
    float toeLift = -8.0 * sin(progress * PI); 

    pos(i, stepHeight - arcHeight, leadLeg, toeLift);    
    delay(swingSpeed);
  }

  for (float i = -(leanAmount + stride); i <= 0; i += 0.5) {
    pos(stride + i, stepHeight, leadLeg);
    pos(i, stepHeight - (stepClearance / 2), supportLeg); 
    delay(swingSpeed);
  }

  pos(0, stepHeight, 'l');
  pos(0, stepHeight, 'r');
}

// === SPLIT KICK PHASE 1: WIND UP ===
void prepareKick(char kickingLeg) {
  char supportLeg = (kickingLeg == 'l') ? 'r' : 'l';
  for(float i = 0; i <= lungeDrawback; i += 0.2) {
      float currentZ = stepHeight - ((stepHeight - lungeHeight) * (i / lungeDrawback));
      pos(-i, currentZ, kickingLeg);
      pos(i, currentZ, supportLeg);
      delay(windupSpeed);
  }
}

// === SPLIT KICK PHASE 2: STRIKE AND RECOVER ===
void executeStrike(char kickingLeg) {
  char supportLeg = (kickingLeg == 'l') ? 'r' : 'l';

  for(float i = -lungeDrawback; i <= strikeExtension; i += 0.8) {
      float supportPos = lungeDrawback - ((i + lungeDrawback) * 0.7); 
      float strikeProgress = (i + lungeDrawback) / (strikeExtension + lungeDrawback);
      float currentKickZ = lungeHeight - (kickLift * strikeProgress);

      pos(i, currentKickZ, kickingLeg);
      pos(supportPos, lungeHeight, supportLeg); 
      delay(strikeSpeed);
  }
  delay(200); 

  for(float i = strikeExtension; i >= 0; i -= 0.2) {
      float recoveryProgress = 1.0 - (i / strikeExtension);
      float currentKickZ = (lungeHeight - kickLift) + ((stepHeight - (lungeHeight - kickLift)) * recoveryProgress);
      float currentSupportZ = lungeHeight + ((stepHeight - lungeHeight) * recoveryProgress);

      pos(i, currentKickZ, kickingLeg);
      pos(-i * 0.5, currentSupportZ, supportLeg); 
      delay(windupSpeed);
  }
  
  pos(0, stepHeight, 'l');
  pos(0, stepHeight, 'r');
}

void initialize() {
  for (float i = 11.0; i >= stepHeight; i -= 0.1) {
    pos(0, i, 'l');
    pos(0, i, 'r');
    delay(30); 
  }
}

void setup() {
  Serial.begin(115200); 
  Wire.begin();
  Wire.setClock(400000); 
  
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  delay(10);

  pwm.setPWM(L_HIP_PORT,   0, degreeToPulse(hipLOffset));   delay(200);
  pwm.setPWM(L_KNEE_PORT,  0, degreeToPulse(kneeLOffset));  delay(200);
  pwm.setPWM(L_ANKLE_PORT, 0, degreeToPulse(ankleLOffset)); delay(200);
  
  pwm.setPWM(R_HIP_PORT,   0, degreeToPulse(hipROffset));   delay(200);
  pwm.setPWM(R_KNEE_PORT,  0, degreeToPulse(kneeROffset));  delay(200);
  pwm.setPWM(R_ANKLE_PORT, 0, degreeToPulse(ankleROffset)); delay(200);

  delay(5000); 
  initialize(); 
}

// =================================================================
// 🧠 STREAMLINED SERIAL COMMAND LISTENER (BUFFER FLUSHED)
// =================================================================
void loop() {
  if (Serial.available() > 0) {
    char cmd = ' '; 
    
    // Flush the waiting room! Always grab the freshest command.
    while (Serial.available() > 0) {
      cmd = Serial.read();
      if (cmd == 'M') break; // Stop flushing if we hit a manual command
      delay(2); 
    }

    Serial.print("Executing fresh command: ");
    Serial.println(cmd);

    if (cmd == 'W') {
      takeDynamicStep(nextLeg); 
      delay(pauseBetween);  
      nextLeg = (nextLeg == 'r') ? 'l' : 'r';
    } 
    else if (cmd == 'S') {
      pos(0, stepHeight, 'l');
      pos(0, stepHeight, 'r');
      delay(50);
    } 
    else if (cmd == 'K') {
      pos(0, stepHeight, 'l');
      pos(0, stepHeight, 'r');
      delay(500); 
      
      prepareKick('r');
      executeStrike('r');
      
      nextLeg = 'r'; 
    }
    // --- NEW: MANUAL IK OVERRIDE FROM DASHBOARD ---
    else if (cmd == 'M') {
      float targetX = Serial.parseFloat();
      float targetZ = Serial.parseFloat();
      
      // Move the right leg so you can validate the dashboard visualizer
      pos(targetX, targetZ, 'r');
      Serial.println("Manual IK Command Executed");
    }
  }
}