////-----------------------------------------------------------------------Raw Imu read ------------------------------------------------
#include <Arduino.h>
#include <MPU9250_fixed.h>
#include <Wire.h>
#include <math.h>

// ขา I2C ของ ESP32-C3 SuperMini (ปรับเปลี่ยนได้ตามการต่อสาย)
#define SDA_PIN 8
#define SCL_PIN 9

// ที่อยู่ I2C ของ MPU-92/65 (ปกติเป็น 0x68 หรือ 0x69 หากต่อ AD0 ขึ้น VCC)
#define MPU_ADDR 0x68

// รีจิสเตอร์สำคัญของ MPU-9250
#define REG_WHO_AM_I   0x75
#define REG_PWR_MGMT_1 0x6B
#define REG_ACCEL_XOUT 0x3B

MPU9250 mpu;


//struct sva_axis {
//  float pos;
//  float velo;
//  float acc;
//}
//-------------------------S-V-A
struct suvat {
  float pos;
  float velo;
  float acc;

  uint32_t counting ;
  float mean , varieant;

  void reset() {
    counting = 0;
    mean , varieant = 0;
  }

  void push(float x){ // insert value from IMU here
    counting++;
    double delta = x - mean;
    mean += delta / (float)counting;
    float delta2 = x - mean;
    varieant += delta * delta2;
  }

  float getMean() {
    return (counting > 0) ? mean : 0.0;
  }

  float getVariaent(bool sample = true)const {
    if (counting < 2) return 0.0;
    return sample ? (varieant / (float)(counting - 1)) : (varieant / (float)counting);
  }

  float getStdDev(bool sample = true) const {
    return sqrt(getVariaent(sample));
  }
};
suvat X;
suvat past_X;
suvat post_X;
suvat Zn;
//suvat Y;
//suvat Z;
//-------------------------S-V-A
  
  uint32_t lastMicros = 0;
  float Xn_1 = 0;
  float dt;
  float Alpha, Beta, Gamma;
  float ax, ay, az;
  

// ฟังก์ชันเขียน 1 ไบต์ลงรีจิสเตอร์
void writeRegister(uint8_t reg, uint8_t data) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission();
}





//----------------------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  while (!Serial) {
    delay(10);
  }
  Wire.begin(SDA_PIN, SCL_PIN);

//------------------------------------------------------------------------------ Initial ค่า IMU ------------------------------------------------
  Serial.println("พร้อมอ่านค่าดิบ (Raw Data) จากเซ็นเซอร์แล้ว");
  if (!mpu.setup(0x68)) {
        while (1) {
            Serial.println("MPU connection failed. Check wiring or I2C address.");
            delay(5000);
        }
    }
    
  mpu.calibrateAccelGyro();
  mpu.calibrateMag();

  delay(1000);
  Serial.print("Mean is :");
  Serial.print(X.getMean());

  Serial.print(" Varrient is :");
  Serial.print(X.getVariaent());

  Alpha=0.20;
  Beta=0.1;
  Gamma=0.005f;
  Xn_1 = 20;

//  lastMicros = micros();
}
//Serial.print("Mean is :");
//Serial.print("Mean is :");




//---------------------------------------------------------------------## Void Loop ##-------------------------------- 
void loop() {

//----------------------------------------------------------------------imu statistics-------------------------------------------------------
//  double data_sample = 30.0;
//  float ax = mpu.getYaw() / data_sample;
//  float ay = mpu.getPitch()/ data_sample;
//  float az = mpu.getRoll() / data_sample;

//    float gx = rawGyroX / 131.0f;
//    float gy = rawGyroY / 131.0f;
//    float gz = rawGyroZ / 131.0f;

//  accelStats.addSample(ax, ay, az);

  //------------------------------------------------------------------------------IMU Raw read-------------------------------------------------
//  uint8_t rawBytes[14];
//
//  // อ่านข้อมูลดิบ 14 ไบต์: Accel(6) + Temp(2) + Gyro(6)
//  readRegisters(REG_ACCEL_XOUT, 14, rawBytes);
//
//  // รวม High Byte และ Low Byte เป็นเลขจำนวนเต็ม 16 บิต (แบบมีเครื่องหมาย +/-)
//  int16_t rawAccelX = (int16_t)((rawBytes[0] << 8) | rawBytes[1]);
//  int16_t rawAccelY = (int16_t)((rawBytes[2] << 8) | rawBytes[3]);
//  int16_t rawAccelZ = (int16_t)((rawBytes[4] << 8) | rawBytes[5]);
//
//  int16_t rawTemp   = (int16_t)((rawBytes[6] << 8) | rawBytes[7]);
//
//  int16_t rawGyroX  = (int16_t)((rawBytes[8] << 8) | rawBytes[9]);
//  int16_t rawGyroY  = (int16_t)((rawBytes[10] << 8) | rawBytes[11]);
//  int16_t rawGyroZ  = (int16_t)((rawBytes[12] << 8) | rawBytes[13]);

//  Serial.printf("Raw Accel -> X: %6d | Y: %6d | Z: %6d\n", rawAccelX, rawAccelY, rawAccelZ);
//  Serial.printf("Raw Gyro  -> X: %6d | Y: %6d | Z: %6d\n", rawGyroX, rawGyroY, rawGyroZ);
//  Serial.printf("Raw Temp  -> %6d\n", rawTemp);
//  Serial.println("--------------------------------------------------");
//  delay(100);





//-------------------------------------------------------------------------------IMU Hideki--------------------------------------------------
  if (mpu.update()) {
    
//    uint32_t now = micros();
    
//    lastMicros = now;
    static uint32_t prev_ms = millis();
    static uint32_t last_ms;
    last_ms = prev_ms;
    dt = 0.5;
        if (millis() > prev_ms + 100) { // Print every 25ms
          //-----------------------------------------------------------------Statistics-------------------
//          X.push((float)(mpu.getLinearAccX()*9.81));
//          Serial.print("Mean is :");
//          Serial.print(X.getMean());
//      
//          Serial.print(" Varrient is :");
//          Serial.println(X.getVariaent());
                    
//            print_roll_pitch_yaw();
//            print_LinearAccel();
//            print_Quaternion();
//            print_Euler();

//            float gx = rawGyroX / 131.0f;
//            float gy = rawGyroY / 131.0f;
//            float gz = rawGyroZ / 131.0f;
          
//  
//          float a = ((mpu.getLinearAccX()*9.81) > -1.962 && (mpu.getLinearAccX()*9.81) < 1.962) ? 0.0 : mpu.getLinearAccX()*9.81 ;
//          Serial.println(Xn);

          //--------------------------------------Measure data------------------------
          Zn.acc = mpu.getLinearAccX()*9.81;
          float Dummy = Zn.velo + (float)((Zn.acc) * dt);
          Zn.velo = Dummy;
          Dummy = Zn.pos + (float)(Zn.velo*dt) + (float)(0.5 * ((Zn.acc)) * dt * dt);
          Zn.pos = Dummy;

          Serial.print("Zn => ");
          Serial.print("acc: ");
          Serial.print(Zn.acc, 2);
          Serial.print(" | velo: ");
          Serial.print(Zn.velo, 2);
          Serial.print(" | pos: ");
          Serial.println(Zn.pos, 2);

          //--------------------------------------Model data--------------------------
          kalman_Update();
          Kalman_Predict();
          

          Serial.print("Kalman => ");
          Serial.print("acc: ");
          Serial.print(X.acc, 2);
          Serial.print(" | velo: ");
          Serial.print(X.velo, 2);
          Serial.print(" | pos: ");
          Serial.println(X.pos, 2);

          
          prev_ms = millis();
        }
    }
}


void kalman_Update() {
  X.acc = past_X.acc + (Gamma*(Zn.acc-past_X.acc)/(0.5*(dt*dt)));
  X.velo = past_X.velo + (Beta*(Zn.velo-past_X.velo)/(dt));
  X.pos = past_X.pos + (Alpha*(Zn.pos-past_X.pos));
}


void Kalman_Predict() {
  post_X.acc = X.acc;
  post_X.velo = X.velo + (X.acc*dt);
  post_X.pos = X.pos + (X.velo*dt) + (X.acc*0.5*dt*dt);

  past_X.acc = post_X.acc;
  past_X.velo = post_X.velo;
  past_X.pos = post_X.pos;
}



void Stat_collec() {
  
}

void SVA_Calculate() {
  
}

void print_roll_pitch_yaw() {
  Serial.print("RPY => ");
    Serial.print("Yaw: ");
    Serial.print(mpu.getYaw(), 2);
    Serial.print(" | Pitch: ");
    Serial.print(mpu.getPitch(), 2);
    Serial.print(" | Roll: ");
    Serial.println(mpu.getRoll(), 2);
}

void print_Euler() {
  Serial.print("Euler => ");
    Serial.print("X: ");
    Serial.print(mpu.getEulerX(), 2);
    Serial.print(" | Y: ");
    Serial.print(mpu.getEulerY(), 2);
    Serial.print(" | Z: ");
    Serial.println(mpu.getEulerZ(), 2);
}

void print_Quaternion() {
  Serial.print("Quater => ");
  Serial.print("X: ");
  Serial.print(mpu.getQuaternionX(), 2);
  Serial.print(" | Y: ");
  Serial.print(mpu.getQuaternionY(), 2);
  Serial.print(" | Z: ");
  Serial.print(mpu.getQuaternionZ(), 2);
  Serial.print(" | W: ");
  Serial.println(mpu.getQuaternionW(), 2);
}

void print_LinearAccel() {
  Serial.print("linear => ");
  Serial.print("X: ");
  Serial.print(mpu.getLinearAccX(), 2);
  Serial.print(" | Y: ");
  Serial.print(mpu.getLinearAccX(), 2);
  Serial.print(" | Z: ");
  Serial.println(mpu.getLinearAccX(), 2);
}

void mpu_output(int s) {
  if(s == 1){
    ax=mpu.getYaw();
    ay=mpu.getYaw();
    az=mpu.getRoll();
  }
  else if(s==2){
    ax=mpu.getEulerX();
    ay=mpu.getEulerY();
    az=mpu.getEulerZ();
  }
  else if(s==3) {
    ax=mpu.getLinearAccX();
    ay=mpu.getLinearAccY();
    az=mpu.getLinearAccZ();
  }
  else{
    ax=0.0;
    ay=0.0;
    az=0.0;
  }
}

//------------------------------------------------------------------  Clipboard  --------------------------------------------------------------------------------------------
//float getEulerX() const;
//float getEulerY() const;
//float getEulerZ() const;
//
//float getQuaternionX() const;
//float getQuaternionY() const;
//float getQuaternionZ() const;
//float getQuaternionW() const;

//            Serial.print("Mean is :");
//            Serial.print(accelStats.x.getMean(), 2);
//            Serial.print(accelStats.y.getMean(), 2);
//            Serial.println(accelStats.z.getMean(), 2);
//            
//            Serial.print("Varient is :");
//            Serial.print(accelStats.x.getVariaent(), 2);
//            Serial.print(accelStats.y.getVariaent(), 2);
//            Serial.println(accelStats.z.getVariaent(), 2);
