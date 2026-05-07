 
#include <SimpleFOC.h>
BLDCMotor motor = BLDCMotor(7);   // 极对数
BLDCDriver3PWM driver = BLDCDriver3PWM(35,34,33);

MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);  //SPI接口和I2C接口，打开一个屏蔽一个即可
//INA181A2IDBVR A2表示增益倍数50
LowsideCurrentSense current_sense = LowsideCurrentSense(0.005f, 50, 2, 3, 4);

Commander command = Commander(Serial);
void onMotor(char* cmd){ command.motor(&motor, cmd); }
void doTarget(char* cmd){ command.scalar(&motor.target, cmd); }  //只接收目标值
void scanI2C() {
  Serial.println("Scanning...");
  for (byte i = 1; i < 127; i++) {
    Wire.beginTransmission(i);
    if (Wire.endTransmission() == 0) {
      Serial.print("Found: 0x");
      Serial.println(i, HEX);
    }
  }
}


void setup() {
  Serial.begin(921600);
  Wire.setClock(400000);
  Wire.begin(37, 36);  // 你现在这个是能通信的
  sensor.init();
  motor.linkSensor(&sensor);
  driver.init();
  driver.voltage_power_supply = 12;
  current_sense.linkDriver(&driver);

  motor.voltage_sensor_align = 0.8;   //零点校准对齐电压，默认为3，大功率电机设置小比如0.5-1,小功率设置大比如2-3,
  motor.motion_downsample = 0;    //控制motor.move()的执行频率，设置为0表示每次主循环都执行

  //////////////////////////////////////////////////////////////////////////////////////
  // control loop type and torque mode 
  motor.torque_controller = TorqueControlType::foc_current;
  motor.controller = MotionControlType::angle;
  motor.motion_downsample = 0.0;

  // velocity loop PID
  motor.PID_velocity.P = 0.8;
  motor.PID_velocity.I = 3.0;
  motor.PID_velocity.D = 0.0;
  motor.PID_velocity.output_ramp = 100.0;
  motor.PID_velocity.limit = 100.0;
  // Low pass filtering time constant 
  motor.LPF_velocity.Tf = 0.0;
  // angle loop PID
  motor.P_angle.P = 20.0;
  motor.P_angle.I = 0.0;
  motor.P_angle.D = 0.0;
  motor.P_angle.output_ramp = 0.0;
  motor.P_angle.limit = 100.0;
  // Low pass filtering time constant 
  motor.LPF_angle.Tf = 0.0;
  // current q loop PID 
  motor.PID_current_q.P = 0.2;
  motor.PID_current_q.I = 0.001;
  motor.PID_current_q.D = 0.0;
  motor.PID_current_q.output_ramp = 0.0;
  motor.PID_current_q.limit = 7.0;
  // Low pass filtering time constant 
  motor.LPF_current_q.Tf = 0.02;
  // current d loop PID
  motor.PID_current_d.P = 0.2;
  motor.PID_current_d.I = 0.001;
  motor.PID_current_d.D = 0.0;
  motor.PID_current_d.output_ramp = 0.0;
  motor.PID_current_d.limit = 7.0;
  // Low pass filtering time constant 
  motor.LPF_current_d.Tf = 0.02;
  // Limits 
  motor.velocity_limit = 100.0;
  motor.voltage_limit = 7.0;
  motor.current_limit = 50.0;
  // pwm modulation settings 
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.modulation_centered = 1.0;
  //////////////////////////////////////////////////////////////////////////////////////
   // use monitoring with serial for motor init
  // monitoring port
  // comment out if not needed
  motor.useMonitoring(Serial);
  motor.monitor_variables = _MON_VEL;  //_MON_CURR_Q | _MON_CURR_D; // monitor the two currents d and q
  motor.monitor_downsample = 0;    //设置为0表示不上传参数。如果不设置为0，默认上传4个参数
  /////
  motor.linkDriver(&driver);
  motor.init();
  current_sense.init();
  motor.linkCurrentSense(&current_sense);

  motor.initFOC();
  motor.target = 0;
  command.add('M', onMotor, (char *)"motor");   //与studio交互的配置2共3处
  command.add('T', doTarget,(char *)"target");  //接收电机的运动指令
  Serial.println("Motor ready,Current Control Low_side Mode.");

  _delay(1000);
}

void loop() {
  // 编码器检测
  // sensor.update();
  // Serial.print(sensor.getAngle());
  // Serial.print("\t");
  // Serial.println(sensor.getVelocity());
  // delay(100);

  // 相电流检测检测
  motor.loopFOC();
  motor.move();
  motor.monitor();
    // PhaseCurrent_s currents = current_sense.getPhaseCurrents();
    // Serial.print(currents.a*1000); // milli Amps
    // Serial.print("\t");
    // Serial.print(currents.b*1000); // milli Amps
    // Serial.print("\t");
    // Serial.println(currents.c*1000); // milli Amps
  command.run();  
}

