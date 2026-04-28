 
#include <SimpleFOC.h>
BLDCMotor motor = BLDCMotor(7);   // 极对数
BLDCDriver3PWM driver = BLDCDriver3PWM(35,34,33);

MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);  //SPI接口和I2C接口，打开一个屏蔽一个即可
LowsideCurrentSense current_sense = LowsideCurrentSense(0.005, 50, 2, 3, 4);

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
  driver.voltage_power_supply = 12;
  driver.init();
  current_sense.linkDriver(&driver);

  //////////////////////////////////////////////////////////////////////////////////////
  motor.voltage_sensor_align = 0.8;   //零点校准对齐电压，默认为3，大功率电机设置小比如0.5-1,小功率设置大比如2-3,

  motor.foc_modulation=FOCModulationType::SpaceVectorPWM;
  motor.torque_controller = TorqueControlType::foc_current;   //voltage,dc_current,foc_current
  motor.controller = MotionControlType::angle;   //torque,velocity,angle
  motor.motion_downsample = 0;    //控制motor.move()的执行频率，设置为0表示每次主循环都执行
  
  // velocity loop PID
  motor.PID_velocity.P = 0.5;  //只用P参数，方便快速调试
  motor.PID_velocity.I = 0;
  // Low pass filtering time constant 
  motor.LPF_velocity.Tf = 0.0001;        //Tf设置0.0001，配合爬升斜率设置，速度切换更平稳；如果不用爬升模式，Tf太小电机容易抖动，可设置Tf=0.02。
  motor.PID_velocity.output_ramp = 50;   //速度爬升模式，限制斜率
  // angle loop PID
  motor.P_angle.P = 20.0;
  // Low pass filtering time constant 
  motor.LPF_angle.Tf = 0.0;
  // current q loop PID 
  motor.PID_current_q.P = 0.35;     //P参数大电机失控发出刺耳尖叫，5008航模电机P=0.35,I=0.001；云台电机P=1,I=0
  motor.PID_current_q.I = 0.001;     //航模电机不加积分堵转电流上不去，0.001-0.005之间好像没有区别
  // Low pass filtering time constant 
  motor.LPF_current_q.Tf = 0.02;
  // current d loop PID
  motor.PID_current_d.P = 0.35;     //与q轴保持一致
  motor.PID_current_d.I = 0.001;
  // Low pass filtering time constant 
  motor.LPF_current_d.Tf = 0.02;
  
  // Limits 
  motor.velocity_limit = 20.0;  // 100 rad/s velocity limit
  motor.voltage_limit = 6;      // 12 Volt limit, 限制SVPWM的输出电压，角度模式和速度模式起作用，力矩模式不起作用,
  motor.current_limit = 50;      // 2 Amp current limit, 速度模式起限制电流作用并限制最大速度 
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

