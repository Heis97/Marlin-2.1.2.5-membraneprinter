/*
StepDirDriverPos.h - библиотека управления STEP/DIR драйвером шагового двигателя

*/

#include "StepDirDriverPos.h"



int step_pins[AXIS_NUM] {X_STEP_PIN,  Y_STEP_PIN,  Z_STEP_PIN,  I_STEP_PIN,  J_STEP_PIN,  K_STEP_PIN,  U_STEP_PIN,  E0_STEP_PIN  };
int dir_pins [AXIS_NUM] {X_DIR_PIN,   Y_DIR_PIN,   Z_DIR_PIN,   I_DIR_PIN,   J_DIR_PIN,   K_DIR_PIN,   U_DIR_PIN,   E0_DIR_PIN   };
int en_pins  [AXIS_NUM] {X_ENABLE_PIN,Y_ENABLE_PIN,Z_ENABLE_PIN,I_ENABLE_PIN,J_ENABLE_PIN,K_ENABLE_PIN,U_ENABLE_PIN,E0_ENABLE_PIN};
int stop_pins[AXIS_NUM] {X_DIAG_PIN,  Y_DIAG_PIN,  Z_DIAG_PIN,  I_DIAG_PIN,  J_DIAG_PIN,  K_DIAG_PIN,  U_DIAG_PIN,  E0_DIAG_PIN  };


int servo_pins[SERVO_NUM]{SERVO_C1_PIN ,SERVO_C2_PIN, SERVO_C3_PIN, SERVO_C4_PIN, SERVO_C5_PIN };

int _tool_recognise_pin[8] {TOOL0_RECOGNISE0_PIN,  TOOL0_RECOGNISE1_PIN, TOOL0_RECOGNISE2_PIN, TOOL1_RECOGNISE0_PIN,  TOOL1_RECOGNISE1_PIN, TOOL1_RECOGNISE2_PIN,  TOOL2_RECOGNISE0_PIN,  TOOL3_RECOGNISE0_PIN };

volatile long servo_counter_work[SERVO_NUM]{0,0,0,0,0};
volatile long servo_counter_work_max[SERVO_NUM]{120,120,120,0,0};
volatile long servo_counter_20ms[SERVO_NUM]{0,0,0,0,0};
volatile long servo_counter_20ms_max[SERVO_NUM]{2000,2000,2000,2000,2000}; //20ms


volatile long servo_open_pos[SERVO_NUM]{115,115,115,150,150};
// Серво прижима стола (3, 4) на плате 2 мембранного принтера — аппаратный ШИМ таймера (TIM1 на PA9/PA10):
// импульс задаётся с точностью до долей микросекунды и не зависит от загрузки прерывания шагов.
// Программные импульсы из прерывания дрожат, и цифровые серво (JX DC5821LV) на это дёргаются.
#if ENABLED(MEMBRANE_PRINTER) && NUM_BOARD == 2
  #define SERVO_HW 1
  static HardwareTimer *servo_hw_tim[SERVO_NUM] = {nullptr};
  static uint32_t servo_hw_ch[SERVO_NUM] = {0};
  static long servo_hw_applied[SERVO_NUM] = {-1,-1,-1,-1,-1};
  static void servo_hw_init(byte num, int pin)
  {
    PinName pn = digitalPinToPinName(pin);
    TIM_TypeDef *inst = (TIM_TypeDef*)pinmap_peripheral(pn, PinMap_PWM);
    if (!inst) return;                                   // у пина нет канала таймера — останется программный импульс
    uint32_t ch = STM_PIN_CHANNEL(pinmap_function(pn, PinMap_PWM));
    HardwareTimer *t = nullptr;
    for (byte i = 0; i < SERVO_NUM; i++)
      if (servo_hw_tim[i] && servo_hw_tim[i]->getHandle()->Instance == inst) t = servo_hw_tim[i];
    if (!t) { t = new HardwareTimer(inst); t->setOverflow(20000, MICROSEC_FORMAT); }   // период 20 мс
    t->setMode(ch, TIMER_OUTPUT_COMPARE_PWM1, pn);
    t->setCaptureCompare(ch, 0, MICROSEC_COMPARE_FORMAT);  // 0 — импульсов нет, пока шлюз не скомандует
    t->resume();
    servo_hw_tim[num] = t; servo_hw_ch[num] = ch; servo_hw_applied[num] = 0;
  }
#else
  #define SERVO_HW 0
#endif

volatile long servo_close_pos[SERVO_NUM]{136,136,136,150,150};   


int _endstop_val[AXIS_NUM]{0,0,0,0,0,0,0,0 }; 
int end_inv[AXIS_NUM]{0, 0, 0, 1, 1, 1, 1, 0 }; 
long home_pos[AXIS_NUM]{0,  0,  0,  0,  0,  0,  0,  0 }; 

long software_endstop_min[AXIS_NUM]{0,  0,  0,  0,  0,  0,  0,  0 }; 
long software_endstop_max[AXIS_NUM]{1000,  1000,  1000,  1000,  1000,  1000,  1000,  1000 }; 

int home_dir_sdp[AXIS_NUM] {1,  1,  1,  1,  1,  1,  1,  1 };
int motor_dir[AXIS_NUM] {1,  1,  1,  1,  1,  1,  1,  1 };
//int steps_pr_mm[AXIS_NUM] { 800, 160, 240,240, 240, 240, 120, 100  };
float steps_pr_mm[AXIS_NUM] { 80, 80, 80,80, 80, 80, 40, 80  };


float steps_pr_mm_orig[AXIS_NUM] { 80, 80, 80,94, 94, 94, 47, 100  };
float steps_pr_mm_k[AXIS_NUM] { 1, 1, 1, 1, 1, 1, 1, 1};




volatile bool do_step[AXIS_NUM]{false,false,false,false,false,false,false,false}; 
volatile bool _homing_need[AXIS_NUM]{false,false,false,false,false,false,false,false};     
volatile bool _homed[AXIS_NUM]{false,false,false,false,false,false,false,false};     



volatile int _vibro[AXIS_NUM]{0,  0,  0,  1,  1,  1,  1,  1 }; 
volatile int vibro_ampl[AXIS_NUM] {15,  15,  15,  10,  10,  10,  10,  10  };
volatile int vibro_counter[AXIS_NUM] {1,  1,  1,  1,  1,  1,  1,  1  };
volatile int cur_dir[AXIS_NUM] {1,  1,  1,  1,  1,  1,  1,  1  };
//#endif
int count_handl = 0;
#define DIV_VEL_ZERO 10000
StepDirDriverPos motors(step_pins, dir_pins, en_pins, stop_pins);

//#define DEBUG_STEP_DIR
#define DEBUG_STEP_DIR_TARGET 5
#define COUNT_HAND_END 300
//---------------------------- конструктор -----------------------------------
StepDirDriverPos::StepDirDriverPos (int* pinStep, int* pinDir, int* pinEn, int* pinStop) 
{
 // Serial.println("StepDirDriverPos::StepDirDriverPos");
  for (byte i=0; i<AXIS_NUM;i++)
  {

    _pinStep[i] = pinStep[i];
    _pinDir [i] = pinDir[i];
    _pinEn  [i] = pinEn[i];
    _pinStop[i] = pinStop[i];
    SET_OUTPUT(_pinStep[i]); WRITE(_pinStep[i], LOW);
    SET_OUTPUT(_pinDir[i]); WRITE(_pinDir[i], LOW);
    SET_OUTPUT(_pinEn[i]); WRITE(_pinDir[i], LOW);
     
    if(PIN_OK(_pinStop[i])) SET_INPUT_PULLUP(_pinStop[i]);   // -1 = концевика нет; подтяжка к 3,3 В — механика на 2 провода
    _steps[i] = 0;
    //_fixStop = false;
    _divider[i] = DIV_VEL_ZERO;
    _divider_sub[i] = 0;
    _dividerCount[i] = 0;   
    _pos[i] = 0;
    
    do_step[i] = false;
    _homing_need[i] = false;


    setVelDest(2.1,i);
    setAcs(0.5f,i);
 
    _vel_prev[i] = 0;
    vibro_ampl[i] = 15;    
 
    if(home_dir_sdp[i]>0) home_pos[i] = software_endstop_max[i];
    else home_pos[i] = software_endstop_min[i];
  }

  vibro_ampl[E0_AXIS] = 30;
  // моторы поршней (E_MOTORS_MASK) спят, пока не нужны
  for(byte i=0; i<AXIS_NUM; i++) if(E_MOTORS_MASK>>i & 1) sleep(i);
  pin_stop_delta_calibr = E0_DIAG_PIN;

  for(int i=0; i<SERVO_NUM;i++)
  {
    if(PIN_OK(servo_pins[i])) { SET_OUTPUT(servo_pins[i]); WRITE(servo_pins[i],0); }
    servo_counter_20ms_max[i] = 2000;
    // серво прижима стола (3, 4) молчат, пока шлюз не скажет «прижать/отпустить» — без рывка при включении
    servo_counter_work_max[i] = i < 3 ? 120 : 0;
  }


  #if NUM_BOARD == 1   // лазеры только на плате 1 (у мембранного — PB6/PB7); на плате 2 PB6–PB9 — реле
  // Мембранный принтер: на плате лазеров стоят подтяжки 3,3 кОм к её 5 В — внутреннюю подтяжку
  // выключаем (вход 5 В-стойкий только без неё). Без внешних резисторов поставьте LASER_EXT_PULLUP 0.
  #if ENABLED(MEMBRANE_PRINTER) && LASER_EXT_PULLUP
    #define _LASER_IN(P) SET_INPUT(P)
  #else
    #define _LASER_IN(P) SET_INPUT_PULLUP(P)
  #endif
  if(PIN_OK(LASER_END1_PIN))
  {
    _LASER_IN(LASER_END1_PIN);
    }
  if(PIN_OK(LASER_END2_PIN))
  {
    _LASER_IN(LASER_END2_PIN);
    }
  #endif
  if(PIN_OK(LASER_POWER_PIN))
  {
    SET_OUTPUT(LASER_POWER_PIN);
    WRITE(LASER_POWER_PIN,1);
    }
  _laser_end_val[0] = laser_blocked_level ? 0 : 1;   // нет датчика — считаем, что луч цел
  _laser_end_val[1] = laser_blocked_level ? 0 : 1;

  // Fabion: концевики шприцев (SYR_END1..3) — вход с подтяжкой к питанию.
  // Без датчика значение 1 (подтяжка), как у разомкнутого концевика.
  if(PIN_OK(SYR_END1_PIN)) SET_INPUT_PULLUP(SYR_END1_PIN);
  if(PIN_OK(SYR_END2_PIN)) SET_INPUT_PULLUP(SYR_END2_PIN);
  if(PIN_OK(SYR_END3_PIN)) SET_INPUT_PULLUP(SYR_END3_PIN);
  _syr_end_val[0] = 1;
  _syr_end_val[1] = 1;
  _syr_end_val[2] = 1;

  for(int i=0; i<8; i++)
  {
    _tool_recognise_val[i] = 1;
    // ::_tool_recognise_pin — глобальный массив пинов (у класса есть одноимённый пустой член)
    if(PIN_OK(::_tool_recognise_pin[i])) SET_INPUT_PULLUP(::_tool_recognise_pin[i]);
  }

}

long counter_steps = 0;
//------------------------------- управление коммутацией фаз
// метод должен вызываться регулярно с максимальной частотой коммутации фаз
void  StepDirDriverPos::control(byte num) {
   //Serial.println(num);



  if(do_step[num]) { 
  
  WRITE(_pinStep[num], LOW);
    do_step[num] = false; 
    //Serial.println("do_step false");
    if(num==0)
    {

      //debug_count  = -1;
    }
    
  };
  // делитель частоты коммутации
  if ( _steps[num] == 0 ) return;
  //двигатель не остановлен
  _dividerCount[num]++;  
  if ( _dividerCount[num] < _divider[num] ) return;  
  else 
  { 
    _dividerCount[num]= 0;
    if(_dividerCount_sub[num] > _divider_sub[num])
    {
      _dividerCount[num]= 1;
    };
    _dividerCount_sub[num]++;
    if(_dividerCount_sub[num]==100)
    {
      _dividerCount_sub[num] = 0;
    }

  };



  if ( _steps[num] != 0 ) {
    //Serial.println("do_step true");
    //debug_count  = ring_buf_cur_count;
    WRITE(_pinStep[num], HIGH); 
    do_step[num] = true;    
    
    if(num==0)
    {
     // debug_count  = 1;

    }
  }   

  if (_steps[num] > 0) 
  { _steps[num]--; _pos[num]++; } // вращение против часовой стрелки
  else
  { _steps[num]++; _pos[num]--; }// вращение по часовой стрелке           
       
}
long prev_count = 0;
long prev_time = 0;
long prev_x = 0;
long prev_y = 0;
long prev_z = 0;
long prev_e = 0;
bool buf_work = false;


int counter_idle = 0;
long counter_rest_e = 0;
long counter_rest_e_max = 10000;
bool e_en = false;

void  StepDirDriverPos::ring_buf_control() 
{
  counter_rest_e=0;
  buf_work = true;
  ring_buf_cur = ring_buf_counter%RING_BUF_NUM;//current command all and in ring
  ring_buf_cur_line = ring_buf_time[ring_buf_cur];
  if(ring_buf_cur_count>=ring_buf_time[ring_buf_cur] && cur_prog_num == ring_buf_prog_num[ring_buf_cur] && ring_buf_counter == ring_buf_line_num[ring_buf_cur])
  {

    ring_buf_cur_count = 0;
    //when next command
  
    gotopos(ring_buf_x[ring_buf_cur], X_AXIS );
    gotopos(ring_buf_y[ring_buf_cur], Y_AXIS );
    // все Z и все E маски: значение кадра — для ведущего мотора, остальным — со своим сдвигом
    for(byte i=0; i<AXIS_NUM; i++)
    {
      if(ring_z_mask>>i & 1) gotopos(ring_buf_z[ring_buf_cur] + ring_off[i], i);
      if(ring_e_mask>>i & 1) gotopos(ring_buf_e[ring_buf_cur] + ring_off[i], i);
    }


    long cur_time = ring_buf_time[ring_buf_cur];
//---------------------------------------------------------------
    long abs_x = ring_buf_x[ring_buf_cur];
    long cur_x = abs_x - prev_x;
    prev_x = abs_x;
    //debug_count = cur_x;
    if(cur_x!=0) 
    {
      setDiv(abs((float)cur_time/(float)cur_x ), X_AXIS);
      //_dividerCount[X_AXIS] = _divider[X_AXIS];
    }
    

    long abs_y = ring_buf_y[ring_buf_cur];
    long cur_y = abs_y - prev_y;
    prev_y = abs_y;

    if(cur_y!=0) 
    {
      setDiv(abs((float)cur_time/(float)cur_y) , Y_AXIS);
      //_dividerCount[Y_AXIS] = _divider[Y_AXIS];
    }
    
//---------------------------------------------------------------
    long abs_z = ring_buf_z[ring_buf_cur];
    long cur_z = abs_z - prev_z;
    prev_z = abs_z;

    if(cur_z!=0) 
    {
      float dz = abs((float)cur_time/(float)cur_z);
      for(byte i=0; i<AXIS_NUM; i++) if(ring_z_mask>>i & 1) setDiv(dz, i);
    }
    
//---------------------------------------------------------------
    long abs_e = ring_buf_e[ring_buf_cur];
    long cur_e = abs_e - prev_e;
    prev_e = abs_e;
    if(cur_e!=0) 
    {
      float de = abs((float)cur_time/(float)cur_e);
      for(byte i=0; i<AXIS_NUM; i++) if(ring_e_mask>>i & 1) setDiv(de, i);
    }
    


    
    //-------------------
    ring_buf_counter++;
    motors.ring_buf_all_counter_write_max = motors.ring_buf_lookup + motors.ring_buf_counter;
  }
  ring_buf_cur_count++;
  
}

long control_counter = 0;
bool servo_counter_work_en[SERVO_NUM] {false,false,false,false,false};
// Вызывается из string_manager.init() — уже после MYSERIAL1.begin(). При запуске USB (USE_USB_HS_IN_FS) ядро
// переводит PA9 во вход (VBUS) и PA10 в альтернативную функцию (OTG ID), поэтому выходы серво, настроенные
// в конструкторе, на этих пинах переставали работать: серво получали «висящий» сигнал и дёргались.
void  StepDirDriverPos::servo_pins_late_init()
{
  for(byte i=0; i<SERVO_NUM; i++)
    if(PIN_OK(servo_pins[i])) { SET_OUTPUT(servo_pins[i]); WRITE(servo_pins[i],0); }
  #if SERVO_HW
    for(byte i=3; i<SERVO_NUM; i++) if(PIN_OK(servo_pins[i])) servo_hw_init(i, servo_pins[i]);
  #endif
}

void  StepDirDriverPos::control_servo(byte num)
{
  #if SERVO_HW
    if(servo_hw_tim[num])   // аппаратный ШИМ: только обновить ширину импульса, когда она изменилась (тики по 10 мкс)
    {
      long v = servo_counter_work_max[num];
      if(v != servo_hw_applied[num])
      {
        servo_hw_applied[num] = v;
        servo_hw_tim[num]->setCaptureCompare(servo_hw_ch[num], v > 0 ? (uint32_t)(v * 10) : 0, MICROSEC_COMPARE_FORMAT);
      }
      return;
    }
  #endif
  if(!PIN_OK(servo_pins[num]) || servo_counter_work_max[num] <= 0) return;   // нет пина или серво ещё не командовали
  servo_counter_20ms[num]++;
  if(servo_counter_20ms[num]>servo_counter_20ms_max[num])
  {
    servo_counter_work_en[num] = true;
    servo_counter_20ms[num] = 0L;
    if(PIN_OK(servo_pins[num])) WRITE(servo_pins[num],1);
  }

  if(servo_counter_work_en[num])
  {
    servo_counter_work[num]++;
    if(servo_counter_work[num]>servo_counter_work_max[num])
    {
      if(PIN_OK(servo_pins[num])) WRITE(servo_pins[num],0);
      servo_counter_work_en[num] = false;
      servo_counter_work[num] = 0L;
    }
  }
} 

long debug_prev_pos;
long debug_prev_count;

void  StepDirDriverPos::control() {
  //for (byte i=AXIS_NUM-1; i>0;i--){ control(i); }

  
#ifdef KINEMATIK
  if(ring_buf_en)
  {
    if(ring_buf_counter<ring_buf_end && ring_buf_counter<ring_buf_all_counter_write)
    {
      ring_buf_control();
      _programm_done = 0;
    }


    bool ring_moving = _steps[0] != 0 || _steps[1] != 0;
    for(byte i=2; i<AXIS_NUM; i++) if(((ring_z_mask | ring_e_mask)>>i & 1) && _steps[i] != 0) ring_moving = true;
    if(ring_buf_counter==ring_buf_end && !ring_moving)
    {

      _programm_done = 1;
      ring_buf_en = false;
      
      ring_buf_counter = 0;
      ring_buf_all_counter_write_max = motors.ring_buf_lookup;
    }
  }


 
/*
  if(!ring_buf_en && buf_work && _steps[0] == 0 && _steps[1] == 0 && _steps[2] == 0 && _steps[7] == 0)
  {
    buf_work = false;
    if(ring_buf_counter==ring_buf_end)
    {
      _programm_done = 1;
      
    }
    ring_buf_counter = 0;
    ring_buf_all_counter_write_max = motors.ring_buf_lookup;
  }
  */
  #endif
  control_counter++;

  control(7);
  control(6);
  control(5);
  control(4);
  control(3);
  control(2);
  control(1);
  control(0);

  control_servo(0);
  control_servo(1);
  control_servo(2);
  control_servo(3);
  control_servo(4);
  

  /*if( control_counter%10000 ==0)
  {
    debug_count =(long)( 1000000.0f/(float)(_pos[0]-debug_prev_pos));

      debug_prev_pos = _pos[0];
      debug_prev_count = control_counter;
  }*/
 wait_idle();
}
//------------------------------- запуск вращения
// инициирует поворот двигателя на заданное число шагов
void  StepDirDriverPos::step(long steps, byte num) { 

  if(steps==0 ) 
  {
    _steps[num]= 0; 
    _vel[num] = 0;
    _vel_prev[num] = 0;
    // Fabion: остановка прерывает базирование — вернуть мягкие концевики, иначе они остались бы выключены
    if(_homing_need[num] || _homing_syr[num])
    {
      _homing_need[num] = false;
      _homing_syr[num] = false;
      software_endstop_en[num] = software_endstop_en_prev[num];
    }
    return;
  }

  // Fabion: при включённых мягких концевиках ось не двигается, пока не прошла базирование
  // (при базировании мягкие концевики на время выключаются, поэтому само базирование не блокируется)
  if(software_endstop_en[num]>0 && !_homed[num])
  {
    _steps[num] = 0;
    return;
  }
  
  if(is_e_motor(num)) WRITE(_pinEn[num], LOW);   // поршни будятся при движении


  if ( SIGN(steps)*motor_dir[num] < 0 )//*motor_dir[num]
   {
    WRITE(_pinDir[num], LOW);
    cur_dir[num] = 0;
  }
  else 
  {
    WRITE(_pinDir[num], HIGH);
    cur_dir[num] = 1;
  }
  _steps[num] = (volatile long)steps;

  if(software_endstop_en[num]>0)
  {
    if(_pos[num]+_steps[num]>= software_endstop_max[num]-1) _steps[num] = software_endstop_max[num]-1 - _pos[num];
    if(_pos[num]+_steps[num]<= software_endstop_min[num]+1) _steps[num] = software_endstop_min[num]+1 - _pos[num];
  }
}

void  StepDirDriverPos::step(float dist, byte num) {

  long d = dist_to_steps(dist,num);  
  step(d,num); 
}

void StepDirDriverPos::wake_up(byte num)
{
  WRITE(_pinEn[num], LOW);
}

void StepDirDriverPos::wake_up_all()
{
  for (byte i=0; i<AXIS_NUM;i++) wake_up(i);
}

void StepDirDriverPos::sleep(byte num)
{
  WRITE(_pinEn[num], HIGH);
}

void StepDirDriverPos::sleep_all()
{
  for (byte i=0; i<AXIS_NUM;i++) sleep(i);
}

void StepDirDriverPos::sleep_string(byte motors_tens[5])
{
  for (byte i=0; i<AXIS_NUM;i++) sleep(motors_tens[i]);
}

void  StepDirDriverPos::gotopos(long int koord, byte num) {
   

	  step(koord -_pos[num],num);
}


void  StepDirDriverPos::gotopos(float pos, byte num) {
	  gotopos(dist_to_steps(pos,num),num);
}
//------------------------------ режим коммутации фаз и остановки
//void  StepDirDriverPos::setMode(byte stepMode, boolean fixStop)  {  
//  _fixStop = fixStop;
//}

//------------------------------ установка делителя частоты для коммутации фаз
void StepDirDriverPos::setPos(long int pos, byte num)  {
  _pos[num] = pos;
} 

void StepDirDriverPos::setPos(float pos, byte num)  {
   setPos(dist_to_steps(pos,num),num);
} 


void StepDirDriverPos::setDivider(long int divider, byte num)  {
  _divider[num]  = divider; 
}

void StepDirDriverPos::set_cur_k(float k, byte num)  
{
  if(k<0) k = 0.00001f;
  steps_pr_mm_k[num] = k;
  steps_pr_mm[num] =  steps_pr_mm_k[num]*steps_pr_mm_orig[num];
}


void StepDirDriverPos::setVel(volatile float vel, byte num)  
{
  volatile float vel_steps =(volatile float)(vel*steps_pr_mm[num]);

  if(vel<0.0001) _vel_dest[num] = 0.0001;
  else           _vel_dest[num] = vel_steps;

  #ifdef DEBUG_STEP_DIR
  if(num==DEBUG_STEP_DIR_TARGET)
  {
    Serial.print("set vel ");
    Serial.println((float)_vel_dest[num]);
  }

  #endif
  
  setVelIntern(_vel_dest[num],num);
}

void StepDirDriverPos::setDiv(volatile float div, byte num)  
{
  double integerPart;
  double fractionalPart;

  fractionalPart = modf(double(div), &integerPart);

  _divider[num] = (long)integerPart+1;
  _divider_sub[num] = (int)(fractionalPart*100);
}

void  StepDirDriverPos::setVelIntern(volatile float vel, byte num)
{
  volatile float _vel_ch = vel;
  if(_vel_ch==0) return;
  double div = (104616.18f/_vel_ch);//FREQ_MOTORS
   #ifdef DEBUG_STEP_DIR
  if(num==DEBUG_STEP_DIR_TARGET && count_handl == COUNT_HAND_END-1)
  {
    Serial.print("vel ");
    Serial.print((float)vel);
    Serial.print("div ");
    Serial.print(div);
    Serial.print("_vel_dest ");
    Serial.println((float)_vel_dest[DEBUG_STEP_DIR_TARGET]);
  }
  #endif
  
  if(div<MIN_DIV) div = MIN_DIV;
  _vel[num] = _vel_ch;
  setDiv(div,num);
  //_divider[num]  = (volatile long)div; 
};

void  StepDirDriverPos::setAcs(float acs, byte num)
{
  _acs[num] =  acs*steps_pr_mm[num]/1000.0f;
};

void StepDirDriverPos::setVelDest(volatile float vel, byte num)
{
  _time_ch_vel_prev[num] = micros();
  _vel_prev[num] = _vel[num];
  _vel_dest[num] =  vel*steps_pr_mm[num];
  #ifdef DEBUG_STEP_DIR  
  Serial.print("vel ");
  Serial.print((float)_vel[num]);
  Serial.print(";vel_dest ");
  Serial.println((float)_vel_dest[num]);
  #endif

};
void StepDirDriverPos::setVelDest_direct(volatile float vel, byte num)
{
  _time_ch_vel_prev[num] = micros();
  _vel_prev[num] = _vel[num];
  _vel_dest[num] =  vel;
  #ifdef DEBUG_STEP_DIR  
  Serial.print("vel ");
  Serial.print((float)_vel[num]);
  Serial.print(";vel_dest ");
  Serial.println((float)_vel_dest[num]);
  #endif

};

void  StepDirDriverPos::move_delta_z(float vel, int en)
{
    if(en == 0) 
    {
        step(0l,X_AXIS);
        step(0l,Y_AXIS);
        step(0l,Z_AXIS);
        return;
    }

    setVelDest(vel,X_AXIS);
    setVelDest(vel,Y_AXIS);
    setVelDest(vel,Z_AXIS);

    if(en>0)
    {
        step(1000000l,X_AXIS);
        step(1000000l,Y_AXIS);
        step(1000000l,Z_AXIS);
    }

    if(en<0)
    {
        step(-1000000l,X_AXIS);
        step(-1000000l,Y_AXIS);
        step(-1000000l,Z_AXIS);
    }

    return;

}
void StepDirDriverPos::set_motor_dir(int dir, byte num)  {

  motor_dir[num] = dir;
}

//----------------------------- чтение оставшихся шагов 
volatile long int* StepDirDriverPos::readSteps()  {
  //long int stp;
  //stp = _steps;
  return _steps;
}

//----------------------------- чтение текущей координаты
volatile long int* StepDirDriverPos::readPos()  {
  //long int poz;
  //poz = _poz;
  return _pos;
}
volatile long  StepDirDriverPos::readPosOne(byte num)  {
  //long int poz;
  //poz = _poz;
  return _pos[num];
}
volatile bool* StepDirDriverPos::readHoming()
{
  return _homing_need;
}

volatile bool StepDirDriverPos::readHoming_one(byte ax)
{
  return _homing_need[ax];
}

byte StepDirDriverPos::readEnd(byte num)
{
  if(!PIN_OK(_pinStop[num])) return 0;   // концевика нет
  return READ(_pinStop[num]);
}

float StepDirDriverPos::readVelDest(byte num)
{
  return _vel_dest[num];
};

float StepDirDriverPos::readVel(byte num)
{
  return _vel[num];
};
long int StepDirDriverPos::dist_to_steps(float dist, byte num)
{
   return (long int)(dist*steps_pr_mm[num]);
}

void StepDirDriverPos::home_axis(byte num)
{
  // повторный запуск во время базирования не должен затереть сохранённый флаг мягких концевиков
  if(!_homing_need[num] && !_homing_syr[num]) software_endstop_en_prev[num] = software_endstop_en[num];
  _homing_syr[num] = false;
  _homing_need[num] = true;
  software_endstop_en[num] = 0;
  step(home_dir_sdp[num] * 10000000L,num);
}

void StepDirDriverPos::home_delta(float div_vel)
{
    setDiv(div_vel,X_AXIS);
    setDiv(div_vel,Y_AXIS);
    setDiv(div_vel,Z_AXIS);

    home_axis(X_AXIS);
    home_axis(Y_AXIS);
    home_axis(Z_AXIS);
}

void StepDirDriverPos::home_delta_calibr(float div_vel)
{
    setDiv(div_vel,X_AXIS);
    setDiv(div_vel,Y_AXIS);
    setDiv(div_vel,Z_AXIS);

    delta_calibr = true;
    step(0L,X_AXIS);
    step(0L,Y_AXIS);
    step(0L,Z_AXIS);

    software_endstop_en_prev[X_AXIS] = software_endstop_en[X_AXIS];
    software_endstop_en_prev[Y_AXIS] = software_endstop_en[Y_AXIS];
    software_endstop_en_prev[Z_AXIS] = software_endstop_en[Z_AXIS];

    software_endstop_en[X_AXIS] = 0;
    software_endstop_en[Y_AXIS] = 0;
    software_endstop_en[Z_AXIS] = 0;
    step(-home_dir_sdp[X_AXIS]*10000000L,X_AXIS);
    step(-home_dir_sdp[Y_AXIS]*10000000L,Y_AXIS);
    step(-home_dir_sdp[Z_AXIS]*10000000L,Z_AXIS);


}
void StepDirDriverPos::home_handler(byte _num)
{
  if(delta_calibr )
  {
    if(_num==0)
    {
      int end_val = PIN_OK(E0_DIAG_PIN) ? READ(pin_stop_delta_calibr) : 1;
      
        if(end_val ==0)
        {
          step(0L,X_AXIS);
          step(0L,Y_AXIS);
          step(0L,Z_AXIS);
          delta_calibr = false;
        }
      
    }
  }

      //_laser_end_val[0] = READ(LASER_END1_PIN);;
  // Fabion: какой луч ищет X, а какой Y (0 — датчик LASER_END1, 1 — LASER_END2).
  // Z ищется по лучу Y: сопло опускается на середину, найденную по Y.
  const int LASER_BEAM_X = 1;
  const int LASER_BEAM_Y = 0;
  if(delta_tcp_serach_x == 1)
  {
    if(_num==0)
    {
      //int end_val = READ(LASER_END1_PIN);
      //_laser_end_val[0] = end_val;
        if(_laser_conf[LASER_BEAM_X])
        {
          step(0L,X_AXIS);
          step(0L,Y_AXIS);
          stop_ring_z();
          delta_tcp_serach_x = 2;
          ring_buf_en = false;
        }
      
    }
  }
  //_laser_end_val[1]= READ(LASER_END2_PIN);
  if(delta_tcp_serach_y == 1)
  {
    if(_num==0)
    {
      //int end_val = READ(LASER_END2_PIN);
      //_laser_end_val[1] = end_val;
        if(_laser_conf[LASER_BEAM_Y])
        {
          step(0L,X_AXIS);
          step(0L,Y_AXIS);
          stop_ring_z();
          delta_tcp_serach_y = 2;
          ring_buf_en = false;
        }
      
    }
  }

  if(delta_tcp_serach_z == 1)
  {
    if(_num==0)
    {
      // мембранный принтер: луч вдоль X, высоту сопла ловит лазер LASER_Z_INDEX (отфильтрованное состояние)
        if(_laser_conf[LASER_Z_INDEX])
        {
          step(0L,X_AXIS);
          step(0L,Y_AXIS);
          stop_ring_z();
          delta_tcp_serach_z = 2;
          ring_buf_en = false;
        }
      
    }
  }

  // Fabion: READ(-1) на STM32 читает несуществующий порт и роняет плату (HardFault),
  // поэтому ось без концевика считается «не сработавшей»
  if(PIN_OK(_pinStop[_num]))
  {
    _endstop_val[_num] = READ(_pinStop[_num]);  
    if(end_inv[_num]>0)
    {
      if(_endstop_val[_num]==0) _endstop_val[_num] = 1;
      else _endstop_val[_num] = 0;
    }
  }
  else _endstop_val[_num] = 0;

  // Защита концевика от помех моторов: накопитель времени вместо «непрерывно 25 мс».
  // Пока концевик показывает 1, накопитель растёт со скоростью реального времени; пока 0 —
  // убывает в ENDSTOP_LEAK_DIV раз медленнее. Сработал — когда накопилось HOME_DEBOUNCE_MS.
  // Так короткие провалы 1→0 (нажатый концевик на размыкание, провод держит только слабая
  // подтяжка, и при движении его сбивают помехи) не сбрасывают отсчёт: сработка будет, если
  // единиц больше чем 1/(ENDSTOP_LEAK_DIV+1) времени. Ненажатый концевик замкнут на GND,
  // помехи его почти не трогают — накопитель стоит на нуле. Чистая 1 — сработка через 25 мс, как раньше.
  const uint32_t HOME_DEBOUNCE_MS = 25;
  const int32_t  ENDSTOP_LEAK_DIV = 4;
  const int32_t  HOME_DEBOUNCE_Q  = (int32_t)HOME_DEBOUNCE_MS * 1000 * ENDSTOP_LEAK_DIV;  // в 1/4 мкс
  const uint32_t ENDSTOP_MAX_DT_US = 5000;          // длинная пауза цикла засчитывается не больше 5 мс
  static int32_t  trig_acc[AXIS_NUM] = {0};
  static uint32_t trig_last_us[AXIS_NUM] = {0};
  const uint32_t now = millis();
  {
    const uint32_t now_us = micros();
    uint32_t dt = now_us - trig_last_us[_num];
    trig_last_us[_num] = now_us;
    if(dt > ENDSTOP_MAX_DT_US) dt = ENDSTOP_MAX_DT_US;
    if(_endstop_val[_num]==1) trig_acc[_num] += (int32_t)dt * ENDSTOP_LEAK_DIV;   // накопитель — в 1/4 мкс,
    else                      trig_acc[_num] -= (int32_t)dt;                      // без деления (dt бывает в единицы мкс)
    if(trig_acc[_num] < 0) trig_acc[_num] = 0;
    if(trig_acc[_num] > 2*HOME_DEBOUNCE_Q) trig_acc[_num] = 2*HOME_DEBOUNCE_Q;
  }
  const bool trig_hit = trig_acc[_num] >= HOME_DEBOUNCE_Q;

  // Fabion: захват шприца — остановка по концевику штока (тот же антидребезг) или по основному концевику
  static uint32_t syr_since[AXIS_NUM] = {0};
  static bool syr_on[AXIS_NUM] = {false};
  if(is_e_motor(_num))
  {
    int k = 0;                       // шприц 0..2 = порядковый номер мотора среди E_MOTORS_MASK
    for(byte i=0; i<_num; i++) if(is_e_motor(i)) k++;
    if(_syr_end_val[k] != syr_end_trig_level) syr_on[_num] = false;
    else if(!syr_on[_num]) { syr_on[_num] = true; syr_since[_num] = now; }

    if(_homing_syr[_num])
    {
      const bool syr_hit  = syr_on[_num]  && (uint32_t)(now - syr_since[_num])  >= HOME_DEBOUNCE_MS;
      const bool main_hit = trig_hit;
      if(syr_hit || main_hit)
      {
        _homing_syr[_num] = false;
        software_endstop_en[_num] = software_endstop_en_prev[_num];
        step(0L,_num);
        if(syr_hit && k < SERVO_NUM) servo_counter_work_max[k] = servo_close_pos[k];   // зажать шприц
      }
      return;
    }
  }

  if(!_homing_need[_num]) return;
  
  if(trig_hit)
  {
    _homing_need[_num] = false;
    _homed[_num] = true;
    step(0L,_num);
    if(home_dir_sdp[_num]==1) setPos(software_endstop_max[_num],_num);
    if(home_dir_sdp[_num]==-1) setPos(software_endstop_min[_num],_num);
    software_endstop_en[_num] = software_endstop_en_prev[_num];
    // step(-home_dir_sdp[_num]*100L,_num);       
  }
  
  
}

void  StepDirDriverPos::tool_recognise()
{
  for(int i=0; i<8; i++)
    if(PIN_OK(::_tool_recognise_pin[i])) _tool_recognise_val[i] = READ(::_tool_recognise_pin[i]);
}

//---------------------------- Мембранный принтер: Z и E кольцевого буфера по маскам
bool StepDirDriverPos::is_z_motor(byte num) { return (Z_MOTORS_MASK >> num) & 1; }
bool StepDirDriverPos::is_e_motor(byte num) { return (E_MOTORS_MASK >> num) & 1; }

bool StepDirDriverPos::is_ring_axis(byte num)
{
  return num==X_AXIS || num==Y_AXIS || ((ring_z_mask | ring_e_mask) >> num & 1);
}

void StepDirDriverPos::stop_ring_z()
{
  for(byte i=0; i<AXIS_NUM; i++) if(ring_z_mask>>i & 1) step(0L,i);
}

static byte lowest_bit(byte m)
{
  for(byte i=0; i<8; i++) if(m>>i & 1) return i;
  return 255;
}

void StepDirDriverPos::set_ring_axes(int z_mask, int e_mask)
{
  if(ring_buf_en) return;                         // во время программы не переключаем
  byte zm = (byte)(z_mask & Z_MOTORS_MASK);       // чужие биты отбрасываем
  byte em = (byte)(e_mask & E_MOTORS_MASK);
  ring_z_mask = zm;
  ring_e_mask = em;
  byte zl = lowest_bit(zm);
  byte el = lowest_bit(em);
  if(zl != 255) ring_z_axis = zl;
  if(el != 255) ring_e_axis = el;
  // сдвиги относительно ведущего: моторы маски сохраняют взаимное положение
  for(byte i=0; i<AXIS_NUM; i++)
  {
    ring_off[i] = 0;
    if(zm>>i & 1) ring_off[i] = _pos[i] - _pos[ring_z_axis];
    if(em>>i & 1) ring_off[i] = _pos[i] - _pos[ring_e_axis];
  }
  // буфер считает приращения от прошлого кадра — начинаем с текущего положения ведущих
  prev_z = _pos[ring_z_axis];
  prev_e = _pos[ring_e_axis];
}

// Захват шприца (из Fabion). Каретка поршня (мотор из E_MOTORS_MASK) едет в сторону базирования (+),
// пока не сработает концевик на каретке (нажат шток, SYR_END). Тогда она останавливается и сервопривод
// этого шприца закрывается. Если шприца нет, каретка остановится на основном концевике оси, без захвата.
void  StepDirDriverPos::home_axis_syr_close(byte num)
{
  if(!is_e_motor(num)) return;
  if(!_homing_need[num] && !_homing_syr[num]) software_endstop_en_prev[num] = software_endstop_en[num];
  _homing_need[num] = false;
  _homing_syr[num] = true;
  software_endstop_en[num] = 0;
  step(home_dir_sdp[num] * 10000000L,num);
}

//---------------------------- базирование: сначала Z (из z_mask), затем моторы 0 и 1 (если home_xy)
// Мембранный: M589 X<делитель> K<маска моторов Z> Q<0|1> — базировать только Z установленных головок
// и, при Q0, не трогать моторы 0/1 (на плате 2 это стол). Без K и Q — как раньше: все Z, затем 0 и 1.
void StepDirDriverPos::home_all_cartesian(float div_vel, uint8_t z_mask, bool home_xy)
{
  step(0L,X_AXIS); step(0L,Y_AXIS);
  home_seq_xy = home_xy;
  home_seq_zmask = z_mask & Z_MOTORS_MASK;
  for(byte i=0; i<AXIS_NUM; i++) if(is_z_motor(i) && (z_mask >> i & 1)) { setDiv(div_vel,i); home_axis(i); }
  home_seq_stage = 1;                     // ждём выбранные Z
}

void StepDirDriverPos::home_seq_handler()
{
  if(home_seq_stage==1)
  {
    for(byte i=0; i<AXIS_NUM; i++) if(is_z_motor(i) && _homing_need[i]) return;
    #ifdef HOME_XY_AFTER_Z
    if(!home_seq_xy) { home_seq_stage = 0; return; }
    byte zl = lowest_bit(home_seq_zmask ? home_seq_zmask : (byte)Z_MOTORS_MASK);
    if(zl != 255) { setDiv(_divider[zl],X_AXIS); setDiv(_divider[zl],Y_AXIS); }
    home_axis(X_AXIS);
    home_axis(Y_AXIS);
    home_seq_stage = 2;
    #else
    home_seq_stage = 0;
    #endif
  }
  else if(home_seq_stage==2 && !_homing_need[X_AXIS] && !_homing_need[Y_AXIS])
  {
    home_seq_stage = 0;
  }
}

void  StepDirDriverPos::home_handler()
{
  for (byte i=0; i<AXIS_NUM;i++){  home_handler(i); }    
}

void  StepDirDriverPos::vel_handler(byte _num)
{
    if(_steps[_num]== 0) {
       _vel[_num]= 0; 
       _vel_prev[_num]= 0; 
       _time_ch_vel_prev[_num] = _time_ch_vel;
       return;
      }
    unsigned long  _dt_time_ch_vel = _time_ch_vel-_time_ch_vel_prev[_num];

   
    
    _vel[_num]= _vel_prev[_num] +_acs[_num]*((volatile float)_dt_time_ch_vel)/1000;


    if(_vel[_num]>=_vel_dest[_num])
    {
      _vel[_num]=_vel_dest[_num];
    }

 
      
    
    setVelIntern(_vel[_num],_num);
    
}


void  StepDirDriverPos::vel_handler()
{
  _time_ch_vel = micros();

  if(ring_buf_en)
  {
    for(byte i=0; i<AXIS_NUM; i++) if(!is_ring_axis(i)) vel_handler(i);
  }
  else
  {
      vel_handler(0);
      vel_handler(1);
      vel_handler(2);
      vel_handler(3);
      vel_handler(4);
      vel_handler(5);
      vel_handler(6);
      vel_handler(7);
  }
}
void StepDirDriverPos::wait_idle()
{
  if(wait_time_counter_en==1 )
  {
    wait_time_counter++;
    if(wait_time_counter>=wait_time_counter_max)
    {
      wait_time_counter_done = 1;
      wait_time_counter_en = 0;
    }
  }
}

int laser_val_counter1 = 0;
int laser_val_counter2 = 0;
void StepDirDriverPos::idle()
{
    counter_idle++;
    if(counter_idle>100)
    {
      if(!ring_buf_en)
        {
    
            vel_handler();
      

        }
        
      counter_idle=0;
    }   

 //if(ring_buf_counter>=ring_buf_end) ring_buf_en = false;
  home_handler();

  #ifdef KINEMATIK
  // моторы поршней отключаются после простоя
  bool e_idle = true;
  for(byte i=0; i<AXIS_NUM; i++) if(is_e_motor(i) && _steps[i]!=0) e_idle = false;
  if(e_idle)
  {
    counter_rest_e++;
    if(counter_rest_e>counter_rest_e_max &&e_en )
    {
        for(byte i=0; i<AXIS_NUM; i++) if(is_e_motor(i)) WRITE(_pinEn[i],1);
        e_en = false;
    }
    
  }
  else
  {
    e_en = true;
    counter_rest_e = 0;
  }
  home_seq_handler();
  #endif

   #if NUM_BOARD == 1
  tool_recognise();
  if(PIN_OK(LASER_END1_PIN))
  {
    _laser_end_val[0] = READ(LASER_END1_PIN);
    }
  if(PIN_OK(LASER_END2_PIN))
  {
    _laser_end_val[1] = READ(LASER_END2_PIN);
  }
  // Fabion: фильтр лазеров (поиск сопла и телеметрия). Луч считается перекрытым, только когда он
  // перекрыт почти непрерывно в течение laser_filter_ms: пока перекрыт, накопитель растёт со скоростью
  // времени, пока свободен — убывает в 8 раз быстрее (нужно ~90 % времени «перекрыт»). Короткие ложные
  // срабатывания (короче laser_filter_ms) не проходят ни в поиск, ни на экран.
  // Отпускание — когда накопитель снова опустился до 0 (≈ laser_filter_ms/8). 0 — без фильтра.
  {
    static uint32_t last_us = 0;
    const uint32_t now_us = micros();
    uint32_t dt = now_us - last_us;
    last_us = now_us;
    if(dt > 5000) dt = 5000;   // после долгой паузы не прыгать
    const long W = (long)laser_filter_ms * 1000L;
    for(int b = 0; b < 2; b++)
    {
      const bool blocked = (_laser_end_val[b] == laser_blocked_level);
      if(W <= 0) { _laser_conf[b] = blocked; _laser_acc_us[b] = 0; continue; }
      long a = _laser_acc_us[b] + (blocked ? (long)dt : -8L * (long)dt);
      if(a < 0) a = 0;
      if(a > W) a = W;
      _laser_acc_us[b] = a;
      if(a >= W) _laser_conf[b] = true;
      else if(a == 0) _laser_conf[b] = false;
    }
  }

  #endif

  // Концевики шприцев: у Фабиона головки только на плате 1, у мембранного принтера — на обеих
  // (плата 2 — головки 1–3). Раньше чтение было внутри «#if NUM_BOARD == 1», и на плате L значения не менялись.
  #if NUM_BOARD == 1 || ENABLED(MEMBRANE_PRINTER)
  if(PIN_OK(SYR_END1_PIN))
  {
    _syr_end_val[0] = READ(SYR_END1_PIN);
  }

  if(PIN_OK(SYR_END2_PIN))
  {
    _syr_end_val[1] = READ(SYR_END2_PIN);
  }

  if(PIN_OK(SYR_END3_PIN))
  {
    _syr_end_val[2] = READ(SYR_END3_PIN);
  }
  
  #endif
}