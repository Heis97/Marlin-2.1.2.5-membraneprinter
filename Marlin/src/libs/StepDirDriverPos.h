

#define AXIS_NUM 8
#define SERVO_NUM 5   // 0..2 — захват шприцов головок, 3..4 — прижим стола (плата 2)
// Пин -1 = не подключён: к нему не обращаемся
#define PIN_OK(p) ((int)(p) >= 0)
#define RING_BUF_NUM 400
#define MIN_DIV  5
#include <Arduino.h>
#include "../inc/MarlinConfig.h"
#include "../module/settings.h"
#include "../module/planner.h"





class StepDirDriverPos {

  public:

    long control_counter;
    StepDirDriverPos(int* pinStep, int* pinDir, int* pinEn, int* pinStop); // конструктор
    void  control();  // управление, метод должен вызываться регулярно с максимальной частотой коммутации фаз.
    void  control_servo(byte num);
    void  servo_pins_late_init();   // после запуска USB: пины серво заново (USB-стек забирает PA9/PA10 под VBUS/ID)  
    void  control(byte num); 
    void  ring_buf_control(); 
    void  home_axis(byte num);
    void  home_delta(float div_vel);
    void  home_delta_calibr(float div_vel);
    void  home_handler(byte num);
    void  home_handler();

    void  home_axis_syr_close(byte num);   // Fabion: каретка поршня едет до концевика штока (SYR_END) и зажимает шприц


    void  vel_handler(byte num);
    void  vel_handler();
    void  gotopos(long int koord, byte num);
    void  gotopos(float dist, byte num);
    void  step(long int steps, byte num);  // инициирует поворот двигателя на заданное число шагов
    void  step(float dist, byte num);  // инициирует поворот двигателя на заданное число шагов
    void  setPos(long int pos, byte num); 
    void  setPos(float dist, byte num); 
    void  setDivider(long int divider, byte num);  // установка делителя частоты для коммутации фаз
    void  set_cur_k(float k, byte num);
    void  setVel(float vel, byte num);
    void  setDiv(float div, byte num);
    void  setVelIntern(volatile float vel, byte num);
    void setVelDest(volatile float vel, byte num);
    void setVelDest_direct(volatile float vel, byte num);
    void  setAcs(float acs, byte num);
    void move_delta_z(float vel,int en);
    
    void  set_motor_dir(int dir, byte num);
    volatile long int* readSteps();
    volatile long int* readPos();
    volatile long readPosOne(byte num);
    volatile bool* readHoming();
    volatile bool readHoming_one(byte ax);
    long int dist_to_steps(float dist, byte num);
    byte readEnd(byte num);
    float readVelDest(byte num);
    float readVel(byte num);
    void idle();
    void wait_idle();

    void wake_up(byte num);
    void wake_up_all();
    void sleep(byte num);
    void sleep_all();
    void sleep_string(byte motors_tens[5]);

    void  tool_recognise();

    // Мембранный принтер: кольцевой буфер ведёт несколько Z и несколько E одним кадром.
    // M588 K<маска Z> L<маска E> (бит n = мотор n, только из Z_MOTORS_MASK / E_MOTORS_MASK).
    // Кадр несёт Z и E «ведущего» мотора (младший бит маски); остальные моторы маски идут
    // с тем же приращением и со своим сдвигом, запомненным при задании маски (ring_off).
    void  set_ring_axes(int z_mask, int e_mask);
    bool  is_ring_axis(byte num);
    bool  is_z_motor(byte num);
    bool  is_e_motor(byte num);
    void  stop_ring_z();
    volatile byte ring_z_mask = 0;
    volatile byte ring_e_mask = 0;
    volatile byte ring_z_axis = 2;       // ведущий мотор Z (для совместимости и телеметрии)
    volatile byte ring_e_axis = 3;       // ведущий мотор E
    volatile long ring_off[AXIS_NUM]{};  // сдвиг мотора относительно ведущего, шаги

    // Базирование всех осей (M589 X): сначала Z, затем моторы 0 и 1
    // z_mask — какие моторы Z базировать (0xFF — все из Z_MOTORS_MASK); home_xy — затем моторы 0 и 1
    void  home_all_cartesian(float div_vel, uint8_t z_mask = 0xFF, bool home_xy = true);
    volatile bool home_seq_xy = true;
    volatile uint8_t home_seq_zmask = 0xFF;
    void  home_seq_handler();
    volatile int home_seq_stage = 0;

    long cur_prog_num = 0;


 
    int _laser_end_val[2]{ }; 
    int _syr_end_val[3]{ }; 

    int _tool_recognise_val[8]{}; 
    int software_endstop_en_prev[AXIS_NUM]{ }; 
    int software_endstop_en[AXIS_NUM]{ }; 
    long software_endstop_min[AXIS_NUM]{ }; 
    long software_endstop_max[AXIS_NUM]{ }; 

    volatile int _vibro[AXIS_NUM]{ }; 
    volatile int vibro_ampl[AXIS_NUM] { };
    volatile int vibro_counter[AXIS_NUM] {};
    volatile int cur_dir[AXIS_NUM] {};
      
    volatile long ring_buf_line_num[RING_BUF_NUM]{ }; 
    volatile long ring_buf_prog_num[RING_BUF_NUM]{ }; 
    volatile long ring_buf_x[RING_BUF_NUM]{ }; 
    volatile long ring_buf_y[RING_BUF_NUM]{ }; 
    volatile long ring_buf_z[RING_BUF_NUM]{ }; 
    volatile long ring_buf_e[RING_BUF_NUM]{ }; 
    volatile long ring_buf_time[RING_BUF_NUM]{ }; 
    volatile long ring_buf_dividerCount[RING_BUF_NUM]{ }; 
    volatile int ring_buf_dividerCount_sub[RING_BUF_NUM]{ }; 

    volatile long ring_buf_command_counter = 0;
    volatile long ring_buf_counter = 0;
    volatile long ring_buf_lookup = 200;
    volatile long ring_buf_end = 0;
    volatile long ring_buf_cur_count = 0;
    volatile long ring_buf_cur_line = 0;

    volatile bool delta_calibr = false;

    volatile int delta_tcp_serach_x = 0;
    volatile int delta_tcp_serach_y = 0;
    volatile int delta_tcp_serach_z = 0;
    // Fabion: уровень датчика лазера, когда луч ПЕРЕКРЫТ (у датчиков Fabion — 1). Задаёт шлюз: M589 L<0|1>
    volatile int laser_blocked_level = 1;
    // Fabion: фильтр лазеров при поиске сопла, мс (M589 F<мс>), и его состояние
    volatile int laser_filter_ms = 30;
    volatile bool _laser_conf[2]{};      // луч перекрыт (после фильтра)
    volatile long _laser_acc_us[2]{};
    // для телеметрии: уровень луча после фильтра (одиночные ложные срабатывания не показываются)
    int laser_shown(int b) { return _laser_conf[b] ? laser_blocked_level : (laser_blocked_level ? 0 : 1); }
    // Fabion: уровень концевика штока шприца (SYR_END) при срабатывании. Задаёт шлюз: M589 J<0|1>
    volatile int syr_end_trig_level = 1;
    // Fabion: идёт подъезд каретки поршня к штоку (M587 I<мотор E> J)
    volatile bool _homing_syr[AXIS_NUM]{};

    volatile long debug_count = 0;

    volatile unsigned long ring_buf_all_counter = 0;
    volatile unsigned long ring_buf_all_counter_write = 0;
    volatile unsigned long ring_buf_all_counter_write_max = 0;
    int ring_buf_cur = 0;
    volatile bool ring_buf_en = false;

    volatile long wait_time_counter = 0;
    volatile long wait_time_counter_max = 0;
    volatile int wait_time_counter_en = 0;
    volatile int wait_time_counter_done = 0;

    volatile long _steps[AXIS_NUM]{};// оставшееся число шагов 
    volatile long _pos[AXIS_NUM]{}; 
      
    // boolean _fixStop[AXIS_NUM];  // признак фиксации положения при остановке
    
    volatile  long  _dividerCount[AXIS_NUM]{};  
    volatile  int  _dividerCount_sub[AXIS_NUM]{};  
    byte pin_stop_delta_calibr;
    unsigned long  _time_ch_vel;  
    unsigned long  _time_ch_vel_prev[AXIS_NUM]{}; 

    
    volatile  int  _programm_done = 0;


    volatile  long  _divider[AXIS_NUM]{};  
    volatile  int  _divider_sub[AXIS_NUM]{}; 
    volatile float  _vel[AXIS_NUM]{};  
    volatile float  _vel_dest[AXIS_NUM]{};
    volatile float  _vel_prev[AXIS_NUM]{}; 
    volatile bool _homing_need[AXIS_NUM]{};
    
    int debug_val = 1;

    volatile float  _acs[AXIS_NUM]{};  
    int  _pinStop [AXIS_NUM]{};
    volatile int _endstop_val [AXIS_NUM]{};
    bool  end_inv [AXIS_NUM]{};
    float steps_pr_mm [AXIS_NUM]{};
    int home_dir_sdp[AXIS_NUM] {};
    long home_pos[AXIS_NUM]{};

    
    volatile long servo_counter_20ms[SERVO_NUM]{};
    volatile long servo_counter_work[SERVO_NUM]{};
    volatile long servo_counter_20ms_max[SERVO_NUM]{};
    volatile long servo_counter_work_max[SERVO_NUM]{};

    // Fabion: положения сервоприводов захвата (тики по 10 мкс), задаёт шлюз из настроек: M587 I<серво> U<закрыт> O<открыт>
    volatile long servo_close_pos[SERVO_NUM]{136, 136, 136, 150, 150};
    volatile long servo_open_pos[SERVO_NUM]{115, 115, 115, 150, 150};
int _tool_recognise_pin[8] {};

  private:
    int _pinStep[AXIS_NUM]{};
    int  _pinDir[AXIS_NUM]{};
    int  _pinEn [AXIS_NUM]{};
    

      
      //long int koord[AXIS_NUM]{};     
      


      
      

} ;
extern StepDirDriverPos motors;