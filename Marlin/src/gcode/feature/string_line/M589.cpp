//M576 linear speed control
#include "../../../inc/MarlinConfig.h"
#include "../../gcode.h"
#include "../../../module/planner.h"
#include "../../../module/string_periphery.h"

void GcodeSuite::M589() {
    if (parser.seen('X')) 
    {
        // Fabion: базирование всех осей — сначала Z1..Z3, потом X,Y
        // Мембранный: K<маска моторов Z> — только эти Z (бит n = мотор n); Q0 — моторы 0/1 не базировать
        const uint8_t zm = parser.seen('K') ? (uint8_t)parser.intval('K') : (uint8_t)0xFF;
        const bool    xy = parser.seen('Q') ? parser.intval('Q') != 0 : true;
        motors.home_all_cartesian(parser.floatval('X'), zm, xy);
    }
    
    if (parser.seen('Y')) 
    {
        motors.home_delta_calibr(parser.floatval('Y'));
    }

    if (parser.seen('Z') && parser.seen('E')) 
    {
        motors.move_delta_z(parser.floatval('Z'), parser.intval('E'));
    }

    if (parser.seen('S')) 
    {
        #ifdef KINEMATIK
        motors.ring_buf_en = false;
        #endif
        for(int i=0; i<8;i++)
        {
            motors.step(0L, (byte)i);   // Fabion: через step(0) — заодно прерывается базирование/захват
        }
    }

    if (parser.seen('A')) 
    {
        motors.delta_tcp_serach_x = parser.intval('A');

    }
    if (parser.seen('B')) 
    {
        motors.delta_tcp_serach_y = parser.intval('B');
    }
    // Fabion: M589 F<мс> — фильтр лазеров при поиске сопла (0 — без фильтра)
    if (parser.seen('F'))
    {
        int f = parser.intval('F');
        motors.laser_filter_ms = f < 0 ? 0 : (f > 1000 ? 1000 : f);
    }
    // Fabion: M589 J<0|1> — уровень концевика штока шприца (SYR_END) при срабатывании
    if (parser.seen('J'))
    {
        motors.syr_end_trig_level = parser.intval('J') ? 1 : 0;
    }
    // Fabion: M589 L<0|1> — уровень датчика лазера при перекрытом луче
    if (parser.seen('L'))
    {
        motors.laser_blocked_level = parser.intval('L') ? 1 : 0;
    }
    if (parser.seen('C')) 
    {
        motors.delta_tcp_serach_z = parser.intval('C');
    }

  

    if (parser.seen('P')) 
    {
        motors.wait_time_counter_max = parser.longval('P');
        if(motors.wait_time_counter_max >0)
        {
            motors.wait_time_counter = 0;
            motors.wait_time_counter_en = 1;
            motors.wait_time_counter_done = 0;
        }
        else
        {
            motors.wait_time_counter_en = 0;
        }

    }
}
