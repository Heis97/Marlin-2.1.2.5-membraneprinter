#include "../../../inc/MarlinConfig.h"
#include "../../gcode.h"
#include "../../../module/planner.h"
#include "../../../module/string_periphery.h"

void GcodeSuite::M577() {
  if (parser.seen('V') && parser.seen('I') && parser.intval('I')>=0 && parser.intval('I')<SERVO_NUM) 
  {
    motors.servo_counter_work_max[parser.intval('I')] = (long)parser.intval('V');
  } 

if (parser.seen('U') && parser.seen('I') && parser.intval('I')>=0 && parser.intval('I')<SERVO_NUM) 
  {
    motors.servo_counter_work_max[parser.intval('I')] =  motors.servo_close_pos[parser.intval('I')];
  } 
  if (parser.seen('O') && parser.seen('I') && parser.intval('I')>=0 && parser.intval('I')<SERVO_NUM) 
  {
    motors.servo_counter_work_max[parser.intval('I')] =  motors.servo_open_pos[parser.intval('I')];
  } 
}
