#include "motor_data.h"
#include "drive_3508.h"
#include "drive_2006.h"
#include "drive_6020.h"
#include "can_config.h"
debug debugerr;
void DJImotor_ID_set(uint8_t fri_left, uint8_t fri_right, uint8_t trigger, uint8_t yaw)
{
    (void)fri_left;
    (void)fri_right;

    trigger_date.motor_id     = STDID_1 + trigger;
    yaw_gimbal_motor.motor_id = yaw;
}
