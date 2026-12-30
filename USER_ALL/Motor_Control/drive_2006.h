#ifndef __2006_DRIVER_H
#define __2006_DRIVER_H
#include "main.h"
#include "motor_pid.h"
#include <stdint.h>
#include <stdbool.h>
#include "motor_data.h"
#define M2006_REDUCTION_RATIO 11.000000f //?????:36:1

#define TARGET_SPEED_TOLERANCE    50     
#define BLOCK_DETECTION_TIMEOUT   70      
#define BLOCK_COUNT_RESET_TIMEOUT 500   
#define REVERSE_RUN_DURATION      80     
#define REVERSE_SPEED             -1000   
#define SPEED_UPDATE_INTERVAL     10      
#define BLOCK_STOP_DURATION       1000    
#define BLOCK_TIMES								5			

/*¦Ë??PID????*/
#define UP2006_SPEEDPID_POSITION_KP 2.5f
#define UP2006_SPEEDPID_POSITION_KI 0.0f
#define UP2006_SPEEDPID_POSITION_KD 0.0f

#define UP2006_POSPID_POSITION_KP 1.0f
#define UP2006_POSPID_POSITION_KI 0.0f
#define UP2006_POSPID_POSITION_KD 0.0f
/*?????PID????*/
#define UP2006_SPEEDPID_DELTA_KP 3.0f
#define UP2006_SPEEDPID_DELTA_KI 0.0f
#define UP2006_SPEEDPID_DELTA_KD 0.0f

typedef enum {
    MOTOR_STATE_NORMAL,    		
    MOTOR_STATE_BLOCKED,   			
    MOTOR_STATE_REVERSE,    		
	  MOTOR_STATE_REVERSE_DELAY,  
		MOTOR_STATE_BLOCK_STOP   
} MotorState;

typedef struct{
	
	uint8_t motor_id;
	
	int  expand_ecd;
	
	int  cylinder_number;
	
	int16_t record_last_ecd;

	int  last_expand_ecd;
		
	motor_measure_t basic_data;
	
  pid_type_def  position_control_data;
	
	pid_type_def  speed_control_data;
	
	pid_type_def  currrent_control_data;
	
	MotorState  state;          
	
  uint32_t    block_timer;    
	
  uint32_t    reverse_timer; 
	
  uint32_t reverse_delay_timer;  
	
	uint8_t block_count;          
	
	uint32_t stop_timer;     
	
	uint32_t rotor_round ;
  uint32_t rotor_total_deg ;
   uint32_t last_ecd;  
  uint32_t ecd_inited ;
	
}M2006_HandleTypeDef;

extern void M2006_PIDInit(void);

extern M2006_HandleTypeDef trigger_date;


/**
  * @func			void M2006_GetBasicData(M2006_HandleTypeDef* device)
  * @brief          ???2006?????????
  * @param[in]      device:2006??????
  * @retval         none
  */
void M2006_GetBasicData(M2006_HandleTypeDef* device);
extern void send_to_2006(int16_t vlaue);
extern void trigger_motor_control(int16_t trigger_rpm);  
extern void trigger_motor_angle(int16_t trigger_angle);
extern void trigger_motor_angle2(float target_output_deg);

#endif
