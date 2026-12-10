#define _MOT_FORMAT_C

#include "application.h"
#include "motlib.h"
#include "format_collimation.h"
#include "../Protocol/protocol.h"

/*
 * Motori controllati con 16 micro-step
 * 1 STEP = 0.0508mm;
 * 1 Unit = 3.175 um;
 */
#define um_PER_PULSE    3.175 
#define TC1_BASE_CLOCK 3000000  // TC1 module clock source (verify in the MCC configuration))
#define TC1_FREQ 96000          // TC1 scaled period

#define STEPs_TO_PERIOD(speed,mode) (( ( TC1_FREQ / ( 2 * MICROSTEP(mode)) )  / (speed)) - 1) // Converts Step/second to period pulses
#define TIME_ms_TO_RAMP(ms) (ms * TC1_FREQ/ 2000) // Converts ms acceleration in ramp period

// Defines the motor performances
#define LR_STEPPING_MODE MOT_uSTEP_16
#define SPEED_LR_STEP_PER_SEC 1000
#define INIT_SPEED_LR_STEP_PER_SEC 50
#define LR_RAMP_RATE 10

#define FRONT_STEPPING_MODE MOT_uSTEP_16
#define SPEED_FRONT_STEP_PER_SEC 1000
#define INIT_SPEED_FRONT_STEP_PER_SEC 50
#define FRONT_RAMP_RATE 10

#define BACK_STEPPING_MODE MOT_uSTEP_16
#define SPEED_BACK_STEP_PER_SEC 1000
#define INIT_SPEED_BACK_STEP_PER_SEC 50
#define BACK_RAMP_RATE 10

#define TRAP_STEPPING_MODE MOT_uSTEP_16
#define SPEED_TRAP_STEP_PER_SEC 300
#define INIT_SPEED_TRAP_STEP_PER_SEC 50
#define TRAP_RAMP_RATE 10

#define MAX_LR_STEPS_SUM 10000 // The maximum sum from the positions to prevent left and right contact
#define MAX_LR_STEPS 8000     // The maximum position for both left and right

#define LEFT_ZERO_STEPS     630 // About 2mm -> 2000 / 3.175
#define RIGHT_ZERO_STEPS    630 // About 2mm -> 2000 / 3.175
#define BACK_ZERO_STEPS 0 
#define FRONT_ZERO_STEPS 0 
#define TRAP_ZERO_STEPS 0 

static bool command_activated = false;
static int  current_index = -1;
static int  target_index = -1;


static void formatCallback(TC_COMPARE_STATUS status, uintptr_t context); //!< Timer Callback for the format collimation
static void motorPositioning(MOTOR_STRUCT_t* pMotor);


/**
 * Format Initialization function.
 */
void formatInit(void){
    
    // Command execution data initialization    
    command_activated = false;
    current_index = -1;
    target_index = -1;
    
    // Updates the Status register
    SystemStatusRegister.format_2d_activity = FORMAT_UNDEFINED;
    SystemStatusRegister.format_selected_index = 0;
    encodeStatusRegister(&SystemStatusRegister);
    

    // TC1 Setup
    TC1_CompareCallbackRegister(formatCallback, 0);// Registers the working callback to the TC1 timer
    TC1_CompareStop();    
    TC1_Compare16bitPeriodSet((long) TC1_BASE_CLOCK / (long) TC1_FREQ);
    
    
    // Sets the Motor performances
    leftMotorStruct.run_period = STEPs_TO_PERIOD(SPEED_LR_STEP_PER_SEC, LR_STEPPING_MODE);
    leftMotorStruct.init_period = STEPs_TO_PERIOD(INIT_SPEED_LR_STEP_PER_SEC, LR_STEPPING_MODE);
    leftMotorStruct.ramp_rate = (leftMotorStruct.init_period - leftMotorStruct.run_period)/LR_RAMP_RATE + 1;
    leftMotorStruct.direction_home = MOT_DIRCW;
    leftMotorStruct.direction_field = MOT_DIRCCW;
    leftMotorStruct.stepping_mode = LR_STEPPING_MODE;
    leftMotorStruct.command_running = false;
    leftMotorStruct.command_running = false;
    leftMotorStruct.command_error = 0;
    leftMotorStruct.command_sequence = 0;
    leftMotorStruct.zero_steps = LEFT_ZERO_STEPS;
       
    rightMotorStruct.run_period = STEPs_TO_PERIOD(SPEED_LR_STEP_PER_SEC, LR_STEPPING_MODE);
    rightMotorStruct.init_period = STEPs_TO_PERIOD(INIT_SPEED_LR_STEP_PER_SEC, LR_STEPPING_MODE);
    rightMotorStruct.ramp_rate = (rightMotorStruct.init_period - rightMotorStruct.run_period)/LR_RAMP_RATE + 1;
    rightMotorStruct.direction_home = MOT_DIRCW;
    rightMotorStruct.direction_field = MOT_DIRCCW;
    rightMotorStruct.stepping_mode = LR_STEPPING_MODE;
    rightMotorStruct.command_running = false;
    rightMotorStruct.command_error = 0;
    rightMotorStruct.command_sequence = 0;
    rightMotorStruct.zero_steps = RIGHT_ZERO_STEPS;
    
    backMotorStruct.run_period = STEPs_TO_PERIOD(SPEED_BACK_STEP_PER_SEC, BACK_STEPPING_MODE);
    backMotorStruct.init_period = STEPs_TO_PERIOD(INIT_SPEED_BACK_STEP_PER_SEC, BACK_STEPPING_MODE);
    backMotorStruct.ramp_rate = (backMotorStruct.init_period - backMotorStruct.run_period)/BACK_RAMP_RATE + 1;
    backMotorStruct.direction_home = MOT_DIRCCW;
    backMotorStruct.direction_field = MOT_DIRCW;
    backMotorStruct.stepping_mode = BACK_STEPPING_MODE;
    backMotorStruct.command_running = false;
    backMotorStruct.command_error = 0;
    backMotorStruct.command_sequence = 0;
    backMotorStruct.zero_steps = BACK_ZERO_STEPS;
    
    frontMotorStruct.run_period = STEPs_TO_PERIOD(SPEED_FRONT_STEP_PER_SEC, FRONT_STEPPING_MODE);
    frontMotorStruct.init_period = STEPs_TO_PERIOD(INIT_SPEED_FRONT_STEP_PER_SEC, FRONT_STEPPING_MODE);
    frontMotorStruct.ramp_rate = (frontMotorStruct.init_period - frontMotorStruct.run_period)/FRONT_RAMP_RATE + 1;
    frontMotorStruct.direction_home = MOT_DIRCW;
    frontMotorStruct.direction_field = MOT_DIRCCW;
    frontMotorStruct.stepping_mode = FRONT_STEPPING_MODE;
    frontMotorStruct.command_running = false;
    frontMotorStruct.command_error = 0;
    frontMotorStruct.command_sequence = 0;
    frontMotorStruct.zero_steps = FRONT_ZERO_STEPS;
    
    trapMotorStruct.run_period = STEPs_TO_PERIOD(SPEED_TRAP_STEP_PER_SEC, TRAP_STEPPING_MODE);
    trapMotorStruct.init_period = STEPs_TO_PERIOD(INIT_SPEED_TRAP_STEP_PER_SEC, TRAP_STEPPING_MODE);
    trapMotorStruct.ramp_rate = (trapMotorStruct.init_period - trapMotorStruct.run_period)/TRAP_RAMP_RATE + 1;
    trapMotorStruct.direction_home = MOT_DIRCCW;
    trapMotorStruct.direction_field = MOT_DIRCW;
    trapMotorStruct.stepping_mode = TRAP_STEPPING_MODE;
    trapMotorStruct.command_running = false;
    trapMotorStruct.command_error = 0;
    trapMotorStruct.command_sequence = 0;
    trapMotorStruct.zero_steps = TRAP_ZERO_STEPS;
    
    // Disables all the motors
    motorDisable(&leftMotorStruct);
    motorDisable(&rightMotorStruct);
    motorDisable(&backMotorStruct);
    motorDisable(&frontMotorStruct);
    motorDisable(&trapMotorStruct);

    return;
}

_MOTOR_COMMAND_RETURN_t activateManualFormatCollimation(int front, int back, int left, int right,int trap){
    
    // A command is executing
    if(command_activated) return MOT_RET_ERR_BUSY;    
    
    if(left>=0) leftMotorStruct.target_steps = left;
    if(right>=0) rightMotorStruct.target_steps = right;
    if(front>=0) frontMotorStruct.target_steps = front;
    if(back>=0) backMotorStruct.target_steps = back;
    if(trap>=0) trapMotorStruct.target_steps = trap;
    
    /*
    // Verify the target validity
    if(leftMotorStruct.target_steps > MAX_LR_STEPS) leftMotorStruct.target_steps = MAX_LR_STEPS;
    if(rightMotorStruct.target_steps > MAX_LR_STEPS) rightMotorStruct.target_steps = MAX_LR_STEPS;
    if((leftMotorStruct.target_steps + rightMotorStruct.target_steps) > MAX_LR_STEPS_SUM){
        leftMotorStruct.target_steps -= (leftMotorStruct.target_steps + rightMotorStruct.target_steps - MAX_LR_STEPS_SUM)/2;
        rightMotorStruct.target_steps -= (leftMotorStruct.target_steps + rightMotorStruct.target_steps - MAX_LR_STEPS_SUM)/2;  
    }
    */
    
    // Init command flag
    command_activated = true;
    current_index = -1;
    target_index = -1;
    
    // Updates the Status register
    SystemStatusRegister.format_2d_activity = FORMAT_EXECUTING;
    SystemStatusRegister.format_selected_index = target_index;
    encodeStatusRegister(&SystemStatusRegister);
        
    // Initializes the position procedures
    if(left>=0) activationInitialize(&leftMotorStruct, false);
    if(right>=0) activationInitialize(&rightMotorStruct, false);
    if(back>=0) activationInitialize(&backMotorStruct, false);
    if(front>=0) activationInitialize(&frontMotorStruct, false); // L'ultimo attiva il timer
    manualStartFormatCounter();
    //activationInitialize(&trapMotorStruct, true);
    
    return MOT_RET_STARTED;
}

/**
 * This function activates the collimation format to a predefined collimation slot
 * index, from 0 to MAX_FORMAT_INDEX. (see the MAX_FORMAT_INDEX definition)
 * 
 * 
 * The method checks if the current slot is actually selected before to start:
 * + if the *mode* parameter is set to 0, the method will not move in the case 
 * the target slot is already selected.
 * + if the *mode* parameter is set to 1, the command is always executed.
 *   
 * @param index: is the requested target slot (0:MAX_FORMAT_INDEX)
 * @param mode: if 1, forces the command execution
 * 
 * @return 
 * + MOT_RET_ERR_BUSY: a format command is running
 * + MOT_RET_ERR_INVALID_TARGET: an invalid slot is requested
 * + MOT_RET_STARTED: the command is correctly started
 * + MOT_RET_IN_TARGET: the target slot is already selected
 * 
 */
_MOTOR_COMMAND_RETURN_t activateFormatCollimation(int index, int mode){

    
    if(command_activated) return MOT_RET_ERR_BUSY;    // A command is executing
    if(index < 0) return MOT_RET_ERR_INVALID_TARGET;  // Invalid slot  
    if(index >= MAX_FORMAT_INDEX) return MOT_RET_ERR_INVALID_TARGET;// Invalid slot  
    
    // Force mode: the command is always executed
    if(mode == 0){
        // The current index is equal to the requested index
        if(current_index == index) return MOT_RET_IN_TARGET;        
    }
        
    // Upload the target position to the motors
    if(!protocolGet2DFormat(index, &leftMotorStruct.target_steps, &rightMotorStruct.target_steps, &frontMotorStruct.target_steps, &backMotorStruct.target_steps, &trapMotorStruct.target_steps)) return MOT_RET_ERR_INVALID_TARGET;
    
    // Verify the target validity
    if(leftMotorStruct.target_steps > MAX_LR_STEPS) leftMotorStruct.target_steps = MAX_LR_STEPS;
    if(rightMotorStruct.target_steps > MAX_LR_STEPS) rightMotorStruct.target_steps = MAX_LR_STEPS;
    if((leftMotorStruct.target_steps + rightMotorStruct.target_steps) > MAX_LR_STEPS_SUM){
        leftMotorStruct.target_steps -= (leftMotorStruct.target_steps + rightMotorStruct.target_steps - MAX_LR_STEPS_SUM)/2;
        rightMotorStruct.target_steps -= (leftMotorStruct.target_steps + rightMotorStruct.target_steps - MAX_LR_STEPS_SUM)/2;  
    }
    
    // Init command flag
    command_activated = true;
    current_index = -1;
    target_index = index;
    
    // Updates the Status register
    SystemStatusRegister.format_2d_activity = FORMAT_EXECUTING;
    SystemStatusRegister.format_selected_index = target_index;
    encodeStatusRegister(&SystemStatusRegister);
        
   // Initializes the position procedures
    activationInitialize(&leftMotorStruct, false);
    activationInitialize(&rightMotorStruct, false);
    activationInitialize(&backMotorStruct, false);
    activationInitialize(&frontMotorStruct, false); // L'ultimo attiva il timer
    manualStartFormatCounter();
    
    //activationInitialize(&trapMotorStruct, true);
    
    
    return MOT_RET_STARTED;
}



/**
 * This procedure polls the activation of the five blades.
 * The pick current is then shared in the time reducing the maximum pick power.
 * 
 */
void formatCallback(TC_COMPARE_STATUS status, uintptr_t context){
   
    
    motorPositioning(&leftMotorStruct);   
    motorPositioning(&rightMotorStruct);
    motorPositioning(&backMotorStruct);
    motorPositioning(&frontMotorStruct);
    motorPositioning(&trapMotorStruct);
    
    if(leftMotorStruct.command_running) return;
    if(rightMotorStruct.command_running) return;
    if(backMotorStruct.command_running) return;
    if(frontMotorStruct.command_running) return;
    if(trapMotorStruct.command_running) return;
       
    
    TC1_CompareStop(); 
    if( (leftMotorStruct.command_error + 
            rightMotorStruct.command_error + 
            backMotorStruct.command_error + 
            frontMotorStruct.command_error + 
            trapMotorStruct.command_error) > 0){
        
        // Command terminated in error condition
        current_index = -1;
        target_index = -1;
        
        // Updates the Status register
        SystemStatusRegister.format_2d_activity = FORMAT_UNDEFINED;
        SystemStatusRegister.format_selected_index = 0;
        encodeStatusRegister(&SystemStatusRegister);

        MET_Can_Protocol_returnCommandError(ERROR_IN_FORMAT_POSITIONING);
        
    }else{
        // Command terminated successfully
        current_index = target_index;
        
        // Updates the Status register
        SystemStatusRegister.format_2d_activity = FORMAT_SELECTED;
        SystemStatusRegister.format_selected_index = current_index;
        encodeStatusRegister(&SystemStatusRegister);

        MET_Can_Protocol_returnCommandExecuted(current_index,0);
    }
    
    command_activated = false;
    return;
}   


#define FORMAT_POSITIONING_INITIAL_STEP 1
#define FORMAT_POSITIONING_GET_TO_ZERO_STEP 5
#define FORMAT_POSITIONING_GET_TO_INFIELD_STEP 10
#define FORMAT_POSITIONING_GET_TO_TARGET_POSITION_STEP 15
#define FORMAT_POSITIONING_GET_WAIT_IN_TARGET_STEP 20
void motorPositioning(MOTOR_STRUCT_t* pMotor){   
   
    
    // Returns if not running (already terminated the positioning or not used)
    if(!pMotor->command_running) return;
   
   // The falling edge of the step is not counted
   if(pMotor->step_polarity) {
       motorStep(pMotor, false);
       return ;
   }

    // Ramp/Speed handling: if the scheduled time is not expired no action will be taken
    if(pMotor->time_count >= pMotor->period){
       pMotor->time_count = 0; 
       pMotor->period-=pMotor->ramp_rate;
       if(pMotor->period <= pMotor->run_period) pMotor->period = pMotor->run_period;
    }else{ 
        pMotor->time_count++;
        return ;
    }

   switch(pMotor->command_sequence){
       
       case FORMAT_POSITIONING_INITIAL_STEP: // Prepares for In-Field 
           
           // La fotocellula di zero è già ingaggiata
           if(optoGet(pMotor)){

               // Se i conteggi sono zero, il motore finisce qui
               if(pMotor->target_steps == 0){
                   pMotor->command_sequence = FORMAT_POSITIONING_GET_WAIT_IN_TARGET_STEP;
                   return;
               }
               
               // Deve muovere in-field fino a liberare la fotocellula
               // e successivamente contare il numero di impulsi necessari
               pMotor->command_sequence = FORMAT_POSITIONING_GET_TO_INFIELD_STEP;
               return;
           }
           
           // Se invece si trova già in campo, prima deve rientrare
           // con movimento in-field
           pMotor->command_sequence = FORMAT_POSITIONING_GET_TO_ZERO_STEP;
           return ;

           
       
       case  FORMAT_POSITIONING_GET_TO_ZERO_STEP:
           pMotor->time_count = 0; 
           pMotor->steps = 0; // Reset the steps to be counted for the target            
           pMotor->period = pMotor->init_period;            
           motorOn(pMotor, MOT_TORQUE_HIGH, pMotor->direction_home );                                   
           pMotor->command_sequence = FORMAT_POSITIONING_GET_TO_ZERO_STEP+1;
           return ;
           
       case FORMAT_POSITIONING_GET_TO_ZERO_STEP+1: // Steps until the photocell is released
            if(!isLatched(pMotor)) return ;
            pMotor->command_sequence = FORMAT_POSITIONING_GET_TO_ZERO_STEP+2;           
            return;
          
       case FORMAT_POSITIONING_GET_TO_ZERO_STEP+2:                                    
            if(!optoGet(pMotor)){ 
                motorStep(pMotor, true);
                return;
            }

            // Se i conteggi sono zero, il motore finisce qui
            if(pMotor->target_steps == 0){
                pMotor->command_sequence = FORMAT_POSITIONING_GET_WAIT_IN_TARGET_STEP;
                return;
            }
               
            // Deve muovere in-field fino a liberare la fotocellula
            // e successivamente contare il numero di impulsi necessari
            pMotor->command_sequence = FORMAT_POSITIONING_GET_TO_INFIELD_STEP;
            return;
               
        case FORMAT_POSITIONING_GET_TO_INFIELD_STEP: 
            pMotor->time_count = 0; 
            pMotor->steps = 0; // Reset the steps to be counted for the target
            pMotor->period = pMotor->init_period;            
            motorOn(pMotor, MOT_TORQUE_HIGH, pMotor->direction_field);                                    
            pMotor->command_sequence = FORMAT_POSITIONING_GET_TO_INFIELD_STEP+1;
            return;
            
        case FORMAT_POSITIONING_GET_TO_INFIELD_STEP+1: // Steps until the photocell is released
            if(!isLatched(pMotor)) return ;
            pMotor->command_sequence = FORMAT_POSITIONING_GET_TO_INFIELD_STEP+2;           
            return;
            
        case FORMAT_POSITIONING_GET_TO_INFIELD_STEP+2:                    
            if(optoGet(pMotor)){
                 
                motorStep(pMotor, true);
                pMotor->steps = 0;
                return;
            }

            // VA a contare i passi verso il target
            pMotor->command_sequence = FORMAT_POSITIONING_GET_TO_TARGET_POSITION_STEP;
            return;
            
        case FORMAT_POSITIONING_GET_TO_TARGET_POSITION_STEP:  
            
            // Continua a contare fino ad arrivare al target
            if(pMotor->steps >= pMotor->target_steps){
                pMotor->command_sequence = FORMAT_POSITIONING_GET_WAIT_IN_TARGET_STEP;
                return;
            }
            
            motorStep(pMotor, true);
            return;
           
        case FORMAT_POSITIONING_GET_WAIT_IN_TARGET_STEP:
        default:
            pMotor->command_sequence++;
           
            // Fine sequenza dopo un certo tempo in cui il motore rimane in mantenimento per 
            // assorbire l'inerzia del motore
            if(pMotor->command_sequence > FORMAT_POSITIONING_GET_WAIT_IN_TARGET_STEP + 500){
                     motorDisable(pMotor);
                     pMotor->command_error = 0;
                     pMotor->command_running = false;
                     pMotor->command_sequence = 0;
            }
            return;                       
   }
   
   // Invalid condition
    motorDisable(pMotor);
    pMotor->command_error = 1;
    pMotor->command_running = false;
    pMotor->command_sequence = 0;
    return ;

}

void abortFormat(void){
    
    TC1_CompareStop(); 
    
    leftMotorStruct.command_running = false;
    leftMotorStruct.command_error = 0;
    leftMotorStruct.command_sequence = 0;
    
    rightMotorStruct.command_running = false;
    rightMotorStruct.command_error = 0;
    rightMotorStruct.command_sequence = 0;
    
    backMotorStruct.command_running = false;
    backMotorStruct.command_error = 0;
    backMotorStruct.command_sequence = 0;
    
    frontMotorStruct.command_running = false;
    frontMotorStruct.command_error = 0;
    frontMotorStruct.command_sequence = 0;
    
    trapMotorStruct.command_running = false;
    trapMotorStruct.command_error = 0;
    trapMotorStruct.command_sequence = 0;

    motorDisable(&leftMotorStruct);
    motorDisable(&rightMotorStruct);
    motorDisable(&backMotorStruct);
    motorDisable(&frontMotorStruct);
    motorDisable(&trapMotorStruct);
    
    current_index = -1;
    target_index = -1;
    command_activated = false;
    
    // Updates the Status register
    SystemStatusRegister.format_2d_activity = FORMAT_UNDEFINED;
    SystemStatusRegister.format_selected_index = target_index;
    encodeStatusRegister(&SystemStatusRegister);
    
    MET_Can_Protocol_returnCommandError(ERROR_IN_FORMAT_POSITIONING);
    
}