/**
 * @file MotorData.h
 *
 * @brief Declares a class used to store data for motors to access 
 * 
 * @author P. Stegall 
 * @date Jan. 2022
*/

#ifndef MotorData_h
#define MotorData_h

#include "Arduino.h"

#include "ParseIni.h"
#include "Board.h"
#include "MotorFeedback.h"
#include "MotorPosition.h"

#include <stdint.h>

//Forward declaration
class ExoData;

class MotorData 
{
	public:
        MotorData(config_defs::joint_id id, uint8_t* config_to_send);
        
        /**
         * @brief reconfigures the the motor data if the configuration changes after constructor called.
         * 
         * @param configuration array
         */
        void reconfigure(uint8_t* config_to_send);
        
        config_defs::joint_id id;   /**< Motor id, should be the same as the joint id. */ 
        uint8_t motor_type;         /**< Type of motor being used. */
        float last_command;         /**< CAN equivalent current A; Maxon retains its native command units. */
        float p;                    /**< Module output shaft position, rad, motor direction applied once. */
        float v;                    /**< Module output shaft velocity, rad/s, motor direction applied once. */
        float i;                    /**< Feedback current, A, in the same direction convention as p/v. */
        float kt;                   /**< Module output torque constant, N.m/A, includes internal gearing. */
        motor_feedback::TorqueEstimate torque_feedback; /**< Updated only by accepted CAN feedback. */
        motor_feedback::PositionReference position_reference; /**< Segmented local P; never changes raw p or commands. */
        uint8_t driver_error_code = 0; /**< Last accepted V3 feedback fault, zero when healthy. */
        bool controller_fault = false; /**< Sticky CAN motor fault raised by the joint error manager. */
        struct CanDiagnostics {
            uint32_t tx_attempts = 0, tx_mailbox = 0, tx_queued = 0, tx_failed = 0, tx_invalid = 0;
            uint32_t last_tx_id = 0;
            int last_tx_result = 0; // FlexCAN: 1 mailbox, -1 queued, 0 rejected.
            float last_tx_torque = 0.0f; // Direction-adjusted module output command, N.m.
            uint32_t rx_seen = 0, rx_accepted = 0, rx_rejected = 0, rx_while_disabled = 0;
            uint32_t last_rx_id = 0;
            uint8_t last_rx_function = 0;
            uint32_t last_position_event_log_us = 0;
            motor_feedback::ResponseState response_state = motor_feedback::ResponseState::never_received;
        } can_diagnostics;
        float p_des = 0;            /**< Desired position, not currently used but available for position control */
        float v_des = 0;            /**< Desired velocity, not currently used but available for velocity control */
        float kp = 0;               /**< Proportional gain */
        float kd = 0;               /**< Derivative gain */
        float t_ff = 0;             /**< Torque command */
        
        bool do_zero = false;       // 仅显式请求时置零，由 _Joint::check_calibration() 消费一次。
        bool enabled;               /**< Motor enable state*/
        bool is_on;                 /**< Motor power state */
        bool is_left;               /**< Motor side information 1 if on the left, 0 otherwise */
        bool flip_direction;        /**< Should the motor direction be flipped, if true torque commands and position/velocity information will be inverted */
        float gearing;              /**< Motor gearing used to convert motor position, velocity, and torque between the motor and joint frames. */

        //Timeout state
        int timeout_count;          /**< Number of timeouts in a row */
        int timeout_count_max = 40; /**< Number of timeouts in a row before the motor is disabled */
		
		//Real-time Maxon Motor Reset Feedback
		int maxon_plotting_scalar = 1;

};


#endif
