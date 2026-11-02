/*
 * 
 * P. Stegall Jan. 2022
*/

#include "Exo.h"
#include "Time_Helper.h"
#include "UARTHandler.h"
#include "UART_msg_t.h"
#include "uart_commands.h"
#include "Logger.h"
#include "RuntimeDiagnostics.h"
#include "CAN.h"

//#define EXO_DEBUG  //Uncomment if you want the debug statements to print to serial monitor

//Arduino compiles everything in the src folder even if not included so it causes and error for the nano if this is not included.
#if defined(ARDUINO_TEENSY36)  || defined(ARDUINO_TEENSY41) 
/*
 * Constructor for the Exo
 * Takes the exo_data
 * Uses initializer list for sides.
 * Only stores these objects, and exo_data pointer.
 */
Exo::Exo(ExoData* exo_data)
: data(exo_data)
, left_side(true, exo_data)      //Constructor: uses initializer list for the sides
, right_side(false, exo_data)    //Constructor: uses initializer list for the sides
#ifdef USE_SPEED_CHECK
    ,speed_check(logic_micro_pins::speed_check_pin)
#endif
, sync_led(logic_micro_pins::sync_led_pin, sync_time::SYNC_START_STOP_HALF_PERIOD_US, sync_time::SYNC_HALF_PERIOD_US, logic_micro_pins::sync_led_on_state, logic_micro_pins::sync_default_pin)  //Create a sync LED object, the first and last arguments (pin) are found in Board.h, and the rest are in Config.h. If you do not have a digital input for the default state you can remove SYNC_DEFAULT_STATE_PIN.
, status_led(logic_micro_pins::status_led_r_pin, logic_micro_pins::status_led_g_pin, logic_micro_pins::status_led_b_pin)  //Create the status LED object.

{
    data->set_default_parameters();
    
    #ifdef EXO_DEBUG
        logger::println("Exo :: Constructor : _data set");
    #endif

    pinMode(logic_micro_pins::motor_stop_pin,INPUT_PULLUP);
    
    #ifdef EXO_DEBUG
        logger::println("Exo :: Constructor : motor_stop_pin Mode set");
    #endif

    // All joint/IMU constructors have finished; configure the telemetry bus
    // explicitly rather than relying on their incidental Wire.begin() calls.
    #if REAL_TIME_I2C
    real_time_i2c::init();
    #endif
};

/* 
 * Run the exo 
 */
bool Exo::run()
{
    runtime_diagnostics::drain_crash_report();
    //Check if we are within the system frequency we want.
    static UARTHandler* handler = UARTHandler::get_instance();
    static Time_Helper* t_helper = Time_Helper::get_instance();
    static float context = t_helper->generate_new_context();

    static float delta_t = 0;
    static uint16_t prev_status = data->get_status();
    delta_t += t_helper->tick(context);

    //Check if the real time data is ready to be sent.
    static float rt_context = t_helper->generate_new_context();
    static float rt_delta_t = 0;

    static const float lower_bound = (float) 1/LOOP_FREQ_HZ * 1000000 * (1 - LOOP_TIME_TOLERANCE);
    
    if (delta_t >= (lower_bound))
    {    
        #if USE_SPEED_CHECK
            logger::print(String(delta_t) + "\n");
            speed_check.toggle();
        #endif

        //Check if we should update the sync LED and record the LED on/off state.
        #if !SYNC_LED_AS_HEARTBEAT
        data->sync_led_state = sync_led.handler();
        #endif
        
        //Check the estop
        data->estop = 0;    // By default, the estop functionality is disabled. To enable it, comment this line out and uncomment the line below.
        //data->estop = digitalRead(logic_micro_pins::motor_stop_pin);

        //If the estop is low, disable all of the motors
        if (data->estop)
        {
            data->for_each_joint([](JointData* j_data, float* args){j_data->motor.enabled = false;});
        }

        // Trace only the first complete pass after motors are enabled. UART
        // changes below are observed at the beginning of the following pass.
        #if RUNTIME_DIAGNOSTICS && defined(ARDUINO_TEENSY41)
        const bool motors_enabled =
            data->left_side.hip.motor.enabled || data->left_side.knee.motor.enabled ||
            data->left_side.ankle.motor.enabled || data->left_side.elbow.motor.enabled ||
            data->left_side.arm_1.motor.enabled || data->left_side.arm_2.motor.enabled ||
            data->right_side.hip.motor.enabled || data->right_side.knee.motor.enabled ||
            data->right_side.ankle.motor.enabled || data->right_side.elbow.motor.enabled ||
            data->right_side.arm_1.motor.enabled || data->right_side.arm_2.motor.enabled;
        runtime_diagnostics::begin_control_pass(motors_enabled);
        #endif
		
        //Record the side data and send new commands to the motors.
        runtime_diagnostics::stage(runtime_diagnostics::Stage::left_side);
        left_side.run_side();
        runtime_diagnostics::stage(runtime_diagnostics::Stage::right_side);
        right_side.run_side();
		
        //Update status LED
        status_led.update(data->get_status());
        #ifdef EXO_DEBUG
            logger::println("Exo::Run:Time_OK");
            logger::println(delta_t);
            logger::println(((float)1 / LOOP_FREQ_HZ * 1000000 * (1 + LOOP_TIME_TOLERANCE)));
        #endif

        //Check for incoming UART messages
        runtime_diagnostics::stage(runtime_diagnostics::Stage::uart_poll);
        UART_msg_t msg = handler->poll(UART_times::CONT_MCU_TIMEOUT);       //UART_times::CONT_MCU_TIMEOUT is in Config.h
        runtime_diagnostics::stage(runtime_diagnostics::Stage::uart_handle);
        UART_command_utils::handle_msg(handler, data, msg);

        //Send the coms mcu the real time data every _real_time_msg_delay microseconds
        rt_delta_t += t_helper->tick(rt_context);
        uint16_t exo_status = data->get_status();
        const bool correct_status = (exo_status == status_defs::messages::trial_on) || (exo_status == status_defs::messages::fsr_calibration) || (exo_status == status_defs::messages::fsr_refinement) || (exo_status == status_defs::messages::error);
        
        if ((rt_delta_t >= BLE_times::_real_time_msg_delay) && (correct_status))
        {
            #ifdef EXO_DEBUG
                logger::print("Exo::run->Sending Real Time Message: ");
                logger::println(rt_delta_t);
            #endif
            
            UART_msg_t msg;
            runtime_diagnostics::stage(runtime_diagnostics::Stage::i2c_send);
            UART_command_handlers::get_real_time_data(handler, data, msg, data->config);
            rt_delta_t = 0;
        }

        // Blink only the sync LED after the whole pass completes.
        // Leave LED_BUILTIN (pin 13) available for SPI SCK.
        #if SYNC_LED_AS_HEARTBEAT
        data->sync_led_state = sync_led.heartbeat(millis());
        #endif
        runtime_diagnostics::stage(runtime_diagnostics::Stage::control_complete);
        runtime_diagnostics::end_control_pass();
        #if RUNTIME_DIAGNOSTICS
        static uint32_t cycles = 0, last_print_ms = 0;
        ++cycles;
        const uint32_t now_ms = millis();
        if (uint32_t(now_ms - last_print_ms) >= RUNTIME_DIAGNOSTICS_INTERVAL_MS)
        {
            last_print_ms = now_ms;
            const auto stats = real_time_i2c::stats();
            runtime_diagnostics::print("[T] ms=%lu run=%lu st=%u tx=%lu fail=%lu pack=%lu us=%lu max=%lu err=%u\n",
                (unsigned long)now_ms, (unsigned long)cycles, data->get_status(),
                (unsigned long)stats.tx_ok, (unsigned long)stats.tx_failed, (unsigned long)stats.pack_failed,
                (unsigned long)stats.last_tx_us, (unsigned long)stats.max_tx_us, stats.last_tx_error);
            runtime_diagnostics::print("[I2C] wr=%u streak=%lu rec=%lu skip=%lu\n",
                stats.last_written, (unsigned long)stats.consecutive_failures,
                (unsigned long)stats.recoveries, (unsigned long)stats.retry_skipped);
            const auto can_stats = CAN::getInstance()->stats();
            runtime_diagnostics::print("[CAN] rx=%lu dispatch=%lu bad=%lu unknown=%lu overrun=%lu budget=%lu last=0x%lX unk=0x%lX\n",
                (unsigned long)can_stats.received, (unsigned long)can_stats.dispatched,
                (unsigned long)can_stats.invalid, (unsigned long)can_stats.unmatched,
                (unsigned long)can_stats.overrun, (unsigned long)can_stats.budget_hits,
                (unsigned long)can_stats.last_rx_id, (unsigned long)can_stats.last_unmatched_id);
            for (const MotorData* motor : {&data->right_side.hip.motor, &data->left_side.hip.motor})
            {
                const auto& diag = motor->can_diagnostics;
                const JointData* joint = data->get_joint_with(uint8_t(motor->id));
                runtime_diagnostics::print("[MC%u] used=%u en=%u on=%u tx=%lu mb=%lu q=%lu fail=%lu invalid=%lu id=0x%lX cmd=%.3f\n",
                    uint8_t(motor->id), unsigned(joint && joint->is_used), unsigned(motor->enabled), unsigned(motor->is_on),
                    (unsigned long)diag.tx_attempts, (unsigned long)diag.tx_mailbox, (unsigned long)diag.tx_queued,
                    (unsigned long)diag.tx_failed, (unsigned long)diag.tx_invalid,
                    (unsigned long)diag.last_tx_id, diag.last_tx_torque);
                runtime_diagnostics::print("[MR%u] seen=%lu ok=%lu reject=%lu paused=%lu state=%u id=0x%lX fn=0x%02X\n",
                    uint8_t(motor->id), (unsigned long)diag.rx_seen, (unsigned long)diag.rx_accepted,
                    (unsigned long)diag.rx_rejected, (unsigned long)diag.rx_while_disabled,
                    unsigned(diag.response_state),
                    (unsigned long)diag.last_rx_id, unsigned(diag.last_rx_function));
            }
        }
        #if MOTOR_KINEMATICS_LOG
        static uint32_t last_motor_log_ms = 0;
        if (uint32_t(now_ms - last_motor_log_ms) >= MOTOR_KINEMATICS_INTERVAL_MS)
        {
            last_motor_log_ms = now_ms; // No catch-up burst after a delayed pass.
            if (Serial)
            {
                // CAN::poll supplies this receipt/dispatch time; it is not the
                // motor's internal sampling clock or a CAN hardware timestamp.
                const uint32_t log_us = micros();
                for (const MotorData* motor : {&data->right_side.hip.motor, &data->left_side.hip.motor})
                {
                    const auto& feedback = motor->torque_feedback;
                    const long age_ms = feedback.received ? long(uint32_t(log_us - feedback.last_us) / 1000) : -1;
                    const bool valid = feedback.fresh(log_us) && isfinite(motor->p) &&
                                       isfinite(motor->v) && isfinite(motor->i);
                    const auto position = motor->position_reference.point(log_us);
                    runtime_diagnostics::print("[M%u] seq=%lu rx_us=%lu log_us=%lu age=%ld valid=%u en=%u st=%u P=%.5f V=%.5f I=%.3f est=%.3f ep=%lu pv=%u Pr=%.5f\n",
                        uint8_t(motor->id), (unsigned long)feedback.sequence,
                        (unsigned long)feedback.last_us, (unsigned long)log_us,
                        age_ms, unsigned(valid), unsigned(motor->enabled), data->get_status(),
                        motor->p, motor->v, motor->i, feedback.smoothed * motor->gearing,
                        (unsigned long)position.epoch, unsigned(position.valid), position.relative);
                }
            }
        }
        #endif
        #endif
        delta_t = 0;
        return true;
    }

    return false;
};



#endif
