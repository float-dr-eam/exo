#include "ComsMCU.h"
#include "StatusLed.h"
#include "StatusDefs.h"
#include "Time_Helper.h"
#include "UARTHandler.h"
#include "uart_commands.h"
#include "UART_msg_t.h"
#include "Config.h"
#include "error_codes.h"
#include "Logger.h"
#include "ComsLed.h"
#include "SystemReset.h"
#include "RuntimeDiagnostics.h"
#if defined(ARDUINO_ARDUINO_NANO33BLE)
#include <utility/HCICordioTransport.h>
#include <utility/HCI.h>
#endif

#if defined(ARDUINO_ARDUINO_NANO33BLE) | defined(ARDUINO_NANO_RP2040_CONNECT)

#define COMSMCU_DEBUG 0

ComsMCU::ComsMCU(ExoData* data, uint8_t* config_to_send):_data{data}
{
    /* switch (config_to_send[config_defs::battery_idx])
    {
    case (uint8_t)config_defs::battery::smart:
        _battery = new SmartBattery();
        break;
    case (uint8_t)config_defs::battery::dumb:
        _battery = new RCBattery();
        break;
    default:
        //logger::println("ERROR: ComsMCU::ComsMCU->Unrecognized battery type!");
        _battery = new RCBattery();
        break;
    } */

    // _battery->init();
    _exo_ble = new ExoBLE();
    _exo_ble->setup();
    #if defined(ARDUINO_ARDUINO_NANO33BLE)
    pinMode(2, INPUT);
    #endif
    #if RUNTIME_DIAGNOSTICS
    pinMode(LED_BUILTIN, OUTPUT);
    #endif

    uint8_t rt_data_len = 0;
    switch (config_to_send[config_defs::exo_name_idx])
    {
        case (uint8_t)config_defs::exo_name::bilateral_ankle:
            rt_data_len = rt_data::BILATERAL_ANKLE_RT_LEN;
            break;
        case (uint8_t)config_defs::exo_name::bilateral_hip:
            rt_data_len = rt_data::BILATERAL_HIP_RT_LEN;
            break;
        case (uint8_t)config_defs::exo_name::bilateral_hip_ankle:
            rt_data_len = rt_data::BILATERAL_HIP_ANKLE_RT_LEN;
            break;
        case (uint8_t)config_defs::exo_name::bilateral_arm:
            rt_data_len = rt_data::BILATERAL_ARM_RT_LEN;
            break;
        default:
            rt_data_len = 8;
            break;
    }

    //rt_data::msg_len = rt_data_len
    // logger::print("ComsMCU::ComsMCU->rt_data_len: "); logger::println(rt_data_len);
}

void ComsMCU::handle_ble()
{
    #if COMSMCU_DEBUG
        logger::println("ComsMCU::handle_ble->Start");
    #endif

    bool non_empty_ble_queue = _exo_ble->handle_updates();

    if (non_empty_ble_queue)
    {
        #if COMSMCU_DEBUG
            logger::println("ComsMCU::handle_ble->non_empty_ble_queue");
        #endif

        BleMessage msg = ble_queue::pop();
        _process_complete_gui_command(&msg);

        #if COMSMCU_DEBUG
            logger::println("ComsMCU::handle_ble->processed message");
        #endif
    }

    #if COMSMCU_DEBUG
        logger::println("ComsMCU::handle_ble->End");
    #endif
}

void ComsMCU::local_sample()
{
    #if COMSMCU_DEBUG
        logger::println("ComsMCU::local_sample->Start");
    #endif

    Time_Helper* t_helper = Time_Helper::get_instance();
#if defined(ARDUINO_ARDUINO_NANO33BLE)
    static uint32_t last_pgood_sample_ms = 0;
    const uint32_t now_ms = millis();
    if (uint32_t(now_ms - last_pgood_sample_ms) >= 20)
    {
        last_pgood_sample_ms = now_ms;
        _buck_pgood.sample(digitalRead(2) == HIGH);
    }
#endif
    static const float context = t_helper->generate_new_context();
    static float del_t = 0;
    del_t += t_helper->tick(context);

    if (del_t > (BLE_times::_status_msg_delay/2)) 
    {
        /* static float filtered_value = _battery->get_parameter();
        float raw_battery_value = _battery->get_parameter();
        filtered_value = utils::ewma(raw_battery_value, filtered_value, k_battery_ewma_alpha);
        _data->battery_value = filtered_value; */
        del_t = 0;
    }

    #if !RUNTIME_DIAGNOSTICS
    ComsLed::get_instance()->life_pulse();
    #endif
    _maybe_system_reset();

    #if COMSMCU_DEBUG
        logger::println("ComsMCU::local_sample->End");
    #endif
}

void ComsMCU::update_UART()
{
    #if COMSMCU_DEBUG
        logger::println("ComsMCU::update_UART->Start");
    #endif

    static Time_Helper* t_helper = Time_Helper::get_instance();
    static const float _context = t_helper->generate_new_context();
    static float del_t = 0;
    del_t += t_helper->tick(_context);
    
    if (del_t > UART_times::UPDATE_PERIOD)
    {
        UARTHandler* handler = UARTHandler::get_instance();
        UART_msg_t msg = handler->poll(UART_times::COMS_MCU_TIMEOUT);

        // 蓝牙仍显示连接时，波形和改参回执也可能已停发。Teensy 只认握手完成且发送正常的连接。
        const bool up = _exo_ble->control_link_ready();
        const uint32_t now = millis();
        if (_reported_link.report_due(up, now)) {
            UART_msg_t heartbeat = {};
            heartbeat.command = UART_command_names::control_link;
            heartbeat.len = 1;
            heartbeat.data[0] = up ? 1.0f : 0.0f;
            handler->UART_msg(heartbeat);//发送蓝牙的连接状态
            _reported_link.record(up, now);
        }
        // 先通过 UART 告知 Teensy 链路失效，再请求断开，避免等蓝牙断开才撤销许可。
        _exo_ble->disconnect_stalled();

        if (msg.command)
        {
            if (msg.command == UART_command_names::update_controller_param_ack)
            {
                _send_param_update_ack(msg);
            }
            else if (msg.command == UART_command_names::param_value && msg.len == 8)
            {
                BleMessage reply;
                reply.command = ble_names::read_param;
                reply.is_complete = true;
                reply.expecting = 9;
                reply.data[0] = msg.joint_id;
                for (int i = 0; i < msg.len; ++i) reply.data[i + 1] = msg.data[i];
                const bool queued = _exo_ble->send_message(reply);
                runtime_diagnostics::print("\n[NPR] joint=%u queued=%u\n", unsigned(msg.joint_id), unsigned(queued));
            }
            else
            {
                UART_command_utils::handle_msg(handler, _data, msg);
            }
        }

        del_t = 0;
    }

    #if COMSMCU_DEBUG
        logger::println("ComsMCU::update_UART->End");
    #endif
}


void ComsMCU::update_gui() 
{
    #if COMSMCU_DEBUG
        logger::println("ComsMCU::update_gui->Start");
    #endif

    static Time_Helper* t_helper = Time_Helper::get_instance();
    static float my_mark = _data->mark;
    static float rt_floats[rt_data::len] = {0};
    uint8_t i2c_sample_count = 0;

    //Get real time data from ExoData and send to GUI
    const bool new_rt_data = real_time_i2c::poll(rt_floats, &i2c_sample_count);
    static float del_t_no_msg = millis();

    if (new_rt_data || rt_data::new_rt_msg)
    {
        del_t_no_msg = millis();

        #if COMSMCU_DEBUG
            logger::println("ComsMCU::update_gui->new_rt_data");
        #endif

        _life_pulse();
        rt_data::new_rt_msg = false;

        BleMessage rt_data_msg = BleMessage();
        rt_data_msg.command = ble_names::send_real_time_data;
        rt_data_msg.expecting = new_rt_data ? i2c_sample_count : rt_data::received_len;

        for (int i = 0; i < rt_data_msg.expecting; i++)
        {   
            #if REAL_TIME_I2C
                rt_data_msg.data[i] = rt_floats[i];
            #else
                rt_data_msg.data[i] = rt_data::float_values[i];
            #endif
        }

        if (my_mark < _data->mark)
        {
            my_mark = _data->mark;
            rt_data_msg.data[_mark_index] = my_mark;
        }

        _exo_ble->send_message(rt_data_msg);

        #if COMSMCU_DEBUG
            logger::println("ComsMCU::update_gui->sent message");
        #endif
    } 
    else 
    {
        //If we should be getting messages and we dont for 1 second, spin on error
        uint16_t exo_status = _data->get_status();
        const bool correct_status = (exo_status == status_defs::messages::trial_on) || 
            (exo_status == status_defs::messages::fsr_calibration) || 
            (exo_status == status_defs::messages::fsr_refinement) ||
            (exo_status == status_defs::messages::error);

        if (correct_status)
        {
            // if (millis() - del_t_no_msg > 3000)
            // {
            //     #if COMSMCU_DEBUG
            //          logger::println("ComsMCU::update_gui->No message for 3 second");
            //     #endif
            //     while (true)
            //     {
            //         logger::println("ComsMCU::update_gui->No message for 3 second");
            //         delay(10000);
            //     }
            // }
        }
    }

    // Send filtered buck power-good status separately from real-time telemetry.
    static float status_context = t_helper->generate_new_context(); 
    static float del_t_power_status = 0;
    del_t_power_status += t_helper->tick(status_context);
    if (del_t_power_status > 250000)
    {
        #if COMSMCU_DEBUG
            logger::println("ComsMCU::update_gui->Sending power status");
        #endif

#if defined(ARDUINO_ARDUINO_NANO33BLE)
        BleMessage power_status_msg = BleMessage();
        power_status_msg.command = ble_names::send_power_status;
        power_status_msg.expecting = ble_command_helpers::get_length_for_command(power_status_msg.command);
        power_status_msg.data[0] = static_cast<float>(_buck_pgood.status());
        _exo_ble->send_message(power_status_msg);
#endif
        del_t_power_status = 0;

        #if COMSMCU_DEBUG
            logger::println("ComsMCU::update_gui->sent power status");
        #endif
    }

    #if COMSMCU_DEBUG
        logger::println("ComsMCU::update_gui->End");
    #endif
}

void ComsMCU::handle_errors()
{
    #if COMSMCU_DEBUG
        logger::println("ComsMCU::handle_errors->Start");
    #endif

    static ErrorCodes error_code = NO_ERROR;
    static uint8_t error_joint_id = 0;

    if (_data->error_code != static_cast<int>(error_code) ||
        _data->error_joint_id != error_joint_id)
    {
        error_code = static_cast<ErrorCodes>(_data->error_code);
        error_joint_id = _data->error_joint_id;
        _exo_ble->send_error(_data->error_code, _data->error_joint_id);
    }

    #if COMSMCU_DEBUG
        logger::println("ComsMCU::handle_errors->End");
    #endif
}

void ComsMCU::_process_complete_gui_command(BleMessage* msg) 
{
    if (!_exo_ble->control_link_ready() &&
        (msg->command == ble_names::start || msg->command == ble_names::motors_on ||
         msg->command == ble_names::update_param || msg->command == ble_names::read_param)) return;
    #if COMSMCU_DEBUG
        logger::println("ComsMCU::_process_complete_gui_command->Start");
        BleMessage::print(*msg);
    #endif

    switch (msg->command)
    {
    case ble_names::start:
        ble_handlers::start(_data, msg);
        break;
    case ble_names::stop:
        ble_handlers::stop(_data, msg);
        break;
    case ble_names::cal_trq:
        ble_handlers::cal_trq(_data, msg);
        break;
    case ble_names::cal_fsr:
        ble_handlers::cal_fsr(_data, msg);
        break;
    case ble_names::assist:
        ble_handlers::assist(_data, msg);
        break;
    case ble_names::resist:
        ble_handlers::resist(_data, msg);
        break;
    case ble_names::motors_on:
        ble_handlers::motors_on(_data, msg);
        break;
    case ble_names::motors_off:
        ble_handlers::motors_off(_data, msg);
        break;
    case ble_names::mark:
        ble_handlers::mark(_data, msg);
        break;
    case ble_names::new_fsr:
        ble_handlers::new_fsr(_data, msg);
        break;
    case ble_names::new_trq:
        ble_handlers::new_trq(_data, msg);
        break;
    case ble_names::read_param:
    {
        if (msg->expecting != 5) break;
        UART_msg_t query = {};
        query.command = UART_command_names::read_param;
        query.joint_id = uint8_t(msg->data[0]);
        query.len = 4;
        for (int i = 0; i < query.len; ++i) query.data[i] = msg->data[i + 1];
        UARTHandler::get_instance()->UART_msg(query);
        break;
    }
    case ble_names::update_param:
    {
        param_update::Request request;
        param_update::RejectionReason reason = ble_handlers::update_param(_data, msg, &request);
        if (reason != param_update::RejectionReason::accepted)
        {
            _send_param_update_ack(request, false, reason);
        }
        break;
    }
    case ble_names::reset_system:
        _schedule_system_reset();
        break;
    default:
        logger::println("ComsMCU::_process_complete_gui_command->No case for command!", LogLevel::Error);
        break;
    }

    #if COMSMCU_DEBUG
        logger::println("ComsMCU::_process_complete_gui_command->End");
    #endif
}

void ComsMCU::_send_param_update_ack(
    const param_update::Request& request,
    bool accepted,
    param_update::RejectionReason reason)
{
    BleMessage ack_msg = BleMessage();
    ack_msg.command = ble_names::param_update_ack;
    ack_msg.expecting = ble_command_helpers::get_length_for_command(ack_msg.command);
    ack_msg.is_complete = true;
    ack_msg.data[0] = request.joint_id;
    ack_msg.data[1] = request.controller_id;
    ack_msg.data[2] = request.param_index;
    ack_msg.data[3] = accepted ? 1.0f : 0.0f;
    ack_msg.data[4] = (float)((uint8_t)reason);
    const bool queued = _exo_ble->send_message(ack_msg);
    runtime_diagnostics::print("\n[NPA] joint=%u ctrl=%u idx=%u accepted=%u reason=%u queued=%u\n",
        unsigned(request.joint_id), unsigned(request.controller_id), unsigned(request.param_index),
        unsigned(accepted), unsigned(reason), unsigned(queued));
}

void ComsMCU::_send_param_update_ack(UART_msg_t msg)
{
    param_update::Request request;
    request.joint_id = msg.joint_id;
    uint8_t accepted_raw = 0;
    uint8_t reason_raw = (uint8_t)param_update::RejectionReason::malformed;

    bool parsed = (msg.len == (uint8_t)UART_command_enums::controller_param_ack::LENGTH) &&
        param_update::try_float_to_uint8(
            msg.data[(uint8_t)UART_command_enums::controller_param_ack::CONTROLLER_ID],
            &request.controller_id) &&
        param_update::try_float_to_uint8(
            msg.data[(uint8_t)UART_command_enums::controller_param_ack::PARAM_INDEX],
            &request.param_index) &&
        param_update::try_float_to_uint8(
            msg.data[(uint8_t)UART_command_enums::controller_param_ack::ACCEPTED],
            &accepted_raw) &&
        param_update::try_float_to_uint8(
            msg.data[(uint8_t)UART_command_enums::controller_param_ack::REASON],
            &reason_raw);

    if (!parsed)
    {
        logger::println("ComsMCU::_send_param_update_ack rejected malformed UART ack", LogLevel::Warn);
        reason_raw = (uint8_t)param_update::RejectionReason::malformed;
        accepted_raw = 0;
    }

    _send_param_update_ack(
        request,
        accepted_raw != 0,
        (param_update::RejectionReason)reason_raw);
}

void ComsMCU::_schedule_system_reset()
{
    _reset_pending = true;
    _reset_start_ms = millis();
}

void ComsMCU::_maybe_system_reset()
{
    if (!_reset_pending)
    {
        return;
    }
    if ((millis() - _reset_start_ms) < _reset_delay_ms)
    {
        return;
    }

    UARTHandler* uart_handler = UARTHandler::get_instance();
    UART_msg_t tx_msg;
    tx_msg.command = UART_command_names::get_system_reset;
    tx_msg.joint_id = 0;
    tx_msg.len = 0;
    uart_handler->UART_msg(tx_msg);
    delay(10);

    exo_system_reset();
}

void ComsMCU::completed_loop()
{
    #if RUNTIME_DIAGNOSTICS
    const uint32_t now_ms = millis();
    digitalWrite(LED_BUILTIN, _loop_heartbeat.update(now_ms) ? HIGH : LOW);
    static uint32_t cycles = 0, last_print_ms = 0;
    ++cycles;
    if (uint32_t(now_ms - last_print_ms) >= RUNTIME_DIAGNOSTICS_INTERVAL_MS)
    {
        last_print_ms = now_ms;
        const auto stats = real_time_i2c::stats();
        const long age = stats.rx_packets ? long(uint32_t(now_ms - stats.last_rx_ms)) : -1;
        runtime_diagnostics::print("[N] ms=%lu run=%lu rx=%lu age=%ld bad=%lu ov=%lu ble=%u\n",
            (unsigned long)now_ms, (unsigned long)cycles, (unsigned long)stats.rx_packets,
            age, (unsigned long)stats.invalid, (unsigned long)stats.overwritten, _exo_ble->connected());
        runtime_diagnostics::print("[NBLE] ok=%lu fail=%lu us=%lu max=%lu defer=%lu\n",
            (unsigned long)_exo_ble->notifications_ok, (unsigned long)_exo_ble->notifications_failed,
            (unsigned long)_exo_ble->last_notify_us, (unsigned long)_exo_ble->max_notify_us,
            (unsigned long)_exo_ble->notifications_deferred);
        runtime_diagnostics::print("[NACL] pending=%u capacity=%u blocked=%lu ready=%u\n",
            unsigned(_exo_ble->acl_pending()), unsigned(_exo_ble->acl_capacity()),
            (unsigned long)_exo_ble->credit_blocked_checks, unsigned(_exo_ble->control_link_ready()));
        #if defined(ARDUINO_ARDUINO_NANO33BLE)
        runtime_diagnostics::print("[NHCI] dropped=%lu malformed=%lu\n",
            (unsigned long)HCICordioTransport.droppedChunks(), (unsigned long)HCI.malformedPackets());
        #endif
    }
    #endif
}

void ComsMCU::_life_pulse()
{
    #if COMSMCU_DEBUG
        logger::println("ComsMCU::_life_pulse->Start");
    #endif

    static int count = 0;
    count++;

    if (count > k_pulse_count)
    {
        count = 0;
        digitalWrite(coms_micro_pins::blue, !digitalRead(coms_micro_pins::blue));
    }

    #if COMSMCU_DEBUG
        logger::println("ComsMCU::_life_pulse->End");
    #endif
}
#endif
