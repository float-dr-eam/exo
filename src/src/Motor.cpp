/*
 * P. Stegall Jan. 2022
*/

#include "Arduino.h" 

#include "Motor.h"
#include "CAN.h"
#include "ErrorManager.h"
#include "error_codes.h"
#include "Logger.h"
#include "ErrorReporter.h"
#include "RuntimeDiagnostics.h"
#include "MotorCommand.h"
//#define MOTOR_DEBUG           //Uncomment if you want to print debug statments to the serial monitor

//Arduino compiles everything in the src folder even if not included so it causes and error for the nano if this is not included.
#if defined(ARDUINO_TEENSY36)  || defined(ARDUINO_TEENSY41) 

// Message definitions only; the FlexCAN driver is instantiated only in CAN.cpp.
#include "FlexCAN_T4.h"


_Motor::_Motor(config_defs::joint_id id, ExoData* exo_data, int enable_pin)
{
    _id = id;
    _is_left = ((uint8_t)this->_id & (uint8_t)config_defs::joint_id::left) == (uint8_t)config_defs::joint_id::left;
    _data = exo_data;
    _enable_pin = enable_pin;
    _prev_motor_enabled = false; 
    _prev_on_state = false;
    
    #ifdef MOTOR_DEBUG
        logger::print("_Motor::_Motor : _enable_pin = ");
        logger::print(_enable_pin);
        logger::print("\n");
    #endif
    
    pinMode(_enable_pin, OUTPUT);
    
    //Set _motor_data to point to the data specific to this motor.
    switch (utils::get_joint_type(_id))
    {
        case (uint8_t)config_defs::joint_id::hip:
            if (_is_left)
            {
                _motor_data = &(exo_data->left_side.hip.motor);
            }
            else
            {
                _motor_data = &(exo_data->right_side.hip.motor);
            }
            break;
            
        case (uint8_t)config_defs::joint_id::knee:
            if (_is_left)
            {
                _motor_data = &(exo_data->left_side.knee.motor);
            }
            else
            {
                _motor_data = &(exo_data->right_side.knee.motor);
            }
            break;
        
        case (uint8_t)config_defs::joint_id::ankle:
            if (_is_left)
            {
                _motor_data = &(exo_data->left_side.ankle.motor);
            }
            else
            {
                _motor_data = &(exo_data->right_side.ankle.motor);
            }
            break;
        case (uint8_t)config_defs::joint_id::elbow:
            if (_is_left)
            {
                _motor_data = &(exo_data->left_side.elbow.motor);
            }
            else
            {
                _motor_data = &(exo_data->right_side.elbow.motor);
            }
            break;
        case (uint8_t)config_defs::joint_id::arm_1:
            if (_is_left)
            {
                _motor_data = &(exo_data->left_side.arm_1.motor);
            }
            else
            {
                _motor_data = &(exo_data->right_side.arm_1.motor);
            }
            break;
        case (uint8_t)config_defs::joint_id::arm_2:
            if (_is_left)
            {
                _motor_data = &(exo_data->left_side.arm_2.motor);
            }
            else
            {
                _motor_data = &(exo_data->right_side.arm_2.motor);
            }
            break;
    }

    #ifdef MOTOR_DEBUG
        logger::println("_Motor::_Motor : Leaving Constructor");
    #endif

};

bool _Motor::get_is_left() 
{
    return _is_left;
};

config_defs::joint_id _Motor::get_id()
{
    return _id;
};

/*
 * Constructor for the CAN Motor.  
 * We are using multilevel inheritance, so we have a general motor type, which is inherited by the CAN (e.g. TMotor) or other type (e.g. Maxon) since models within these types will share communication protocols, which is then inherited by the specific motor model (e.g. AK60), which may have specific torque constants etc.
 */
_CANMotor::_CANMotor(config_defs::joint_id id, ExoData* exo_data, int enable_pin) //Constructor: type is the motor type
: _Motor(id, exo_data, enable_pin)
{
    _KP_MIN = 0.0f;
    _KP_MAX = 500.0f;
    _KD_MIN = 0.0f;
    _KD_MAX = 5.0f;
    _P_MAX = 12.5f;

    JointData* j_data = exo_data->get_joint_with(static_cast<uint8_t>(id));
    j_data->motor.kt = this->get_Kt();

    _enable_response = false;

    const bool extended = _motor_data->motor_type == uint8_t(config_defs::motor::AK60v3) ||
                          _motor_data->motor_type == uint8_t(config_defs::motor::AK70v3);
    if (!CAN::getInstance()->register_receiver(uint8_t(id), extended, this,
        [](void* context, const CAN_message_t& frame, uint32_t received_us) {
            static_cast<_CANMotor*>(context)->_receive_feedback(frame, received_us);
        })) {
        logger::println("CAN receiver table full", LogLevel::Error);
    }

    #ifdef MOTOR_DEBUG
        logger::println("_CANMotor::_CANMotor : Leaving Constructor");
    #endif
};

void _CANMotor::transaction(float torque)
{
    //Send data and read response 
    runtime_diagnostics::stage(runtime_diagnostics::Stage::motor_tx, uint8_t(_id));
    send_data(torque);
    runtime_diagnostics::stage(runtime_diagnostics::Stage::motor_rx, uint8_t(_id));
    read_data();
    runtime_diagnostics::stage(runtime_diagnostics::Stage::motor_check, uint8_t(_id));
    check_response();
    runtime_diagnostics::stage(runtime_diagnostics::Stage::motor_complete, uint8_t(_id));
};

_CANMotor::~_CANMotor()
{
    CAN::getInstance()->unregister_receiver(this);
}

void _CANMotor::read_data()
{
    CAN::getInstance()->poll();
}
//_receive_feedback是CAN消息接收的回调函数，用于处理从电机接收到的反馈数据。
void _CANMotor::_receive_feedback(const CAN_message_t& msg, uint32_t received_us)
{
    auto& diagnostics = _motor_data->can_diagnostics;
    ++diagnostics.rx_seen;
    diagnostics.last_rx_id = msg.id;
    diagnostics.last_rx_function = msg.flags.extended ? uint8_t(msg.id >> 8) : 0;
    if (!_motor_data->enabled) ++diagnostics.rx_while_disabled;

    // Feedback describes the physical motor even while command output is paused.
    // Output remains gated exclusively in send_data(); accepting a status frame
    // must never enable a motor or start a controller.
    const bool is_v3_protocol = (_motor_data->motor_type == uint8_t(config_defs::motor::AK60v3)) ||
                                (_motor_data->motor_type == uint8_t(config_defs::motor::AK70v3));
    if (is_v3_protocol)
    {
        if (!motor_feedback::accepts_v3_frame(msg.id, uint8_t(_motor_data->id), msg.len,
                                             msg.flags.extended, msg.flags.remote))
        {
            ++diagnostics.rx_rejected;
            return;
        }
        motor_feedback::Sample sample;
        if (!motor_feedback::decode_v3(msg.buf, _v3_feedback_profile, _motor_data->flip_direction, sample))
        {
            ++diagnostics.rx_rejected;
            return;
        }
        _motor_data->p = sample.position;
        _motor_data->v = sample.velocity;
        _motor_data->i = sample.current;
        _motor_data->torque_feedback.update(sample.current, _motor_data->kt, received_us);

        const int8_t temp = static_cast<int8_t>(msg.buf[6] < 128 ? msg.buf[6] : msg.buf[6] - 256);
        const uint8_t error_code = msg.buf[7];
        if (error_code && utils::get_joint_type(_id) == uint8_t(config_defs::joint_id::hip))
            _data->trip_coupled_output();//锁止共享的双侧 DOFC
        if (error_code != 0 && error_code != _motor_data->driver_error_code) {
            logger::print("_CANMotor::read_data(): Joint: ", LogLevel::Error);
            logger::print(static_cast<uint8_t>(_id), LogLevel::Error);
            logger::print(", Driver error code: ", LogLevel::Error);
            logger::print(error_code, LogLevel::Error);
            logger::print(", Temperature: ", LogLevel::Error);
            logger::print(temp, LogLevel::Error);
            logger::println(" C", LogLevel::Error);
            ErrorReporter::get_instance()->report_motor_driver_error(error_code, _id);
        }
        _motor_data->driver_error_code = error_code;
    }
    else
    {
        if (msg.len < 6 || msg.len > 8 || msg.flags.extended || msg.flags.remote ||
            msg.buf[0] != uint8_t(_motor_data->id)) {
            ++diagnostics.rx_rejected;
            return;
        }
        const int direction_modifier = _motor_data->flip_direction ? -1 : 1;
        const uint32_t p_int = (msg.buf[1] << 8) | msg.buf[2];
        const uint32_t v_int = (msg.buf[3] << 4) | (msg.buf[4] >> 4);
        const uint32_t i_int = ((msg.buf[4] & 0xF) << 8) | msg.buf[5];
        _motor_data->p = direction_modifier * _uint_to_float(p_int, -_P_MAX, _P_MAX, 16);
        _motor_data->v = direction_modifier * _uint_to_float(v_int, -_V_MAX, _V_MAX, 12);
        _motor_data->i = direction_modifier * _uint_to_float(i_int, -_I_MAX, _I_MAX, 12);
        _motor_data->torque_feedback.update(_motor_data->i, _motor_data->kt, received_us);
    }
    //  计算位置变化
    const bool new_position_epoch = _motor_data->position_reference.update(
        _motor_data->p, _motor_data->v, _motor_data->enabled, received_us);
    #if RUNTIME_DIAGNOSTICS
    const auto& position = _motor_data->position_reference;
    // 同侧 PE 最多每 250 ms 打印一次，PX 跟随同一次事件，不单独限频。
    const bool log_event = new_position_epoch &&
        (position.epoch == 1 || uint32_t(received_us - diagnostics.last_position_event_log_us) >= 250000);
    if (is_v3_protocol && _position_trace.observe(msg.buf, received_us, _motor_data->enabled,
                                                msg.flags.overrun, log_event ? position.epoch : 0))
    {
        const auto& x = _position_trace;
        const auto& a = x.before;
        const auto& b = x.event;
        const auto& c = x.after;
        // dt 为 Teensy 分发相邻两帧的间隔。tx_us 是事件前最近一次提交成功的时刻，不代表电机收到。
        runtime_diagnostics::print("[PX%u] ep=%lu rx_us=%lu dt=%lu,%lu p=%d,%d,%d v=%d,%d,%d en=%u%u%u ov=%u%u%u tx_us=%lu\n",
            unsigned(_motor_data->id), (unsigned long)x.event_epoch, (unsigned long)b.us,
            (unsigned long)(b.us - a.us), (unsigned long)(c.us - b.us),
            a.pos, b.pos, c.pos, a.speed, b.speed, c.speed,
            unsigned(a.enabled), unsigned(b.enabled), unsigned(c.enabled),
            unsigned(a.overrun), unsigned(b.overrun), unsigned(c.overrun), (unsigned long)x.event_submit_us);
    }
    if (log_event)
    {
        diagnostics.last_position_event_log_us = received_us;
        runtime_diagnostics::print("[PE%u] ep=%lu why=%u rx_us=%lu en=%u P=%.5f dP=%.5f id=%lX len=%u data=%02X%02X%02X%02X%02X%02X%02X%02X\n",
            uint8_t(_motor_data->id), (unsigned long)position.epoch, unsigned(position.reason),
            (unsigned long)received_us, unsigned(_motor_data->enabled), _motor_data->p,
            position.last_delta, (unsigned long)msg.id, unsigned(msg.len),
            unsigned(msg.buf[0]), unsigned(msg.buf[1]), unsigned(msg.buf[2]), unsigned(msg.buf[3]),
            unsigned(msg.buf[4]), unsigned(msg.buf[5]),
            unsigned(msg.len > 6 ? msg.buf[6] : 0), unsigned(msg.len > 7 ? msg.buf[7] : 0));
    }
    #else
    (void)new_position_epoch;
    #endif
    ++diagnostics.rx_accepted;
    _motor_data->timeout_count = 0;
#ifdef MOTOR_DEBUG
    logger::print("_CANMotor::read_data():Got data-");
    logger::print("ID:" + String(uint32_t(_motor_data->id)) + ",");
    logger::print("P:" + String(_motor_data->p) + "rad,V:" + String(_motor_data->v) + "rad/s,I:" + String(_motor_data->i) + "A");
    logger::print("\n");
#endif
}

void _CANMotor::_send_frame(const CAN_message_t& msg)
{
    auto& diagnostics = _motor_data->can_diagnostics;
    ++diagnostics.tx_attempts;
    diagnostics.last_tx_id = msg.id;
    diagnostics.last_tx_result = CAN::getInstance()->send(msg);
    #if RUNTIME_DIAGNOSTICS
    if (diagnostics.last_tx_result == 1 || diagnostics.last_tx_result == -1)
        _position_trace.last_submit_us = micros();
    #endif
    if (diagnostics.last_tx_result == 1) ++diagnostics.tx_mailbox;
    else if (diagnostics.last_tx_result == -1) ++diagnostics.tx_queued;
    else ++diagnostics.tx_failed;
}

void _CANMotor::send_data(float torque)
{
    const bool is_v3_protocol = (_motor_data->motor_type == uint8_t(config_defs::motor::AK60v3)) ||
                                (_motor_data->motor_type == uint8_t(config_defs::motor::AK70v3));
    const JointData* joint = _data->get_joint_with(uint8_t(_id));
    //电机命令结构体
    const motor_command::Command raw{_motor_data->p_des, _motor_data->v_des, _motor_data->kp, _motor_data->kd, torque};
    //电机打包前重新读取两侧反馈并复核许可，避免使用计算力矩时的旧状态。
    const auto requested = joint ? joint->filter_motor_command(raw, micros()) : motor_command::Command{};
    _motor_data->t_ff = requested.torque;
    const uint16_t status = _data->get_status();
    const bool active_trial = status == status_defs::messages::trial_on ||
        status == status_defs::messages::fsr_calibration || status == status_defs::messages::fsr_refinement;
    const bool allowed = motor_command::output_allowed(_motor_data->enabled, active_trial,
        _data->user_paused, _data->estop, _motor_data->controller_fault);
    // Output permission is separate from the requested enable state and from
    // legacy enable() bookkeeping. Pause/fault sends a complete zero command.
    if (!_output_gate.should_send(allowed)) return;

    const motor_command::Limits limits = {_P_MAX, _V_MAX, _KP_MAX, _KD_MAX,
                                           is_v3_protocol ? _T_MAX : _I_MAX};
    const motor_command::Command zero = {};
    motor_command::Packed packed;//命令帧的主要内容
    //电机数据帧打包
    if (!motor_command::pack(allowed ? requested : zero, limits,
                             is_v3_protocol, _motor_data->flip_direction, get_Kt(), packed))
    {
        ++_motor_data->can_diagnostics.tx_invalid;
        if (!motor_command::pack(zero, limits, is_v3_protocol, false, get_Kt(), packed)) return;
    }
    _motor_data->last_command = is_v3_protocol ? packed.feedforward / get_Kt() : packed.feedforward;//电流
    _motor_data->can_diagnostics.last_tx_torque = packed.output_torque;
    //命令帧的完整内容
    CAN_message_t msg = {};
    msg.flags.extended = is_v3_protocol;
    msg.id = is_v3_protocol ? (uint32_t(8) << 8) | uint8_t(_motor_data->id) : uint8_t(_motor_data->id);
    for (uint8_t index = 0; index < 8; ++index) msg.buf[index] = packed.bytes[index];
    //发送命令帧
    _send_frame(msg);
    if (joint && requested.torque != 0.0f && _motor_data->can_diagnostics.last_tx_result == 0)
        joint->output_policy.on_rejected_torque();//失败回调函数
    _output_gate.submitted(allowed, _motor_data->can_diagnostics.last_tx_result);
    _prev_motor_enabled = _motor_data->enabled;
}

void _CANMotor::check_response()
{
    // Constant/zero current cannot prove a driver lost its enable state. Use
    // accepted CAN sample timestamps and leave enable ownership to commands,
    // disabled controllers and the existing fault/stop paths.
    _motor_data->can_diagnostics.response_state =
        _motor_data->torque_feedback.response_state(micros());
};

void _CANMotor::on_off()
{
    if (_data->estop || _motor_data->controller_fault)
    {
        _motor_data->is_on = false;

        // logger::print("_CANMotor::on_off(bool is_on) : E-stop pulled - ");
        // logger::print(uint32_t(_motor_data->id));
        // logger::print("\n");
    }

    if (_prev_on_state != _motor_data->is_on) //If was here to save time, can be removed if making problems, or add overide
    {
        if (_motor_data->is_on)
        {
            digitalWrite(_enable_pin, logic_micro_pins::motor_enable_on_state);

            // logger::print("_CANMotor::on_off(bool is_on) : Power on- ");
            // logger::print(uint32_t(_motor_data->id));
            // logger::print("\n");
        }
        else 
        {
            digitalWrite(_enable_pin, logic_micro_pins::motor_enable_off_state);

            // logger::print("_CANMotor::on_off(bool is_on) : Power off- ");
            // logger::print(uint32_t(_motor_data->id));
            // logger::print("\n");
        }
    }
    _prev_on_state = _motor_data->is_on;

    #ifdef HEADLESS
        delay(2000);    //Two second delay between motor's turning on and enabeling, we've run into some issues with enabling while in headless mode if this delay is not present. 
    #endif

};

bool _CANMotor::enable()
{
    return enable(false);
};

bool _CANMotor::enable(bool overide)
{
    #ifdef MOTOR_DEBUG
        //  logger::print(_prev_motor_enabled);
        //  logger::print("\t");
        //  logger::print(_motor_data->enabled);
        //  logger::print("\t");
        //  logger::print(_motor_data->is_on);
        //  logger::print("\n");
    #endif

    //Only change the state and send messages if the enabled state has changed.
    if ((_prev_motor_enabled != _motor_data->enabled) || overide || !_enable_response)
    {
        CAN_message_t msg;

        // Determine if this motor uses the V3 extended-frame format.
        bool is_v3_protocol = (_motor_data->motor_type == (uint8_t)config_defs::motor::AK60v3) ||
            (_motor_data->motor_type == (uint8_t)config_defs::motor::AK70v3);

        // Initialize message format fields
        msg.len = 8;
        if (is_v3_protocol) {
            msg.flags.extended = 1;
            msg.id = ((uint32_t) 8 << 8) | (uint32_t)_motor_data->id;
        } else {
            msg.flags.extended = 0;
            msg.id = (uint32_t)_motor_data->id;
        }

        msg.buf[0] = 0xFF;
        msg.buf[1] = 0xFF;
        msg.buf[2] = 0xFF;
        msg.buf[3] = 0xFF;
        msg.buf[4] = 0xFF;
        msg.buf[5] = 0xFF;
        msg.buf[6] = 0xFF;

        if (_motor_data->enabled && !_motor_data->controller_fault && !_data->estop)
        {
            msg.buf[7] = 0xFC;
        }
        else
        {
            _enable_response = false;
            msg.buf[7] = 0xFD;
        }

        _send_frame(msg);
        if (_motor_data->can_diagnostics.last_tx_result != 0)
            _motor_data->position_reference.invalidate();
        delayMicroseconds(500);
        read_data();

        if (_motor_data->timeout_count == 0)
        {
            _enable_response = true;
        }
    }

    _prev_motor_enabled = _motor_data->enabled;
    return _enable_response;
};

void _CANMotor::zero()
{
    const bool v3 = _motor_data->motor_type == uint8_t(config_defs::motor::AK60v3) ||
                    _motor_data->motor_type == uint8_t(config_defs::motor::AK70v3);
    _send_frame(motor_command::zero_frame<CAN_message_t>(uint8_t(_motor_data->id), v3));
    // CAN 接受发送请求后，下一帧重新建立参考段，避免跨原点计算位移。
    if (_motor_data->can_diagnostics.last_tx_result != 0)
        _motor_data->position_reference.invalidate();

    read_data();
};

float _CANMotor::get_Kt()
{
    return _Kt;
};

void _CANMotor::set_error()
{
    _motor_data->controller_fault = true;
    _data->trip_coupled_output();
};

void _CANMotor::set_Kt(float Kt)
{
    _Kt = Kt;
};

void _CANMotor::_handle_read_failure()
{
    // Commented out for AK60v3 integration. 
    //logger::println("CAN Motor - Handle Read Failure", LogLevel::Error);
    //_motor_data->timeout_count++;
};

float _CANMotor::_float_to_uint(float x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    unsigned int pgg = 0;
    if (bits == 12) {
      pgg = (unsigned int) ((x-offset)*4095.0/span); 
    }
    if (bits == 16) {
      pgg = (unsigned int) ((x-offset)*65535.0/span);
    }
    return pgg;
};

float _CANMotor::_uint_to_float(unsigned int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    float pgg = 0;
    if (bits == 12) {
      pgg = ((float)x_int)*span/4095.0 + offset;
    }
    if (bits == 16) {
      pgg = ((float)x_int)*span/65535.0 + offset;
    }
    return pgg;
};

//**************************************
/*
 * Constructor for the motor
 * Takes the joint id and a pointer to the exo_data
 * Only stores the id, exo_data pointer, and if it is left (for easy access)
 */
AK60::AK60(config_defs::joint_id id, ExoData* exo_data, int enable_pin): //Constructor: type is the motor type
_CANMotor(id, exo_data, enable_pin)
{
    _I_MAX = 22.0f;
    _V_MAX = 41.87f;
    
    float kt = 0.068 * 6;
    set_Kt(kt);
    exo_data->get_joint_with(static_cast<uint8_t>(id))->motor.kt = kt;

    #ifdef MOTOR_DEBUG
        logger::println("AK60::AK60 : Leaving Constructor");
    #endif
};

/*
 * Constructor for the motor
 * Takes the joint id and a pointer to the exo_data
 * Only stores the id, exo_data pointer, and if it is left (for easy access)
 */
AK60v1_1::AK60v1_1(config_defs::joint_id id, ExoData* exo_data, int enable_pin): //Constructor: type is the motor type
_CANMotor(id, exo_data, enable_pin)
{
    _I_MAX = 13.5f;
    _V_MAX = 23.04f;

    float kt = 0.1725 * 6; //We set KT to 0.1725 * 6 whcih differs from the manufacturer's stated KT, that's because they are wrong (This has been validated mulitple ways). We only have validated for this version as we use open loop at the hip with these, other motors are used with closed loop and thus are corrected in real-time. We recommend validating these KTs if using for open loop. 
    set_Kt(kt);
    exo_data->get_joint_with(static_cast<uint8_t>(id))->motor.kt = kt;

    #ifdef MOTOR_DEBUG
        logger::println("AK60v1_1::AK60v1_1 : Leaving Constructor");
    #endif
};

/*
 * Constructor for the motor
 * Takes the joint id and a pointer to the exo_data
 * Only stores the id, exo_data pointer, and if it is left (for easy access)
 */
AK80::AK80(config_defs::joint_id id, ExoData* exo_data, int enable_pin): //Constructor: type is the motor type
_CANMotor(id, exo_data, enable_pin)
{
    _I_MAX = 24.0f;
    _V_MAX = 25.65f;

    float kt = 0.091 * 9;
    set_Kt(kt);
    exo_data->get_joint_with(static_cast<uint8_t>(id))->motor.kt = kt;

    #ifdef MOTOR_DEBUG
        logger::println("AK80::AK80 : Leaving Constructor");
    #endif
};

/*
 * Constructor for the motor
 * Takes the joint id and a pointer to the exo_data
 * Only stores the id, exo_data pointer, and if it is left (for easy access)
 */
AK70::AK70(config_defs::joint_id id, ExoData* exo_data, int enable_pin): //Constructor: type is the motor type
_CANMotor(id, exo_data, enable_pin)
{
    _I_MAX = 23.2f;
    _V_MAX = 15.5f;
    
    float kt = 0.13 * 10;
    set_Kt(kt);
    exo_data->get_joint_with(static_cast<uint8_t>(id))->motor.kt = kt;

    #ifdef MOTOR_DEBUG
        logger::println("AK70::AK70 : Leaving Constructor");
    #endif
};

/*
 * Constructor for the motor
 * Takes the joint id and a pointer to the exo_data
 * Only stores the id, exo_data pointer, and if it is left (for easy access)
 */
AK60v3::AK60v3(config_defs::joint_id id, ExoData* exo_data, int enable_pin): //Constructor: type is the motor type
_CANMotor(id, exo_data, enable_pin)
{
    _v3_feedback_profile = motor_feedback::profile_for(motor_feedback::V3Model::ak60_6);
    _I_MAX = 10.3f;
    _T_MAX = 12.0f; // Official V3 MIT output torque field range, N.m.
    _V_MAX = 60.0f;

    // Official V3 MIT module output torque constant (includes internal gearing).
    // External joint gearing is handled in Joint.cpp.
    float kt = 0.5994f;
    set_Kt(kt);
    exo_data->get_joint_with(static_cast<uint8_t>(id))->motor.kt = kt;

#ifdef MOTOR_DEBUG
    logger::println("AK60v3::AK60v3 : Leaving Constructor");
#endif
};

/*
 * Constructor for the CubeMars AK70-9 V3.0 motor.
 * The torque constant includes the motor's internal 9:1 gearbox.
 */
AK70v3::AK70v3(config_defs::joint_id id, ExoData* exo_data, int enable_pin): //Constructor: type is the motor type
_CANMotor(id, exo_data, enable_pin)
{
    _v3_feedback_profile = motor_feedback::profile_for(motor_feedback::V3Model::ak70_9);
    _I_MAX = 23.8f;
    _T_MAX = 32.0f; // Official V3 MIT output torque field range, N.m.
    _V_MAX = 30.0f; //320 × 2π / 60 = 33.51 rad/s

    float kt = 1.0621f; // Official V3 MIT module output torque constant, N.m/A.
    set_Kt(kt);
    exo_data->get_joint_with(static_cast<uint8_t>(id))->motor.kt = kt;

#ifdef MOTOR_DEBUG
    logger::println("AK70v3::AK70v3 : Leaving Constructor");
#endif
};

/*
 * Constructor for the motor
 * Takes the joint id and a pointer to the exo_data
 * Only stores the id, exo_data pointer, and if it is left (for easy access)
 */
AK45_36::AK45_36(config_defs::joint_id id, ExoData* exo_data, int enable_pin): //Constructor: type is the motor type
_CANMotor(id, exo_data, enable_pin)
{
    _I_MAX = 6.5f;
    _V_MAX = 5.44f;

    float kt = 0.127f;
    set_Kt(kt);
    exo_data->get_joint_with(static_cast<uint8_t>(id))->motor.kt = kt;

#ifdef MOTOR_DEBUG
    logger::println("AK45_36::AK45_36 : Leaving Constructor");
#endif
};

/*
 * Constructor for the motor
 * Takes the joint id and a pointer to the exo_data
 * Only stores the id, exo_data pointer, and if it is left (for easy access)
 */
AK45_10::AK45_10(config_defs::joint_id id, ExoData* exo_data, int enable_pin): //Constructor: type is the motor type
_CANMotor(id, exo_data, enable_pin)
{
    _I_MAX = 6.5f;
    _V_MAX = 18.85f;

    float kt = 0.127f;
    set_Kt(kt);
    exo_data->get_joint_with(static_cast<uint8_t>(id))->motor.kt = kt;

#ifdef MOTOR_DEBUG
    logger::println("AK45_10::AK45_10 : Leaving Constructor");
#endif
};


/*
 * Constructor for the PWM (Maxon) Motor.  
 * We are using multilevel inheritance, so we have a general motor type, which is inherited by the PWM (e.g. Maxon) or other type (e.g. Maxon) since models within these types will share communication protocols, which is then inherited by the specific motor model, which may have specific torque constants etc.
 */
MaxonMotor::MaxonMotor(config_defs::joint_id id, ExoData* exo_data, int enable_pin) //Constructor: type is the motor type
: _Motor(id, exo_data, enable_pin)
{
    JointData* j_data = exo_data->get_joint_with(static_cast<uint8_t>(id));
	
    #ifdef MOTOR_DEBUG
        logger::println("MaxonMotor::MaxonMotor: Leaving Constructor");
    #endif
};

void MaxonMotor::transaction(float torque)
{
    //Send data
    send_data(torque);

    //Only enable the motor when it is an active trial 
    master_switch();

	if (_motor_data->enabled)
	{
		maxon_manager(true); //Monitors for and corrects motor resetting error if the system is operational.
	}
	else
	{
		maxon_manager(false);   //Reset the motor error detection function, in case user pauses device in middle of error event
	}

	// Serial.print("\nRight leg MaxonMotor::transaction(float torque)  |  torque = ");
	// Serial.print(torque);
};

bool MaxonMotor::enable()
{
    return true;    //This function is currently bypassed for this motor at the moment.
};

bool MaxonMotor::enable(bool overide)
{	
	//Only change the state and send messages if the enabled state (used as a master switch for this motor) has changed.
    if ((_prev_motor_enabled != _motor_data->enabled) || overide)
    {
		if (_motor_data->enabled)   //_motor_data->enabled is controlled by the GUI
		{
            //Enable motor
			digitalWrite(_enable_pin,HIGH);         //Relocate in the future
		}

		_enable_response = true;
	}

	if (!overide)                   //When enable(false), send the disable motor command, set the analogWrite resolution, and send 50% PWM command
    {
		_enable_response = false;
		
        //Disable motor, the message after this shouldn't matter as the power is cut, and the send() doesn't send a message if not enabled.
		digitalWrite(_enable_pin,LOW);
		analogWrite(_ctrl_right_pin,_pwm_neutral_val);
		analogWrite(_ctrl_left_pin,_pwm_neutral_val);
    }
	
	if (!_motor_data->enabled)   //_motor_data->enabled is controlled by the GUI
		{
            //Disable motor
			digitalWrite(_enable_pin,LOW);         //Relocate in the future
		}

	_prev_motor_enabled = _motor_data->enabled;

    return _enable_response;
	
    #ifdef MOTOR_DEBUG
        logger::print(_prev_motor_enabled);
        logger::print("\t");
        logger::print(_motor_data->enabled);
        logger::print("\t");
        logger::print(_motor_data->is_on);
        logger::print("\n");
    #endif
};

void MaxonMotor::send_data(float torque) //Always send motor command regardless of the motor "enable" status
{
    #ifdef MOTOR_DEBUG
        logger::print("Sending data: ");
        logger::print(uint32_t(_motor_data->id));
        logger::print("\n");
    #endif
	
	int direction_modifier = _motor_data->flip_direction ? -1 : 1; 

	_motor_data->t_ff = torque;
    _motor_data->last_command = torque;
	
	uint16_t exo_status = _data->get_status();
    bool active_trial = (exo_status == status_defs::messages::trial_on) ||
        (exo_status == status_defs::messages::fsr_calibration) ||
        (exo_status == status_defs::messages::fsr_refinement);
   
	if (_data->user_paused || !active_trial || _data->estop)        //Ignores the exo error handler for the moment
    {
        analogWrite(_ctrl_left_pin,_pwm_neutral_val);   //Set 50% PWM (0 current)
		analogWrite(_ctrl_right_pin,_pwm_neutral_val);	//Set 50% PWM (0 current)
    }
    else
    {
		//Constrain the motor pwm command
		uint16_t post_fuse_torque = max(_pwm_l_bound,_pwm_neutral_val+(direction_modifier*torque));    //Set the lowest allowed PWM command
		post_fuse_torque = min(_pwm_u_bound,post_fuse_torque);                              //Set the highest allowed PWM command
		analogWrite((_motor_data->is_left? _ctrl_left_pin : _ctrl_right_pin),post_fuse_torque);	//Send the motor command to the motor driver
	}
};

void MaxonMotor::master_switch()
{
   //Only run if the motor is supposed to be enabled
    uint16_t exo_status = _data->get_status();
    bool active_trial = (exo_status == status_defs::messages::trial_on) || 
        (exo_status == status_defs::messages::fsr_calibration) ||
        (exo_status == status_defs::messages::fsr_refinement);

	if (_data->user_paused || !active_trial || _data->estop)
    {
		pinMode(_err_left_pin, INPUT_PULLUP);
		pinMode(_err_right_pin, INPUT_PULLUP);
		pinMode(_current_left_pin,INPUT);
		pinMode(_current_right_pin,INPUT);
		analogWriteResolution(12);
		analogWriteFrequency(_ctrl_left_pin, 5000);
		analogWriteFrequency(_ctrl_right_pin, 5000);
		
		//_motor_data->enabled = false;
        enable(false);
    }
	else
    {
		//_motor_data->enabled = true;
        enable(true);
	}
};

//Our implementation of the Maxon motor including the ec motor and the Escon 50_8 Motor Controller would occasionally cause 50_8 to enter error mode, with "Over current" being one of the errors.
//To address this issue, we have developed a solution contained in maxon_manager() below. 
void MaxonMotor::maxon_manager(bool manager_active)
{
    //Initialize variables when switch is set to false, run the error detection and rest code when switch is set to true. 
    if (!manager_active)
    {
		//Reset Maxon motor reset utilities
        do_scan4maxon_err_left = true;       
        maxon_counter_active_left = false;
		do_scan4maxon_err_right = true;       
        maxon_counter_active_right = false;
    }
    else
    {
		unsigned long maxon_reset_current_t = millis();
        
		//Scan for left motor error
		if ((do_scan4maxon_err_left) && (!digitalRead(_err_left_pin)))
		{
			do_scan4maxon_err_left = false;          
			maxon_counter_active_left = true;
			zen_millis_left = maxon_reset_current_t;
		}

		//Left motor reset
		if (maxon_counter_active_left) 
		{
			//Two iterations after maxon_counter_actie = true, de-enable motor
			if (maxon_reset_current_t - zen_millis_left >= 2)
			{
				enable(false);
			}

			//Ten iterations after maxon_counter_actie = true, re-enable motor
			if (maxon_reset_current_t - zen_millis_left >= 10)
			{
				enable(true);
			}
			
			//Thirty iterations after maxon_counter_actie = true, start scanning for error again
			if (maxon_reset_current_t - zen_millis_left >= 30)
			{
				do_scan4maxon_err_left = true;
				maxon_counter_active_left = false;                                   
				_motor_data->maxon_plotting_scalar = -1 * _motor_data->maxon_plotting_scalar;
			}
		}

		//Scan for right motor error
		if ((do_scan4maxon_err_right) && (!digitalRead(_err_right_pin)))
		{
			do_scan4maxon_err_right = false;          
			maxon_counter_active_right = true;
			zen_millis_right = maxon_reset_current_t;
		}
		
		//Right motor reset
		if (maxon_counter_active_right) 
		{
			//Two iterations after maxon_counter_actie = true, de-enable motor
			if (maxon_reset_current_t - zen_millis_right >= 2)
			{
				enable(false);
			}

			//Ten iterations after maxon_counter_actie = true, re-enable motor
			if (maxon_reset_current_t - zen_millis_right >= 10)
			{
				enable(true);
			}
			
			//Thirty iterations after maxon_counter_actie = true, start scanning for error again
			if (maxon_reset_current_t - zen_millis_right >= 30)
			{
				do_scan4maxon_err_right = true;
				maxon_counter_active_right = false;                                   
				_motor_data->maxon_plotting_scalar = -1 * _motor_data->maxon_plotting_scalar;
			}
		}
    }
};


#endif
