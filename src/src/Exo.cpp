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
#include "ControlLoopTiming.h"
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
    // Completion/timeout servicing must continue before Start and after Stop.
    // No waiting for the peripheral; control proceeds while I2C is in flight.
    #if REAL_TIME_I2C
    real_time_i2c::service();
    #endif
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
        #if RUNTIME_DIAGNOSTICS
        static ControlLoopTiming loop_timing;
        loop_timing.start(micros(), data->get_status());
        #endif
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
		
        ++data->control_pass; // 本轮左右关节共用同一个轮次号。
        if (data->left_side.hip.encoder_mode() != encoder_research::Mode::off ||
            data->right_side.hip.encoder_mode() != encoder_research::Mode::off ||
            data->encoder_research.left_selected || data->encoder_research.right_selected)
            _update_encoder_research();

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
        if (uint32_t(now_ms - last_print_ms) >= RUNTIME_DIAGNOSTICS_INTERVAL_MS)//5s
        {
            last_print_ms = now_ms;
            const auto stats = real_time_i2c::stats();
            /*
             * [T] 控制与实时 I2C 累计诊断：
             * ms=开机后毫秒；run=已执行的控制周期数；st=外骨骼状态码（7=电机启动阶段）；
             * tx/fail/pack=I2C 成功发送/发送失败/打包失败次数；
             * us/max=最近一次/最大一次 I2C 提交到完成耗时(μs)，不是 CPU 占用；
             * err=最近一次 I2C 错误码。
             * [I2C] wr=最近写入字节数；streak=连续失败次数；
             * rec=恢复次数；skip=因重试限制跳过次数。
             * [I2CA] async/busy=异步模式/传输进行中；
             * drop=因忙跳过提交次数；timeout=超时次数；
             * avg=已完成传输平均耗时(μs，成功和失败均计入)；
             * submit_max/service_max=提交/服务操作的最长前台耗时(μs)。
             */
            runtime_diagnostics::print("[T] ms=%lu run=%lu st=%u tx=%lu fail=%lu pack=%lu us=%lu max=%lu err=%u\n",
                (unsigned long)now_ms, (unsigned long)cycles, data->get_status(),
                (unsigned long)stats.tx_ok, (unsigned long)stats.tx_failed, (unsigned long)stats.pack_failed,
                (unsigned long)stats.last_tx_us, (unsigned long)stats.max_tx_us, stats.last_tx_error);
            runtime_diagnostics::print("[I2C] wr=%u streak=%lu rec=%lu skip=%lu\n",
                stats.last_written, (unsigned long)stats.consecutive_failures,
                (unsigned long)stats.recoveries, (unsigned long)stats.retry_skipped);
            const uint32_t completed = stats.tx_ok + stats.tx_failed;
            runtime_diagnostics::print("[I2CA] async=%u busy=%u drop=%lu timeout=%lu avg=%lu submit_max=%lu service_max=%lu\n",
                unsigned(stats.async), unsigned(stats.busy), (unsigned long)stats.busy_skipped,
                (unsigned long)stats.timeouts, (unsigned long)(completed ? stats.total_tx_us / completed : 0),
                (unsigned long)stats.submit_max_us, (unsigned long)stats.service_max_us);
            /*
             * [LOOP] 当前状态窗口的控制循环时序：
             * st=状态码；n=周期样本数；dt_avg/dt_max=相邻循环起点间平均/最大间隔(μs)；
             * over2/over25=间隔超过 2/2.5 ms 的次数；
             * work_avg/work_max=循环主体平均/最大耗时(μs，含诊断输出)。
             * [CAN] 接收轮询累计计数：rx=收到帧；dispatch=分派给接收者；
             * bad=无效帧；unknown=无匹配接收者；overrun=接收溢出；
             * budget=轮询预算耗尽次数；last/unk=最近接收/未匹配 CAN ID。
             */
            runtime_diagnostics::print("[LOOP] st=%u n=%lu dt_avg=%lu dt_max=%lu over2=%lu over25=%lu work_avg=%lu work_max=%lu\n",
                loop_timing.status(), (unsigned long)loop_timing.n,
                (unsigned long)(loop_timing.n ? loop_timing.dt_sum / loop_timing.n : 0),
                (unsigned long)loop_timing.dt_max, (unsigned long)loop_timing.over_2ms,
                (unsigned long)loop_timing.over_25ms,
                (unsigned long)(loop_timing.work_n ? loop_timing.work_sum / loop_timing.work_n : 0),
                (unsigned long)loop_timing.work_max);
            loop_timing.clear_window();
            const auto can_stats = CAN::getInstance()->stats();
            runtime_diagnostics::print("[CAN] rx=%lu dispatch=%lu bad=%lu unknown=%lu overrun=%lu budget=%lu last=0x%lX unk=0x%lX\n",
                (unsigned long)can_stats.received, (unsigned long)can_stats.dispatched,
                (unsigned long)can_stats.invalid, (unsigned long)can_stats.unmatched,
                (unsigned long)can_stats.overrun, (unsigned long)can_stats.budget_hits,
                (unsigned long)can_stats.last_rx_id, (unsigned long)can_stats.last_unmatched_id);
            /*
             * [MC{id}] 电机命令发送累计计数：used=关节配置使用；en=软件使能；
             * on=软件电源状态；tx=发送尝试；mb=进入 CAN mailbox；q=排队；
             * fail=未被 CAN 发送接口接受；invalid=无效命令打包次数；
             * id=最近发送 CAN ID；cmd=最近打包的方向修正后模块输出力矩命令(N·m)。
             * mb/q/cmd 均不是电机收到命令或实际输出力矩的证明。
             * [MR{id}] 电机反馈累计计数：seen=见到的帧；ok=接受的反馈；
             * reject=拒绝的反馈；paused=软件禁用期间收到的反馈；
             * state=反馈状态(0 从未收到、1 新鲜、2 过期)；
             * id/fn=最近反馈 CAN ID/功能码。
             */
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
        if (uint32_t(now_ms - last_motor_log_ms) >= MOTOR_KINEMATICS_INTERVAL_MS)//50ms 20hz
        {
            last_motor_log_ms = now_ms; // No catch-up burst after a delayed pass.
            if (Serial)
            {
                // CAN::poll supplies this receipt/dispatch time; it is not the
                // motor's internal sampling clock or a CAN hardware timestamp.
                const uint32_t log_us = micros();
                /*
                 * [M{id}] 电机反馈快照，{id} 是关节/电机编号；
                 * 当前双髋配置中 33=右髋、65=左髋：
                 * seq=已接受反馈序号；rx_us=本机 CAN 轮询接收时间；log_us=本行打印时间；
                 * age=反馈距打印时间(ms，-1 表示未收到)；valid=反馈新鲜且 P/V/I 有限；
                 * en=软件使能；st=外骨骼状态码（7=电机启动阶段）；
                 * P=模块输出轴位置(rad)；V=模块输出轴速度(rad/s)；I=反馈电流(A)；
                 * est=平滑电流力矩估计乘外部传动比(N·m)，不是独立力矩传感器读数；
                 * ep=本地位置段编号；pv=相对位置有效；Pr=该段相对位移(rad)。
                 * en/valid 不能单独证明电机已撤力或正在输出。
                 */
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
                _log_encoder_research(log_us);
            }
        }
        #endif
        #endif
        #if RUNTIME_DIAGNOSTICS
        loop_timing.finish(micros());
        #endif
        delta_t = 0;
        return true;
    }

    return false;
};

void Exo::_update_encoder_research()
{
    const uint32_t started_us = micros();
    CAN::getInstance()->poll();
    const uint32_t now_us = micros();
    const auto& left = data->left_side.hip;
    const auto& right = data->right_side.hip;
    const auto l = ExoData::encoder_input(left, now_us), r = ExoData::encoder_input(right, now_us);
    //当为普通控制器是对应 Mode::off，为 false
    const auto lm = left.encoder_mode(), rm = right.encoder_mode();
    using encoder_research::Mode;
    if (lm == Mode::assist || rm == Mode::assist)
    {
        // 实输出由髋控制器计算；这里继续记录 G/GC，切换策略时清掉旧的影子结果。
        data->encoder_engine.update_phases(l, r, lm != Mode::off, rm != Mode::off,
                                          data->bilateral_trial_allowed(), now_us, data->encoder_research);// update_phases() 更新相位
        data->encoder_engine.clear_shadow(data->encoder_research);// 清掉旧的影子 DOFC 结果
    }
    else
    {
        const uint16_t status = data->get_status();
        const bool trial_active = status == status_defs::messages::trial_on ||
            status == status_defs::messages::fsr_calibration || status == status_defs::messages::fsr_refinement;
        const bool theory_allowed = trial_active && left.motor.enabled && right.motor.enabled &&
            !data->user_paused && !data->estop && data->error_code == 0;
        data->encoder_engine.update(l, r, lm == Mode::shadow, rm == Mode::shadow,
                                    left.controller.encoder_parameters(), right.controller.encoder_parameters(),
                                    theory_allowed, now_us, data->encoder_research);//Engine::update()更新相位，并继续计算影子 DOFC
    }
    data->encoder_research.runtime_us = uint32_t(micros() - started_us);
}

void Exo::_log_encoder_research(uint32_t now_us)
{
    #if RUNTIME_DIAGNOSTICS && MOTOR_KINEMATICS_LOG
    const auto& research = data->encoder_research;
    const encoder_gait::Output* points[] = {&research.left, &research.right};
    const encoder_gait::AnglePhase::Result* gc[] = {&research.left_gc, &research.right_gc};
    const encoder_gait::AnglePhase::Result* symmetric[] = {&research.left_symmetric, &research.right_symmetric};
    const bool selected[] = {research.left_selected, research.right_selected};//当为普通控制器时left_selected、right_selected为 false
    const uint8_t ids[] = {uint8_t(data->left_side.hip.motor.id), uint8_t(data->right_side.hip.motor.id)};
    const uint32_t runtime_us = research.runtime_us;

    for (uint8_t i = 0; i < 2; ++i)
    {
        if (!selected[i])
            continue;//普通控制器不打印G、GC

        const auto& p = *points[i];
        const auto& phase = *gc[i];
        const auto& baseline = *symmetric[i];
        const bool fresh =
            uint32_t(now_us - p.received_us) <= motor_feedback::max_age_us;

        /*
         * [G{id}] 编码器步态运动学估计，{id} 是关节/电机编号；
         * 当前双髋配置中 33=右髋、65=左髋：
         * v=日志格式版本；seq=反馈序号；rx_us=反馈接收时间(μs)；
         * ep=本地位置段编号；st=估计状态(0 无效、1 静止、2 建立中、3 周期运动)；
         * ok=相位有效且反馈新鲜，不表示允许电机输出；
         * ph=运动学相位(rad，零点靠近正角度峰值，不代表脚跟着地)；
         * hz=估计频率(Hz)；cf=启发式质量分数，不是概率；
         * q=滤波后位置(rad)；amp/ctr=位置包络振幅/中心(rad)；
         * out=预留字段，当前固定为 0；us=编码器研究更新耗时(μs)。
         * [GC{id}] v=3，主列为角度主导 GC。log_us=打印时刻；seq/ep 与 G 共用反馈。
         * mem=失效后保留周期；ok=相位有效且反馈新鲜；ph=相位(rad)；cy=本段确认圈数。
         * r=下降时间占比；T=历史周期(s)；Tu=本拍采用的周期(s)；why=失锁原因 AnglePhase::Loss。
         * sym/scy 为对称基线，old/ocy 为旧 GC。两个对照的相位为 -1 表示无效。
         */
        runtime_diagnostics::print(
            "[G%u] v=2 seq=%lu rx_us=%lu ep=%lu st=%u ok=%u "
            "ph=%.4f hz=%.3f cf=%.3f q=%.5f amp=%.4f ctr=%.4f "
            "out=0 us=%lu vf=%.4f\n",
            ids[i],
            (unsigned long)p.sequence,
            (unsigned long)p.received_us,
            (unsigned long)p.epoch,
            unsigned(p.state),
            unsigned(p.valid && fresh),
            p.phase_rad,
            p.frequency_hz,
            p.confidence,
            p.filtered_position,
            p.amplitude,
            p.center,
            (unsigned long)runtime_us, p.filtered_velocity);

        runtime_diagnostics::print(
            "[GC%u] log_us=%lu seq=%lu ep=%lu mem=%u ok=%u "
            "ph=%.4f cy=%lu v=3 r=%.4f T=%.4f Tu=%.4f why=%u "
            "sym=%.4f scy=%lu old=%.4f ocy=%lu\n",
            ids[i],
            (unsigned long)now_us,
            (unsigned long)p.sequence,
            (unsigned long)p.epoch,
            unsigned(phase.memory),
            unsigned(phase.valid && fresh),
            phase.phase_rad,
            (unsigned long)phase.cycles,
            phase.fall_fraction, phase.period_s, phase.used_period_s, unsigned(phase.loss),
            baseline.valid && fresh ? baseline.phase_rad : -1.0f,
            (unsigned long)baseline.cycles,
            p.control_valid && fresh ? p.control_phase_rad : -1.0f,
            (unsigned long)p.cycles);
    }

    const auto& powered = data->powered_dofc;
    const bool ran = powered.current_pass(data->control_pass);//true 表示本轮已经有双侧 DOFC 结果
    if (ran || research.left_selected || research.right_selected)//普通控制器不会打印GD
    {
        const auto& gd = ran ? powered.output() : research.dofc;//实输出 DOFC 已经更新时，记录 powered.output()；否则使用影子研究结果 research.dofc
        /*
        [GD] 左右配对的 DOFC 记录：
        v=日志格式版本；log_us=当前日志时间；rx_us=DOFC 配对反馈时间；
        cfg=左右参数是否均合法且一致；active=运动门控仍有效（含静止淡出）；
        warm=延迟历史是否已填充；ok=理论输出是否有效；
        L/R=算法候选(N.m)。out=1 表示双侧实输出策略，lock=1 表示故障锁存。cmdL/R=本轮控制器命令。
        mem=运动证据保留标志；gate=运动门控系数(0～1)。
        */
        runtime_diagnostics::print("[GD] v=2 log_us=%lu rx_us=%lu cfg=%u active=%u warm=%u ok=%u L=%.4f R=%.4f out=%u mem=%u gate=%.3f lock=%u link=%u cmdL=%.4f cmdR=%.4f\n",
            (unsigned long)now_us, (unsigned long)gd.received_us,
            unsigned(ran ? powered.configured() : research.pair_parameters_valid), unsigned(gd.active),
            unsigned(gd.warmed_up), unsigned(gd.valid), gd.left_torque, gd.right_torque,
            unsigned(ran && powered.paired()), unsigned(gd.retaining), gd.gate,
            unsigned(ran && powered.locked()), unsigned(data->control_link.fresh(millis())),
            data->left_side.hip.controller.setpoint, data->right_side.hip.controller.setpoint);
    }

    #else
    (void)now_us;
    #endif
}


#endif
