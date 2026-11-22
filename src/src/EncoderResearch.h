#ifndef ENCODER_RESEARCH_H
#define ENCODER_RESEARCH_H

#include "EncoderGaitEstimator.h"
#include "EncoderDofc.h"

namespace encoder_research
{
    // 左右侧共用一组研究参数时，Engine 才允许计算 DOFC 理论输出。
    struct Parameters {
        float dofc_gain = 0.0f;
        float delay_ms = 100.0f;
        float filter_ms = 50.0f;

        bool valid() const {
            return isfinite(dofc_gain) && dofc_gain >= 0.0f && dofc_gain <= 10.0f &&
                isfinite(delay_ms) && delay_ms >= 0.0f && delay_ms <= encoder_dofc::max_delay_us / 1000.0f &&
                isfinite(filter_ms) && filter_ms >= 0.0f && filter_ms <= 500.0f;
        }
        bool operator==(const Parameters& other) const {
            return dofc_gain == other.dofc_gain && delay_ms == other.delay_ms &&
                filter_ms == other.filter_ms;
        }
    };

    // 与旧的 FSR percent_gait 和实际 desired_torque 分开保存。
    // 这是 MCU 内部研究状态，不是新的 BLE 数据包格式。
    struct Data {
        encoder_gait::Output left, right;   // 左右侧相位估计输出
        encoder_dofc::Output dofc;          // DOFC 理论输出
        bool left_selected = false, right_selected = false; // 左右侧是否已启用
        bool pair_parameters_valid = false; // 左右侧参数是否成对且一致
        uint32_t runtime_us = 0;            // 引擎累计运行时间，单位微秒
    };

    class Engine
    {
    public:
        // 这是研究功能的总入口：
        // 1) 更新左右关节相位估计；
        // 2) 检查左右参数是否成对且一致；
        // 3) 条件满足时，调用 DOFC 计算理论输出。
        void update(const encoder_gait::Input& left, const encoder_gait::Input& right,
                    bool left_selected, bool right_selected, const Parameters& left_parameters,
                    const Parameters& right_parameters, bool theory_allowed,
                    uint32_t now_us, Data& result)
        {
            // 选择状态或参数改变后，旧的相位/延迟历史不再可直接沿用。
            if (left_selected != _left_selected || !(left_parameters == _left_parameters))
                _left.reset();
            if (right_selected != _right_selected || !(right_parameters == _right_parameters))
                _right.reset();
            const bool changed = left_selected != _left_selected || right_selected != _right_selected ||
                !(left_parameters == _left_parameters) || !(right_parameters == _right_parameters);
            _left_selected = left_selected;
            _right_selected = right_selected;
            _left_parameters = left_parameters;
            _right_parameters = right_parameters;

            // 未选择的关节即使有数据，也不能参与本次研究计算。
            encoder_gait::Input left_input = left, right_input = right;
            left_input.valid = left_input.valid && left_selected;
            right_input.valid = right_input.valid && right_selected;
            // 更新左右关节相位估计器
            _left.update(left_input, now_us, theory_allowed);
            _right.update(right_input, now_us, theory_allowed);
            result.left = _left.output();
            result.right = _right.output();
            result.left_selected = left_selected;
            result.right_selected = right_selected;
            
            
            // DOFC 要求左右侧使用完全相同的研究参数，避免两侧模型不对称。
            result.pair_parameters_valid = left_selected && right_selected &&
                left_parameters.valid() && right_parameters.valid() &&
                left_parameters == right_parameters;

            if (changed) {
                // Parameters 使用毫秒，DOFC Config 使用微秒/秒，此处完成单位转换。
                encoder_dofc::Config config;
                if (left_parameters.valid()) {
                    config.gain = left_parameters.dofc_gain;
                    config.delay_us = uint32_t(left_parameters.delay_ms * 1000.0f + 0.5f);
                    config.filter_tau_s = left_parameters.filter_ms * 0.001f;
                }
                _dofc.configure(config);
            }
            // theory_allowed 是额外的总开关；任何条件不满足都清空理论输出。
            // 该输出不等于真实执行器指令。
            if (!result.pair_parameters_valid || !theory_allowed) {
                _dofc.reset();
                result.dofc = encoder_dofc::Output{};
                return;
            }
            result.dofc = _dofc.update(dofc_sample(left_input), dofc_sample(right_input), now_us); // 更新 DOFC 理论输出计算器
        }

    private:
        encoder_gait::EncoderGaitEstimator _left, _right;  //相位估计器
        encoder_dofc::Baseline _dofc;                      // DOFC 理论输出计算器
        // left_parameters/right_parameters 是各自上次已应用的参数快照，
        // 用于检测配置变化并触发 reset/configure。
        Parameters _left_parameters, _right_parameters;
        bool _left_selected = false, _right_selected = false;

        static encoder_dofc::Sample dofc_sample(const encoder_gait::Input& input)
        {
            // DOFC 只需要位置、速度和时序元数据；这里做轻量类型转换。
            encoder_dofc::Sample result;
            result.position = input.position;
            result.velocity = input.velocity;
            result.received_us = input.received_us;
            result.sequence = input.sequence;
            result.epoch = input.epoch;
            result.valid = input.valid;
            return result;
        }
    };
}
#endif
