#ifndef ENCODER_RESEARCH_H
#define ENCODER_RESEARCH_H

#include "EncoderGaitEstimator.h"
#include "EncoderAnglePhase.h"
#include "EncoderDofc.h"

namespace encoder_research
{
    struct Data {
        encoder_gait::Output left, right; // 保留 G 和旧 GC，供同一拍对照。
        encoder_gait::AnglePhase::Result left_gc, right_gc;
        encoder_gait::AnglePhase::Result left_symmetric, right_symmetric;
        encoder_dofc::Output dofc;
        bool left_selected = false, right_selected = false;
        bool pair_parameters_valid = false;
        uint32_t runtime_us = 0;
    };

    inline encoder_dofc::Sample dofc_sample(const encoder_gait::Input& input)
    {
        encoder_dofc::Sample s;
        s.position = input.position;
        s.velocity = input.velocity;
        s.received_us = input.received_us;
        s.sequence = input.sequence;
        s.epoch = input.epoch;
        s.valid = input.valid;
        return s;
    }

    class Engine
    {
    public:
        //更新相位和dofc
        void update(const encoder_gait::Input& left, const encoder_gait::Input& right,
                    bool left_selected, bool right_selected, const Parameters& lp, const Parameters& rp,
                    bool allowed, uint32_t now_us, Data& result)
        {
            update_phases(left, right, left_selected, right_selected, allowed, now_us, result);
            result.dofc = _shadow.update(dofc_sample(left), dofc_sample(right), lp, rp,
                                         left_selected && right_selected, allowed, now_us);
            result.pair_parameters_valid = _shadow.configured();
        }
        // Exo 在左右髋发命令前提供同一轮双髋快照。这里的相位只送到串口，DOFC 不读取。
        void update_phases(encoder_gait::Input left, encoder_gait::Input right, bool left_selected,
                           bool right_selected, bool allowed, uint32_t now_us, Data& result)
        {
            result.left_selected = left_selected;
            result.right_selected = right_selected;
            left.valid = left.valid && result.left_selected;
            right.valid = right.valid && result.right_selected;
            // 先更新双侧反馈，再交换“最近是否动过”。两侧都只用自己的角度找峰和计数。
            _left_hip.update(left, now_us, allowed);
            _right_hip.update(right, now_us, allowed);
            result.left_gc = _left_gc.update(_left_hip, _right_hip.moving());
            result.right_gc = _right_gc.update(_right_hip, _left_hip.moving());

            // 对称基线固定 r=0.5，不用谷底调速。旧 G/GC 仍按原来的相平面算法独立运行。
            result.left_symmetric = _left_symmetric.update(_left_hip, _right_hip.moving());
            result.right_symmetric = _right_symmetric.update(_right_hip, _left_hip.moving());

            _left.update(left, now_us, allowed);
            _right.update(right, now_us, allowed);
            result.left = _left.output();
            result.right = _right.output();
        }

        void clear_shadow(Data& result)
        {
            if (!_shadow.configured()) return;
            _shadow.reset();
            result.pair_parameters_valid = false;
            result.dofc = {};
        }

    private:
        encoder_gait::AngleObservation _left_hip, _right_hip;
        encoder_gait::AnglePhase _left_gc, _right_gc;
        // 非对称和对称的相位估计器
        encoder_gait::AnglePhase _left_symmetric{encoder_gait::AnglePhase::Model::symmetric};
        encoder_gait::AnglePhase _right_symmetric{encoder_gait::AnglePhase::Model::symmetric};
        encoder_gait::EncoderGaitEstimator _left, _right;
        encoder_dofc::PairedBaseline _shadow;//影子dofc算法入口
    };
}
#endif
