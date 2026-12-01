#ifndef ENCODER_RESEARCH_H
#define ENCODER_RESEARCH_H

#include "EncoderGaitEstimator.h"
#include "EncoderDofc.h"

namespace encoder_research
{
    struct Data {
        encoder_gait::Output left, right;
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
        //仅更新相位
        void update_phases(encoder_gait::Input left, encoder_gait::Input right, bool left_selected,
                           bool right_selected, bool allowed, uint32_t now_us, Data& result)
        {
            result.left_selected = left_selected;
            result.right_selected = right_selected;
            left.valid = left.valid && result.left_selected;
            right.valid = right.valid && result.right_selected;
            _left.update(left, now_us, allowed);//更新左侧相位
            _right.update(right, now_us, allowed);//更新右侧相位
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
        encoder_gait::EncoderGaitEstimator _left, _right;//左右相位估计算法入口
        encoder_dofc::PairedBaseline _shadow;//影子dofc算法入口
    };
}
#endif
