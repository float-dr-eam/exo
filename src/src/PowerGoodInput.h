#ifndef POWER_GOOD_INPUT_H
#define POWER_GOOD_INPUT_H

#include <stdint.h>

namespace power_good
{
    enum class Status : uint8_t
    {
        low = 0,
        good = 1,
        unknown = 2
    };

    class DebouncedInput
    {
    public:
        void sample(bool high)
        {
            if (!_candidate_valid || high != _candidate)
            {
                _candidate = high;
                _candidate_valid = true;
                _candidate_samples = 1;
            }
            else if (_candidate_samples < k_required_samples)
            {
                ++_candidate_samples;
            }

            if (_candidate_samples >= k_required_samples)
            {
                _status = high ? Status::good : Status::low;
            }
        }

        Status status() const
        {
            return _status;
        }

    private:
        static const uint8_t k_required_samples = 3;
        bool _candidate = false;
        bool _candidate_valid = false;
        uint8_t _candidate_samples = 0;
        Status _status = Status::unknown;
    };
}

#endif
