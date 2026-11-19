#ifndef REAL_TIME_I2C_H
#define REAL_TIME_I2C_H
#include "Arduino.h"
#include "RealTimePacket.h"

namespace rt_data 
{
    static int BILATERAL_HIP_ANKLE_RT_LEN = 11;
    static int BILATERAL_ANKLE_RT_LEN = 11;
    static const int BILATERAL_HIP_RT_LEN = 13; // Old 11 channels + right/left torque source.
    static int BILATERAL_ELBOW_RT_LEN = 11;
    static int BILATERAL_HIP_ELBOW_RT_LEN = 11;
    static int BILATERAL_ANKLE_ELBOW_RT_LEN = 11;
    static int BILATERAL_ARM_RT_LEN = 11;
    static const uint8_t len = real_time_packet::max_samples; // Buffer capacity, not received length.
    static float float_values[len] = {0};
    static uint8_t received_len = 11;

    static bool new_rt_msg = false;
};
namespace real_time_i2c
{
    struct Stats
    {
        uint32_t tx_ok = 0, tx_failed = 0, pack_failed = 0;
        uint32_t rx_packets = 0, invalid = 0, overwritten = 0;
        uint32_t last_rx_ms = 0, last_tx_us = 0, max_tx_us = 0;
        uint32_t consecutive_failures = 0, recoveries = 0, retry_skipped = 0;
        uint8_t last_written = 0;
        uint8_t last_tx_error = 0;
        // In async mode tx timing is submission-to-observed-completion, NOT
        // foreground CPU occupancy. Counts include successes and failures.
        uint64_t total_tx_us = 0;
        uint32_t busy_skipped = 0, timeouts = 0;
        uint32_t submit_max_us = 0, service_max_us = 0;
        bool async = false, busy = false;
    };
    Stats stats();
    void msg(float* data, int len);
    bool poll(float* pack_array, uint8_t* sample_count = nullptr);
    void init();
    void service(); // Bounded progress/completion check; call even outside trial.
};

#endif
