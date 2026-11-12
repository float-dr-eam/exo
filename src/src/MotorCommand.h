#ifndef MOTOR_COMMAND_H
#define MOTOR_COMMAND_H

#include <stdint.h>
#include <math.h>

// MIT commands use different feedforward units in the two supported protocols:
// V3 extended frames carry module output torque (N.m); legacy frames carry A.
namespace motor_command
{
    inline bool output_allowed(bool enabled, bool active_trial, bool paused, bool estop, bool fault)
    {
        return enabled && active_trial && !paused && !estop && !fault;
    }

    class OutputGate
    {
    public:
        bool should_send(bool allowed) const { return allowed || _command_was_active; }
        void submitted(bool allowed, int result)
        {
            // Keep retrying the final zero frame if the CAN driver rejected it.
            // Accepted/queued is not a physical acknowledgement from the motor.
            if (result == 1 || result == -1) _command_was_active = allowed;
        }
    private:
        bool _command_was_active = false;
    };

    struct Limits
    {
        float position;
        float velocity;
        float kp;
        float kd;
        float feedforward;
    };

    struct Command
    {
        float position;
        float velocity;
        float kp;
        float kd;
        float torque;
    };

    // Shadow research must suppress every MIT channel, even with residual or
    // invalid caller setpoints. Software zero is not hardware power removal.
    inline Command command_for_output(const Command& requested, bool allowed, bool shadow)
    {
        return allowed && !shadow ? requested : Command{};
    }

    struct Packed
    {
        uint8_t bytes[8] = {};
        float feedforward = 0.0f; // Wire units: N.m for V3, A for legacy.
        float output_torque = 0.0f; // After direction and saturation, N.m.
    };

    inline float clamp(float value, float lower, float upper)
    {
        return value < lower ? lower : value > upper ? upper : value;
    }

    inline uint32_t quantize(float value, float lower, float upper, uint8_t bits)
    {
        // Keep legacy quantization's double intermediate and truncation.
        return uint32_t((value - lower) * double((uint32_t(1) << bits) - 1) / (upper - lower));
    }

    inline bool pack(const Command& command, const Limits& limits, bool v3,
                     bool flip, float output_kt, Packed& packed)
    {
        if (!isfinite(command.position) || !isfinite(command.velocity) ||
            !isfinite(command.kp) || !isfinite(command.kd) || !isfinite(command.torque) ||
            !isfinite(output_kt) || output_kt <= 0.0f ||
            !isfinite(limits.position) || limits.position <= 0.0f ||
            !isfinite(limits.velocity) || limits.velocity <= 0.0f ||
            !isfinite(limits.kp) || limits.kp <= 0.0f ||
            !isfinite(limits.kd) || limits.kd <= 0.0f ||
            !isfinite(limits.feedforward) || limits.feedforward <= 0.0f)
            return false;

        const float direction = flip ? -1.0f : 1.0f;
        const float p = clamp(direction * command.position, -limits.position, limits.position);
        const float v = clamp(direction * command.velocity, -limits.velocity, limits.velocity);
        const float kp = clamp(command.kp, 0.0f, limits.kp);
        const float kd = clamp(command.kd, 0.0f, limits.kd);
        const float requested = direction * (v3 ? command.torque : command.torque / output_kt);//v3是扭矩，legacy是电流
        packed.feedforward = clamp(requested, -limits.feedforward, limits.feedforward);
        packed.output_torque = v3 ? packed.feedforward : packed.feedforward * output_kt;

        const uint32_t p_int = quantize(p, -limits.position, limits.position, 16);
        const uint32_t v_int = quantize(v, -limits.velocity, limits.velocity, 12);
        const uint32_t kp_int = quantize(kp, 0.0f, limits.kp, 12);
        const uint32_t kd_int = quantize(kd, 0.0f, limits.kd, 12);
        const uint32_t ff_int = quantize(packed.feedforward, -limits.feedforward, limits.feedforward, 12);
        if (v3) {
            packed.bytes[0] = kp_int >> 4;
            packed.bytes[1] = ((kp_int & 0xF) << 4) | (kd_int >> 8);
            packed.bytes[2] = kd_int & 0xFF;
            packed.bytes[3] = p_int >> 8;
            packed.bytes[4] = p_int & 0xFF;
            packed.bytes[5] = v_int >> 4;
            packed.bytes[6] = ((v_int & 0xF) << 4) | (ff_int >> 8);
            packed.bytes[7] = ff_int & 0xFF;
        } else {
            packed.bytes[0] = p_int >> 8;
            packed.bytes[1] = p_int & 0xFF;
            packed.bytes[2] = v_int >> 4;
            packed.bytes[3] = ((v_int & 0xF) << 4) | (kp_int >> 8);
            packed.bytes[4] = kp_int & 0xFF;
            packed.bytes[5] = kd_int >> 4;
            packed.bytes[6] = ((kd_int & 0xF) << 4) | (ff_int >> 8);
            packed.bytes[7] = ff_int & 0xFF;
        }
        return true;
    }
}
#endif
