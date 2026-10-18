/**
 * @file error_codes.h
 * @author your name (you@domain.com)
 * @brief Error codes for the exoskeleton. These are used to index the error map.
 * 
 */

#ifndef ERROR_CODES_H
#define ERROR_CODES_H

enum ErrorCodes : int
{
    NO_ERROR = 0, //This must be the first element
    TEST_ERROR,
    POOR_STATE_VARIANCE_ERROR,
    POOR_TRANSMISSION_EFFICIENCY_ERROR,
    TORQUE_OUT_OF_BOUNDS_ERROR,
    TORQUE_VARIANCE_ERROR,
    FORCE_VARIANCE_ERROR,
    TRACKING_ERROR,
    MOTOR_TIMEOUT_ERROR,

    ERROR_CODE_LENGTH, //End of the errors polled through error_map.

    // Driver-reported faults are event-based, not entries in error_map.
    // Keep existing OpenExo error IDs unchanged and separate from raw CAN codes.
    MOTOR_DRIVER_OVER_TEMPERATURE_ERROR = 0x101,
    MOTOR_DRIVER_OVER_CURRENT_ERROR,
    MOTOR_DRIVER_OVER_VOLTAGE_ERROR,
    MOTOR_DRIVER_UNDER_VOLTAGE_ERROR,
    MOTOR_DRIVER_ENCODER_ERROR,
    MOTOR_DRIVER_MOSFET_OVER_TEMPERATURE_ERROR,
    MOTOR_DRIVER_STALL_ERROR,
    MOTOR_DRIVER_UNKNOWN_ERROR = 0x10F //Must fit UART's int16 fixed point (scale 100).
};

#endif //ERROR_CODES_H
