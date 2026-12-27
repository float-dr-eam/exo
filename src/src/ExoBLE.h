/**
 * @file ExoBLE.h
 * @author Chance Cuddeback
 * @brief Class to handle all bluetooth work. This include initialization,
 * advertising, connection, and data transfer. 
 * @date 2022-08-22
 * 
 */


#ifndef EXOBLE_H
#define EXOBLE_H
#if defined(ARDUINO_ARDUINO_NANO33BLE) | defined(ARDUINO_NANO_RP2040_CONNECT)

//#define EXOBLE_DEBUG      //Uncomment if you want to print debug statements to the serial monitor
#define MAX_PARSER_CHARACTERS       8
#define NAME_PREAMBLE               "EXOBLE_"
#define MAC_ADDRESS_TOTAL_LENGTH    17
#define MAC_ADDRESS_NAME_LENGTH     6

#include <Arduino.h>
#include <ArduinoBLE.h>

#include "BleParser.h"
#include "GattDb.h"
#include "BleMessage.h"
#include "BleMessageQueue.h"
#include "BleTransport.h"

class ExoBLE 
{
    public:
        /**
         * @brief Construct a new Exo BLE object
         * 
         * @param data A reference to the ExoData object
         */
        ExoBLE();
        
        /**
         * @brief Sets GATT DB, device name, and begins advertising. 
         * 
         * @return true If the initialization succeeded
         * @return false If the initialization failed
         */
        bool setup();

        /**
         * @brief Starts and stops advertising.
         * 
         * @param onoff True to begin advertising, false to stop. 
         */
        void advertising_onoff(bool onoff);

        /**
         * @brief Checks for changes in the connection status and polls for BLE events
         * 
         * @return true If there is data waiting in the message queue
         * @return false False if there is no data in the message queue
         */
        bool handle_updates();

        /**
         * @brief Send a BLE message using the Nordic UART Service. The data is serialized with the parser object. 
         * 
         * @param msg The message that you would like to send.
         */
        bool send_message(BleMessage &msg);
        bool connected() const { return _connected > 0; }
        void disconnect_stalled();
        bool control_link_ready() const {
            return connected() && _tx_subscribed && _handshake.complete() && !_progress.tripped();
        }
        uint32_t notifications_ok = 0, notifications_failed = 0;
        uint32_t notifications_deferred = 0;
        uint32_t last_notify_us = 0, max_notify_us = 0;
        uint32_t credit_blocked_checks = 0;
        uint8_t acl_pending() const;
        uint8_t acl_capacity() const;

        /**
         * @brief Send an error code to the GUI, uses a seperate service and characteristic
         * 
         * @param error_code 
         */
        void send_error(int error_code, int joint_id);
        // Handle transport-only ACK/retry messages before the binary command parser.
        static bool transport_control(const char* data, int length);

    private:

        //BLE connection state
        int _connected = 0;
        bool _handshake_payload_pending = true;
        bool _tx_subscribed = false;
        bool _handshake_ack_pending = false, _handshake_retry_pending = false;
        bool _handshake_failure_reported = false;
        uint32_t _handshake_ack_crc = 0;
        ble_transport::Handshake _handshake;
        ble_transport::Notifications _notifications;
        ble_transport::TxProgress _progress;
        bool _disconnect_requested = false;
        char _pending_error[32] = {};
        bool _error_pending = false;
        
        //The Gatt database which defines the services and characteristics
        GattDb _gatt_db = GattDb();

        //The parser used to serialize and deserialize the BLE data
        BleParser _ble_parser = BleParser();

        static ExoBLE* _instance;
        static void _on_tx_subscribed(BLEDevice central, BLECharacteristic characteristic);
        void _handle_tx_subscribed(BLECharacteristic characteristic);
        void _begin_handshake();
        void _service_notifications();
        void _reset_link();
        bool _write_chunk(BLECharacteristic& characteristic, const uint8_t* data, size_t length);
};

/**
 * @brief Holds the callbacks for the data reception
 * 
 */
namespace ble_rx
{
    void on_rx_recieved(BLEDevice central, BLECharacteristic characteristic);
}

/**
 * @brief Holds the callbacks for the connection events, only used if using the Adafruit_Bluefruit_SPI_Friend
 * 
 */
namespace connection_callbacks
{
    static bool is_connected = false;
}

#endif // defined(ARDUINO_ARDUINO_NANO33BLE) | defined(ARDUINO_NANO_RP2040_CONNECT)


#endif
