#if defined(ARDUINO_ARDUINO_NANO33BLE) | defined(ARDUINO_NANO_RP2040_CONNECT)

#include "ExoBLE.h"
#include "Utilities.h"
#include "Time_Helper.h"
#include "ComsLed.h"
#include "Config.h"
#include "error_codes.h"
#include "Logger.h"
#include "GetBulkChar.h"
#include "RuntimeDiagnostics.h"
#include <utility/HCI.h>
#include <math.h>
#include <limits.h>

#define EXOBLE_DEBUG 0

ExoBLE* ExoBLE::_instance = nullptr;

namespace
{
    char handshake_body[MAX_MESSAGE_SIZE] = {};

    BleParser& receive_parser()
    {
        static BleParser parser;
        return parser;
    }
}

ExoBLE::ExoBLE()
{
    _instance = this;
}

bool ExoBLE::setup()
{
    if (!BLE.begin())
    {
        utils::spin_on_error_with("BLE.begin() failed");
        return false;
    }

    //Setup name and initialize data
    String name = utils::remove_all_chars(BLE.address(), ':');
    name.remove(name.length() - MAC_ADDRESS_NAME_LENGTH);
    name = NAME_PREAMBLE + name;

    //Using exo_info namespace defined in Config.h
    String FirmwareVersion = exo_info::FirmwareVersion; //String to add to firmware char
    String PCBVersion = exo_info::PCBVersion;           //String to add to pcb char
    String DeviceName = exo_info::DeviceName;           //String to add to device char

    //Check if the name is null, if it is use the name above, if not check for preamble
    if (DeviceName == "NULL")
    {
        DeviceName = name;
    }
    else
    {
        //Check if the name has the preamble, if not add it
        if (!DeviceName.startsWith(NAME_PREAMBLE))
        {
            DeviceName = NAME_PREAMBLE + DeviceName;
        }
    }

    //Initialize char arrays
    char name_char[name.length() + 1];
    char firmware_char[FirmwareVersion.length() + 1];
    char pcb_char[PCBVersion.length() + 1];
    char device_char[DeviceName.length() + 1];

    //Add data to array
    name.toCharArray(name_char, name.length() + 1);
    FirmwareVersion.toCharArray(firmware_char, FirmwareVersion.length() + 1);
    PCBVersion.toCharArray(pcb_char, PCBVersion.length() + 1);
    DeviceName.toCharArray(device_char, DeviceName.length() + 1);

    //Create pointer that pointes to array
    const char *k_name_pointer = name_char;
    const char *firmware_pointer = firmware_char;
    const char *pcb_pointer = pcb_char;
    const char *device_pointer = device_char;

    //Set name for device
    BLE.setLocalName(k_name_pointer);
    BLE.setDeviceName(k_name_pointer);

    //Initialize GATT DB
    _gatt_db.FirmwareChar.writeValue(firmware_char);
    _gatt_db.PCBChar.writeValue(pcb_char);
    _gatt_db.DeviceChar.writeValue(device_char);
    send_error(0, 0);

    //Configure services and advertising data
    BLE.setAdvertisedService(_gatt_db.UARTService);

    //UART Chars
    _gatt_db.UARTService.addCharacteristic(_gatt_db.TXChar);
    _gatt_db.UARTService.addCharacteristic(_gatt_db.RXChar);

    //Device Info Chars
    _gatt_db.UARTServiceDeviceInfo.addCharacteristic(_gatt_db.PCBChar);
    _gatt_db.UARTServiceDeviceInfo.addCharacteristic(_gatt_db.FirmwareChar);
    _gatt_db.UARTServiceDeviceInfo.addCharacteristic(_gatt_db.DeviceChar);

    //Error Char
    _gatt_db.ErrorService.addCharacteristic(_gatt_db.ErrorChar);

    BLE.addService(_gatt_db.UARTService);
    BLE.addService(_gatt_db.UARTServiceDeviceInfo);
    BLE.addService(_gatt_db.ErrorService);

    _gatt_db.RXChar.setEventHandler(BLEWritten, ble_rx::on_rx_recieved);


    // When the central subscribes to notifications on TX, deliver the READY handshake and payload
    _gatt_db.TXChar.setEventHandler(BLESubscribed, ExoBLE::_on_tx_subscribed);
    _gatt_db.TXChar.setEventHandler(BLEUnsubscribed, ExoBLE::_on_tx_subscribed);


    BLE.setConnectionInterval(6, 6);
    advertising_onoff(true);

    return true;
}

void ExoBLE::advertising_onoff(bool onoff)
{
    if (onoff)
    {
        //Start Advertising
        // logger::println("Start Advertising");
        BLE.advertise();

        //Turn the blue led off
        ComsLed *led = ComsLed::get_instance();
        uint8_t r, g, b;
        led->get_color(&r, &g, &b);
        led->set_color(r, g, 0);
    }
    else
    {
        //Stop Advertising
        // logger::println("Stop Advertising");
        BLE.stopAdvertise();

        //Turn the blue led on
        ComsLed *led = ComsLed::get_instance();
        uint8_t r, g, b;
        led->get_color(&r, &g, &b);
        led->set_color(r, g, 255);
    }
}

bool ExoBLE::handle_updates()
{
    #if EXOBLE_DEBUG
        logger::print("ExoBLE::handle_updates:Start");
        logger::print("\n");
    #endif

    static Time_Helper *t_helper = Time_Helper::get_instance();
    static float update_context = t_helper->generate_new_context();
    static float del_t = 0;
    del_t += t_helper->tick(update_context);

    if (del_t > BLE_times::_update_delay)
    {
        del_t = 0;
        #if EXOBLE_DEBUG
            static float poll_context = t_helper->generate_new_context();
            static float poll_time = 0;
            static float connected_context = t_helper->generate_new_context();
            static float connected_time = 0;
        #endif

        //Poll for updates and check connection status
        #if EXOBLE_DEBUG
            logger::print("Poll for updates and check connection status");
            logger::print("\n");
        #endif

        BLE.poll();
        int32_t current_status = BLE.connected();

        //The BLE connection status changed
        if (current_status < _connected)
        {
            _reset_link();
            //Disconnection
            #if EXOBLE_DEBUG
                logger::print("Disconnection");
                logger::print("\n");
            #endif
        }
        else if (current_status > _connected)
        {
            //Connection
            #if EXOBLE_DEBUG
                logger::print("Connection");
                logger::print("\n");
            #endif

            // Mark connected; wait for TX subscribe before sending handshake.
            // BLE.poll() may already have delivered the subscribe callback.
            // Do not erase its flag when observing this connection afterwards.
            receive_parser().reset();
            ble_queue::clear();
            _handshake_payload_pending = true;
        }

        if (_connected != current_status)
            advertising_onoff(current_status == 0);
        _connected = current_status;
    }

    // Run on every pass, including passes where the connection did not change.
    // One short notification at most; UART, I2C and BLE commands keep running.
    _service_notifications();

    #if EXOBLE_DEBUG
        logger::print("ExoBLE::handle_updates:queue size:");
        logger::print(ble_queue::size());
        logger::print("\n");
    #endif

    return ble_queue::size();
}

bool ExoBLE::send_message(BleMessage &msg)
{
    if (msg.expecting < 0 || msg.expecting > _max_size)
        return false;
    if (!this->_connected || !_tx_subscribed)
    {
        return false; /* Don't bother sending anything if no one is listening */
    }
    // Live samples may be superseded by the next sample. Keep servicing GUI
    // commands and I2C when the single central has exhausted HCI TX credits.
    const bool realtime = msg.command == ble_names::send_real_time_data;
    const bool power_status = msg.command == ble_names::send_power_status;
    if ((realtime || power_status) && !_handshake.complete())
    {
        ++notifications_deferred;
        return false;
    }

    #if EXOBLE_DEBUG
        BleMessage::print(msg);
    #endif

    // BleParser supports up to 12 digits per value, not the former 8-digit
    // allocation assumption. Check casts before converting scaled values to int.
    for (int i = 0; i < msg.expecting; ++i) {
        const double scaled = round(double(msg.data[i]) * 100.0);
        if (!isfinite(scaled) || scaled < double(INT_MIN) || scaled > double(INT_MAX))
            return false;
    }
    byte buffer[ble_transport::Notifications::max_frame_bytes];

    int bytes_to_send = _ble_parser.package_raw_data(buffer, msg);

    const bool reply = msg.command == ble_names::param_update_ack || msg.command == ble_names::read_param;
    const bool queued = bytes_to_send > 0 &&
        _notifications.enqueue(buffer, size_t(bytes_to_send), realtime, reply);
    if (!queued) ++notifications_deferred;
    return queued;
}

void ExoBLE::send_error(int error_code, int joint_id)
{
    if (!this->_connected)
    {
        return; /* Don't bother sending anything if no one is listening */
    }

    #if EXOBLE_DEBUG
        logger::print("Exoble::send_error->Sending: ", LogLevel::Error);
        logger::print(joint_id, LogLevel::Error);
        logger::print(", ", LogLevel::Error);
        logger::print(error_code, LogLevel::Error);
        logger::print("\n");
    #endif

    snprintf(_pending_error, sizeof(_pending_error), "%d:%d", error_code, joint_id);
    _error_pending = true;
}

void ExoBLE::_on_tx_subscribed(BLEDevice /*central*/, BLECharacteristic characteristic)
{
    if (_instance != nullptr)
    {
        _instance->_handle_tx_subscribed(characteristic);
    }
}

void ExoBLE::_handle_tx_subscribed(BLECharacteristic characteristic)
{
    _tx_subscribed = characteristic.subscribed();
    _handshake_payload_pending = true;
    receive_parser().reset();
    ble_queue::clear();
}

void ExoBLE::_reset_link()
{
    _progress.reset();
    _disconnect_requested = false;
    _tx_subscribed = false;
    _handshake_payload_pending = true;
    _handshake_ack_pending = _handshake_retry_pending = false;
    _handshake_failure_reported = false;
    _handshake.reset();
    _notifications.reset();
    _error_pending = false;
    receive_parser().reset();
    ble_queue::clear(); // Commands from a closed link must not run after reconnection.
}

void ExoBLE::_begin_handshake()
{
    _handshake_payload_pending = false;
    _handshake_ack_pending = _handshake_retry_pending = false;
    _handshake_failure_reported = false;
    _notifications.reset();
    size_t read = 0, length = 0;
    for (; read < MAX_MESSAGE_SIZE && rxBuffer_bulkStr[read]; ++read) {
        const char c = rxBuffer_bulkStr[read];
        if (c != '\r') handshake_body[length++] = c == '\n' ? '|' : c;
    }
    const bool valid = read < MAX_MESSAGE_SIZE && length >= 3 &&
        memcmp(handshake_body + length - 3, ",??", 3) == 0;
    if (valid) handshake_body[length] = '\0';
    _handshake.start(valid ? handshake_body : nullptr, valid ? length : 0, millis());
    runtime_diagnostics::print("[NHS] begin bytes=%lu crc=%08lX valid=%u\n",
        (unsigned long)length, (unsigned long)_handshake.checksum(), unsigned(valid));
}

uint8_t ExoBLE::acl_pending() const { return HCI.aclPendingPackets(); }
uint8_t ExoBLE::acl_capacity() const { return HCI.aclPacketCapacity(); }

bool ExoBLE::_write_chunk(BLECharacteristic& characteristic, const uint8_t* data, size_t length)
{
    // 留一个发送位置给 GATT 控制应答，避免波形占满后写参数也要等。
    if (!HCI.aclCanSend() || (acl_capacity() > 1 && acl_pending() + 1 >= acl_capacity())) {
        ++credit_blocked_checks;
        _progress.blocked(millis());
        return false;
    }
    const uint32_t begin_us = micros();
    const bool sent = characteristic.writeValue(data, int(length));
    last_notify_us = uint32_t(micros() - begin_us);
    if (last_notify_us > max_notify_us) max_notify_us = last_notify_us;
    if (sent) _progress.sent();
    else {
        ++notifications_failed;
        _progress.blocked(millis());
    }
    return sent;
}

void ExoBLE::_service_notifications()
{
    if (_connected <= 0 || !_tx_subscribed) return;
    const uint32_t now = millis();
    if (_progress.tripped()) return;
    if (_progress.check(now)) {
        runtime_diagnostics::print("[NSTALL] ms=%lu pending=%u capacity=%u malformed=%lu\n",
            (unsigned long)now, unsigned(acl_pending()), unsigned(acl_capacity()), (unsigned long)HCI.malformedPackets());
        return;
    }
    if (_handshake_payload_pending) _begin_handshake();
    if (_handshake_retry_pending) {
        _handshake_retry_pending = false;
        _handshake.retry(now);
        _notifications.reset();
    }
    if (_handshake_ack_pending) {
        _handshake_ack_pending = false;
        if (_handshake.acknowledge(_handshake_ack_crc))
            runtime_diagnostics::print("[NHS] accepted crc=%08lX attempts=%u\n",
                (unsigned long)_handshake.checksum(), _handshake.attempts());
    }
    _handshake.poll(now);
    if (!_handshake.complete()) {
        if (_handshake.phase() == ble_transport::Handshake::Phase::failed && !_handshake_failure_reported) {
            _handshake_failure_reported = true;
            runtime_diagnostics::print("[NHS] failed attempts=%u; reconnect after checking GUI\n", _handshake.attempts());
        }
        const uint8_t* data = nullptr;
        const size_t length = _handshake.peek(now, data);
        if (length && _write_chunk(_gatt_db.TXChar, data, length)) _handshake.sent(now);
        return;
    }
    if (_error_pending) {
        if (_write_chunk(_gatt_db.ErrorChar, reinterpret_cast<const uint8_t*>(_pending_error), strlen(_pending_error)))
            _error_pending = false;
        return;
    }
    const uint8_t* data = nullptr;
    const size_t length = _notifications.peek(data);
    if (length && _write_chunk(_gatt_db.TXChar, data, length)) {
        const bool reply = _notifications.sending_reply();
        if (_notifications.sent(length)) {
            ++notifications_ok;
            if (reply) runtime_diagnostics::print("[NP_TX] ms=%lu\n", (unsigned long)now);
        }
    }
}

void ExoBLE::disconnect_stalled()
{
    if (_progress.tripped() && !_disconnect_requested) {
        _disconnect_requested = true;
        BLE.disconnect();
    }
}

bool ExoBLE::transport_control(const char* data, int length)
{
    if (!data || length <= 0 || !_instance) return false;
    // Old GUI ACKs have no integrity information. Consume them without
    // passing '$' into a partly received binary motor command.
    if (length == 1 && data[0] == '$') return true;
    if (length == 1 && data[0] == '!') {
        _instance->_handshake_retry_pending = true;
        return true;
    }
    // An 8-byte binary double may contain '@'. Only the exact 9-byte ASCII
    // control frame is eligible; other payloads belong to the command parser.
    if (length != 9 || data[0] != '@') return false;
    uint32_t crc = 0;
    for (int i = 1; i < 9; ++i) {
        const char c = data[i];
        unsigned digit;
        if (c >= '0' && c <= '9') digit = unsigned(c - '0');
        else if (c >= 'A' && c <= 'F') digit = unsigned(c - 'A') + 10;
        else if (c >= 'a' && c <= 'f') digit = unsigned(c - 'a') + 10;
        else return false;
        crc = (crc << 4) | digit;
    }
    _instance->_handshake_ack_crc = crc;
    _instance->_handshake_ack_pending = true;
    return true;
}

void ble_rx::on_rx_recieved(BLEDevice central, BLECharacteristic characteristic)
{
    char data[255] = {0};
    int len = characteristic.valueLength();
    if (len > (int)sizeof(data))
    {
        len = sizeof(data);
    }
    characteristic.readValue(data, len);
    if (ExoBLE::transport_control(data, len)) return;

        #if EXOBLE_DEBUG
            logger::print("On Rx Recieved: ");
            for (int i=0; i<len;i++)
            {
                logger::print(data[i]);
                logger::print(", ");
            }
            logger::print("\n");
        #endif

    BleMessage* msg = receive_parser().handle_raw_data(data, len);
    
    if (msg->is_complete)
    {
        #if EXOBLE_DEBUG
            logger::print("on_rx_recieved->Command: ");
            BleMessage::print(*msg);
        #endif

        ble_queue::push(msg);
    }

    #if EXOBLE_DEBUG
        logger::print("on_rx_recieved->End\n");
    #endif
}

#endif // defined(ARDUINO_ARDUINO_NANO33BLE) | defined(ARDUINO_NANO_RP2040_CONNECT)
