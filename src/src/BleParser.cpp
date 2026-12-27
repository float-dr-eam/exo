#include "BleParser.h"
#include "BleTransport.h"
#include "ble_commands.h"
#include "Utilities.h"
#include "BleMessageQueue.h"
#include "Logger.h"

#define BLE_PARSER_DEBUG 0  //Make 1 if you want to enable Debug prints

BleParser::BleParser()
{
    ;
}

void BleParser::reset()
{
    _working_message.clear();
    _returned_message.clear();
    _waiting_for_data = false;
    _bytes_collected = 0;
}

BleMessage *BleParser::handle_raw_data(char *buffer, int length)
{
    _returned_message.clear();
    if (buffer == nullptr || length <= 0)
    {
        reset();
        return &_returned_message;
    }

    #if BLE_PARSER_DEBUG
        logger::println("BleParser::handle_raw_data");
        logger::print("length: ");
        logger::println(length);
        logger::print("buffer: ");
        for (int i = 0; i < length; i++)
        {
            logger::print(buffer[i]);
            logger::print(" ");
        }
        logger::print("\n");
    #endif

    BleMessage *return_msg = &_returned_message;

    // 回查包只有关节、策略、索引和两字节查询号，不携带要写入的值。
    if (!_waiting_for_data && length == 10 && buffer[0] == 'v') {
        const uint8_t* bytes = reinterpret_cast<const uint8_t*>(buffer);
        uint32_t checksum;
        memcpy(&checksum, bytes + 6, 4);
        if (ble_transport::crc32(bytes, 6) != checksum) return return_msg;
        return_msg->command = 'v';
        return_msg->expecting = 5;
        for (int i = 0; i < 5; ++i) return_msg->data[i] = bytes[i + 1];
        return_msg->is_complete = true;
        return return_msg;
    }

    // 新 GUI 每髋一次写完，避免旧协议的五次写入中途丢包，后续 Pause 被当成参数。
    if (!_waiting_for_data && length == 16 && buffer[0] == 'f') {
        const uint8_t* bytes = reinterpret_cast<const uint8_t*>(buffer);
        uint32_t checksum;
        memcpy(&checksum, bytes + 12, 4);
        if (ble_transport::crc32(bytes, 12) != checksum) return return_msg;
        double value;
        static_assert(sizeof(value) == 8, "BLE parameter uses binary64");
        memcpy(&value, bytes + 4, 8);
        return_msg->command = 'f';
        return_msg->expecting = 4;
        for (int i = 0; i < 3; ++i) return_msg->data[i] = bytes[i + 1];
        return_msg->data[3] = float(value);
        return_msg->is_complete = true;
        return return_msg;
    }
    if (_waiting_for_data && length == 1 && (buffer[0] == 'w' || buffer[0] == 'G')) reset();

    //If we are not waiting for data, then we are expecting a new command
    if (!_waiting_for_data)
    {
        // The existing protocol sends a one-byte command, followed by separate
        // notifications carrying its binary doubles. Never silently drop bytes.
        if (length != 1)
        {
            reset();
            return return_msg;
        }
        _handle_command(*buffer);

        //If the message is complete, then we can return it
        if (_working_message.is_complete)
        {
            #if BLE_PARSER_DEBUG
                logger::print("BleParser::handle_raw_data->message is complete\n");
            #endif

            return_msg->copy(&_working_message);
            _working_message.clear();
            _waiting_for_data = false;
        }
        else
        {
            #if BLE_PARSER_DEBUG
                logger::print("BleParser::handle_raw_data->message is not complete\n");
            #endif
            //_waiting_for_data = true;
        }
    }
    else
    {
        // Validate before copying: an overlong notification must not overwrite
        // this parser or turn a truncated command into a valid one.
        const int parameters = _working_message.expecting;
        if (parameters <= 0 || parameters > _max_size ||
            parameters > int(sizeof(_buffer) / 8))
        {
            reset();
            return return_msg;
        }
        const int expected_bytes = parameters * 8;
        if (_bytes_collected < 0 || _bytes_collected > expected_bytes ||
            length > expected_bytes - _bytes_collected)
        {
            reset();
            return return_msg;
        }
        //Add the data packet to the working message
        memcpy(&_buffer[_bytes_collected], buffer, length);
        _bytes_collected += length;

        //If we have collected all the data that we were expecting, then we can return the message
        if (_bytes_collected == expected_bytes)
        {
            return_msg->copy(&_working_message);
            for (int i = 0; i < expected_bytes; i += 8)
            {
                double f_tmp = 0;
                memcpy(&f_tmp, &_buffer[i], 8);
                return_msg->data[i / 8] = (float)f_tmp;
            }
            return_msg->is_complete = true;
            _working_message.clear();
            _waiting_for_data = false;
            _bytes_collected = 0;
        }
    }

    #if BLE_PARSER_DEBUG
        logger::print("return_msg: ");
        BleMessage::print(*return_msg);
    #endif

    return return_msg;
}

int BleParser::package_raw_data(byte *buffer, BleMessage &msg)
{
    #if BLE_PARSER_DEBUG
        logger::print("BleParser::package_raw_data");
        BleMessage::print(msg);
    #endif

    //Size must be declared at initialization because of itoa()
    char cBuffer[_maxChars + 1] = {0};
    int buffer_index = 0;
    buffer[buffer_index++] = _start_char;
    buffer[buffer_index++] = msg.command;
    int expecting_char_length = utils::get_char_length(msg.expecting);
    itoa(msg.expecting, &cBuffer[0], 10);
    memcpy(&buffer[buffer_index], &cBuffer[0], expecting_char_length);
    buffer_index += expecting_char_length;
    buffer[buffer_index++] = _start_data;
    for (int i = 0; i < msg.expecting; i++)
    {
        double data_to_send = (double)msg.data[i];

        //Send as Int to reduce bytes being sent
        // Round the fixed point value once; truncating a decoded float such
        // as 1.43 would otherwise send 142 instead of 143 on the BLE hop.
        int modData = int(round(data_to_send * 100));
        int cLength = utils::get_char_length(modData);
       
        if (cLength > _maxChars)
        {
            logger::print("BleParser::package_raw_data: cLength > _maxChars\n", LogLevel::Error);
            cLength = 1;
            modData = 0;
        }

        //Populates cBuffer with a base 10 number
        itoa(modData, &cBuffer[0], 10);

        //Writes cLength indices of cBuffer into buffer
        memcpy(&buffer[buffer_index], &cBuffer[0], cLength);
        buffer_index += cLength;
        buffer[buffer_index++] = _delimiter;
    }
    

    #if BLE_PARSER_DEBUG
        logger::print("BleParser::package_raw_data: buffer: ");
        for (int i = 0; i < buffer_index; i++)
        {
            logger::print(buffer[i]);
            logger::print(" ");
        }
        logger::print("\n");
    #endif

    return buffer_index;
}

/*
 * Private Functions
 */

void BleParser::_handle_command(char command)
{
    reset();
    #if BLE_PARSER_DEBUG
        logger::print("BleParser::_handle_command: ");
        logger::print(command);
        logger::print("\n");
    #endif

    int length = -1;

    //Get the ammount of characters to wait for
    for (unsigned int i = 0; i < sizeof(ble::commands) / sizeof(ble::commands[0]); i++)
    {
        if (command == ble::commands[i].command)
        {
            length = ble::commands[i].length;
            break;
        }
    }
    if (length < 0 || length > _max_size || length > int(sizeof(_buffer) / 8))
    {
        //Didnt find command in list
        _working_message.clear();
        logger::print("BleParser::_handle_command: Command is not in list: ", LogLevel::Error);
        logger::println(command, LogLevel::Error);
    }
    else
    {
        _waiting_for_data = (length != 0);
        _working_message.command = command;
        _working_message.expecting = length;
        _working_message.is_complete = !_waiting_for_data;
    }

    #if BLE_PARSER_DEBUG
        logger::print("BleParser::_handle_command: ");
        BleMessage::print(_working_message);
    #endif
}
