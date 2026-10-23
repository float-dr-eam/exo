#include "UARTHandler.h"
#include "Utilities.h"
#include "Logger.h"

#define MAX_NUM_LEGS 2
#define MAX_NUM_JOINTS_PER_LEG 2 //Current PCB can only do 2 motors per side, if you have made a new PCB, update.
#define UART_DATA_TYPE short int //If type is changes you will need to comment/uncomment lines in pack_float and unpack_float
#define FIXED_POINT_FACTOR 100

// Nano -> Teensy sends raw floats; Teensy -> Nano stays fixed-point ints.
#if defined(ARDUINO_ARDUINO_NANO33BLE) || defined(ARDUINO_NANO_RP2040_CONNECT)
#define UART_PACK_FLOATS 1
#define UART_UNPACK_FLOATS 0
#else
#define UART_PACK_FLOATS 0
#define UART_UNPACK_FLOATS 1
#endif

//Set to 1 to enable debug prints
#define DEBUG_UART_HANDLER 0

typedef enum 
{
  COMMAND = 0,
  JOINT_ID = 1,
  DATA_START = 2
} UARTPackingIndex;


UARTHandler::UARTHandler()
{
  //_rx_raw = CircularBuffer_<char>(_rx_raw_buffer, _k_bufferSize);
  MY_SERIAL.begin(UART_BAUD);
  MY_SERIAL.setTimeout(0);
}

UARTHandler* UARTHandler::get_instance()
{
    static UARTHandler* instance = new UARTHandler();
    return instance;
}

void UARTHandler::UART_msg(uint8_t msg_id, uint8_t len, uint8_t joint_id, float *buffer)
{
    // The SLIP peer has the same decoded-frame limit. Check before calculating
    // an 8-bit length or packing; a large payload must never wrap that length.
#if UART_PACK_FLOATS
    const size_t bytes_per_value = sizeof(float);
#else
    const size_t bytes_per_value = sizeof(UART_DATA_TYPE);
#endif
    const size_t packed_length = DATA_START + size_t(len) * bytes_per_value;
    if ((len && !buffer) || len > UART_MSG_T_MAX_DATA_LEN || packed_length > MAX_RX_LEN)
        return;
    uint8_t _packed_len = _get_packed_length(msg_id, len, joint_id, buffer);

    #if DEBUG_UART_HANDLER
    logger::print("UARTHandler::UART_msg->Packing Bytes: "); logger::println(_packed_len);
    #endif

    uint8_t _byte_data[MAX_RX_LEN] = {0};
    _pack(msg_id, len, joint_id, buffer, _byte_data);

    #if DEBUG_UART_HANDLER
   logger::println("UARTHandler::UART_msg->Packed data:");
   for (int i=0; i<_packed_len; i++)
   {
     logger::print(_byte_data[i]); logger::print(", ");
   }
   logger::println();
    #endif

    _send_packet(_byte_data, _packed_len);
    MY_SERIAL.flush();

    #if DEBUG_UART_HANDLER
   logger::println("UARTHandler::UART_msg->Flushed tx buffer");
    #endif
}

void UARTHandler::UART_msg(UART_msg_t msg)
{
    #if DEBUG_UART_HANDLER
        logger::print("UARTHandler::UART_msg->Sending Message");
        UART_msg_t_utils::print_msg(msg);
    #endif

    UART_msg(msg.command, msg.len, msg.joint_id, msg.data);
}

UART_msg_t UARTHandler::poll(float timeout_us)
{
    const UART_msg_t empty_msg = {};
    // Preserve the public float API, but measure elapsed micros with unsigned
    // integer subtraction, including across the 32-bit micros() rollover.
    _timeout_us = timeout_us > 0 && timeout_us < 4294967295.0f
        ? uint32_t(timeout_us) : 0;
    if (!check_for_data())
        return empty_msg;

    const int received = _recv_packet(_msg_buffer, MAX_RX_LEN);
    return received > 0 ? _unpack(_msg_buffer, uint8_t(received)) : empty_msg;
}

uint8_t UARTHandler::check_for_data()
{
    // available() may exceed 255 on Teensy. In particular, 256 must not wrap
    // to zero and make a full UART buffer appear empty.
    const int available = MY_SERIAL.available();
    return available > 255 ? 255 : (available > 0 ? uint8_t(available) : 0);
}

void UARTHandler::_pack(uint8_t msg_id, uint8_t len, uint8_t joint_id, float *data, uint8_t *data_to_pack)
{
    //Pack metadata
    data_to_pack[COMMAND] = msg_id;
    data_to_pack[JOINT_ID] = joint_id;
    
    //Pack payload with platform-specific encoding.
#if UART_PACK_FLOATS
    uint8_t _num_bytes = sizeof(float);
#else
    uint8_t _num_bytes = sizeof(UART_DATA_TYPE);
    uint8_t buf[_num_bytes];
#endif
    for (int i=0; i<len; i++)
    {
        uint8_t _offset = (DATA_START) + _num_bytes*i;
#if UART_PACK_FLOATS
        memcpy((data_to_pack + _offset), (uint8_t*)&data[i], _num_bytes);
#else
        utils::float_to_short_fixed_point_bytes(data[i], buf, FIXED_POINT_FACTOR);
        memcpy((data_to_pack + _offset), buf, _num_bytes);
#endif
    }
}

UART_msg_t UARTHandler::_unpack(uint8_t* data, uint8_t len)
{
    UART_msg_t msg = {};
    if (len < DATA_START)
        return msg;
#if UART_UNPACK_FLOATS
    const size_t bytes_per_value = sizeof(float);
#else
    const size_t bytes_per_value = sizeof(UART_DATA_TYPE);
#endif
    const size_t payload_bytes = size_t(len) - DATA_START;
    const size_t value_count = payload_bytes / bytes_per_value;
    if (payload_bytes % bytes_per_value || value_count > UART_MSG_T_MAX_DATA_LEN)
        return msg;

    msg.command = data[COMMAND];
    msg.joint_id = data[JOINT_ID];
    msg.len = uint8_t(value_count);

    //Fill msg.data, converting the payload to floats as needed.
    for (int i=0; i<msg.len; i++)
    {
        const size_t _data_offset = DATA_START + size_t(i) * bytes_per_value;
#if UART_UNPACK_FLOATS
        float tmp = 0;
        memcpy(&tmp, (uint8_t*)data + _data_offset, sizeof(float));
        msg.data[i] = tmp;
#else
        float tmp = 0;
        utils::short_fixed_point_bytes_to_float((uint8_t*)data+_data_offset, &tmp, FIXED_POINT_FACTOR);
        msg.data[i] = tmp;
#endif
    }

    return msg;
}

uint8_t UARTHandler::_get_packed_length(uint8_t msg_id, uint8_t len, uint8_t joint_id, float *data)
{
    (void)data;
#if UART_PACK_FLOATS
    const size_t payload_bytes = size_t(len) * sizeof(float);
#else
    const size_t payload_bytes = size_t(len) * sizeof(UART_DATA_TYPE);
#endif
    // UART_msg() has already checked that this length fits the frame buffer.
    return uint8_t(payload_bytes + sizeof(msg_id) + sizeof(joint_id));
}


void UARTHandler::_send_char(uint8_t val)
{
  #if DEBUG_UART_HANDLER
      logger::print("UARTHandler::_send_char->Sending: 0x");
      logger::println(val);
  #endif

  MY_SERIAL.write(val);
}

uint8_t UARTHandler::_recv_char(void)
{  
  uint8_t _data = MY_SERIAL.read();

  #if DEBUG_UART_HANDLER
    logger::print("UARTHandler::_recv_char->Read: "); logger::println(_data);
  #endif

  return _data;
}

/* SEND_PACKET: sends a packet of length "len", starting at location "p". */
void UARTHandler::_send_packet(uint8_t* p, uint8_t len)
{
  /* Send an initial END character to flush out any data that may have accumulated in the receiver due to line noise */
  _send_char(END);

  /* For each byte in the packet, send the appropriate character sequence */
  while (len--) {
    switch (*p) {
      /* If it's the same code as an END character, we send a special two character code so as not to make the receiver think we sent an END */
      case END:
        _send_char(ESC);
        _send_char(ESC_END);
        break;

      /* If it's the same code as an ESC character, we send a special two character code so as not to make the receiver think we sent an ESC */
      case ESC:
        _send_char(ESC);
        _send_char(ESC_ESC);
        break;

      /* Otherwise, we just send the character */
      default:
        //logger::print("UARTHandler::_send_packet->Sending: 0x"); logger::println(*p);
        _send_char(*p);
    }

    p++;
  }

  /* Tell the receiver that we're done sending the packet */
  _send_char(END);
}

/* Receive one complete SLIP frame. State persists across timeouts without
 * copying or concatenating partial buffers. An invalid frame is discarded up
 * to END so that its suffix can never become a different valid command. */
int UARTHandler::_recv_packet(uint8_t *p, uint8_t len)
{
  _time_left(1);
  // A zero timeout is non-blocking: consume only the bytes already available.
  unsigned consumed = 0;
  while (consumed < MAX_RAW_BUFFER_SIZE && (!_timeout_us || _time_left()))
  {
    if (!check_for_data())
    {
      if (!_timeout_us)
        break;
      continue;
    }
    uint8_t c = _recv_char();
    ++consumed;
    if (c == END)
    {
      const int received = !_discard_frame && !_escape_pending
          ? _msg_buffer_len : 0;
      _reset_partial_packet();
      if (received)
        return received;
      continue;
    }
    if (_discard_frame)
      continue;
    if (_escape_pending)
    {
      _escape_pending = false;
      if (c == ESC_END)
        c = END;
      else if (c == ESC_ESC)
        c = ESC;
      else
      {
        _discard_frame = true;
        _msg_buffer_len = 0;
        continue;
      }
    }
    else if (c == ESC)
    {
      // Do not read a second byte until available() says it exists. Its value
      // may arrive in a later poll(), including after this call times out.
      _escape_pending = true;
      continue;
    }

    if (_msg_buffer_len >= len)
    {
      _discard_frame = true;
      _msg_buffer_len = 0;
      continue;
    }
    p[_msg_buffer_len++] = c;
  }
  return 0;
}


uint8_t UARTHandler::_time_left(uint8_t should_latch)
{
    if (should_latch)
      _receive_start_us = micros();
    return uint32_t(micros() - _receive_start_us) < _timeout_us;
}

void UARTHandler::_reset_partial_packet()
{
  _msg_buffer_len = 0;
  _escape_pending = false;
  _discard_frame = false;
}
