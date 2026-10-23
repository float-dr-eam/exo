#include "BleParser.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

static BleMessage* command(BleParser& parser, char value)
{
    return parser.handle_raw_data(&value, 1);
}

static bool near(float value, float expected)
{
    return std::fabs(value - expected) < 0.0001f;
}

int main()
{
    static_assert(sizeof(double) == 8, "The GUI protocol uses 8-byte doubles");
    BleParser parser;
    BleMessage* result = command(parser, 'E');
    assert(result->is_complete && result->command == 'E');

    // Beginning a parameter command cannot replay the previously completed E.
    assert(!command(parser, 'f')->is_complete);
    double update[] = {65.0, 7.0, 8.0, 100.0};
    char* bytes = reinterpret_cast<char*>(update);
    assert(!parser.handle_raw_data(bytes, 3)->is_complete);
    assert(!parser.handle_raw_data(bytes + 3, 5)->is_complete);
    result = parser.handle_raw_data(bytes + 8, 24);
    assert(result->is_complete && result->command == 'f' && result->expecting == 4);
    for (int i = 0; i < 4; ++i)
        assert(near(result->data[i], float(update[i])));

    // Unknown/empty input cannot replay f or retain a previous partial command.
    assert(!command(parser, '$')->is_complete);
    assert(!parser.handle_raw_data(nullptr, 0)->is_complete);
    assert(!parser.handle_raw_data(bytes, -1)->is_complete);
    assert(command(parser, 'w')->is_complete);

    assert(!command(parser, 'R')->is_complete);
    double fsr[] = {0.25, 0.75};
    assert(!parser.handle_raw_data(reinterpret_cast<char*>(fsr), 7)->is_complete);
    // A disconnect discards partial binary input before the next connection.
    parser.reset();
    assert(command(parser, 'x')->is_complete);

    assert(!command(parser, 'R')->is_complete);
    char oversized[255] = {};
    assert(!parser.handle_raw_data(oversized, sizeof(oversized))->is_complete);
    assert(command(parser, 'E')->is_complete);

    // Also reject excess bytes that are inside the 64-byte array capacity.
    assert(!command(parser, 'R')->is_complete);
    assert(!parser.handle_raw_data(oversized, 17)->is_complete);
    assert(command(parser, 'w')->is_complete);

    // A table entry larger than the inbound double buffer is never accepted.
    assert(!command(parser, '?')->is_complete);
    assert(command(parser, 'N')->is_complete);
    char two_commands[] = {'E', 'N'};
    assert(!parser.handle_raw_data(two_commands, 2)->is_complete);

    assert(!command(parser, 'R')->is_complete);
    result = parser.handle_raw_data(reinterpret_cast<char*>(fsr), sizeof(fsr));
    assert(result->is_complete && result->command == 'R');
    assert(near(result->data[0], 0.25f) && near(result->data[1], 0.75f));

    // Different parser instances do not share the returned message object.
    BleParser other;
    assert(command(other, 'w')->is_complete);
    assert(result->is_complete && result->command == 'R');

    std::puts("BLE parser regression tests passed");
}
