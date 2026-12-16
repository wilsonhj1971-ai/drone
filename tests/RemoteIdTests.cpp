#include "core/RemoteId.h"
#include "core/RfProcessor.h"

#include <cassert>
#include <cstdint>
#include <iostream>
#include <vector>

int main() {
    using namespace drone;

    std::vector<std::uint8_t> basic(25, 0);
    basic[0] = 0x00;
    basic[1] = 0x02;
    basic[2] = 'T';
    basic[3] = '1';
    auto fields = RemoteIdParser::parsePack(basic);
    assert(fields.uid && *fields.uid == "T1");
    assert(fields.ua && *fields.ua == "Multirotor");

    std::vector<std::uint8_t> position(25, 0);
    position[0] = 0x10;
    position[5] = 0; position[6] = 0; position[7] = 0x40; position[8] = 0x4b;
    position[9] = 0; position[10] = 0; position[11] = 0x40; position[12] = 0x4b;
    position[15] = 0xd0; position[16] = 0x07;
    fields = RemoteIdParser::parsePack(position);
    assert(fields.position);
    assert(fields.altitude_m);

    std::vector<std::uint8_t> radiotap(8, 0);
    radiotap[2] = 8;
    radiotap[3] = 0;
    radiotap[4] = 0x20;
    radiotap[5] = radiotap[6] = radiotap[7] = 0;
    const auto rt = parseRadiotap(radiotap);
    assert(rt.header_length == 8);

    RfProcessor processor;
    processor.processSweepLine(
        "0,1,430000000,0,1000000,0,-40,-40,-40,-40,-40");
    assert(processor.bandState("433 MHz").hot_bins == 0);

    std::cout << "Remote ID and RF processor tests passed\n";
    return 0;
}
