#include "core/RemoteId.h"

#include <cstring>
#include <iomanip>
#include <sstream>

namespace drone {

namespace {

std::string cstr(const std::uint8_t* data, std::size_t length) {
    std::size_t end = 0;
    while (end < length && data[end] != 0) ++end;
    return std::string(reinterpret_cast<const char*>(data), end);
}

std::uint16_t readU16(const std::uint8_t* p) {
    return static_cast<std::uint16_t>(p[0]) |
           (static_cast<std::uint16_t>(p[1]) << 8);
}

std::int16_t readI16(const std::uint8_t* p) {
    return static_cast<std::int16_t>(readU16(p));
}

std::int32_t readI32(const std::uint8_t* p) {
    std::uint32_t v = p[0] | (p[1] << 8) | (p[2] << 16) |
                      (static_cast<std::uint32_t>(p[3]) << 24);
    std::int32_t out;
    std::memcpy(&out, &v, sizeof(out));
    return out;
}

std::string uaType(std::uint8_t code) {
    static const char* names[] = {
        "None", "Aeroplane", "Multirotor", "Gyroplane", "VTOL",
        "Ornithopter", "Glider", "Kite", "Free balloon", "Captive balloon",
        "Airship", "Parachute", "Rocket", "Tethered",
        "Ground obstacle", "Other"
    };
    return code < 16 ? names[code] : "?";
}

RemoteIdFields parseMessage(const std::uint8_t* m, std::size_t length) {
    RemoteIdFields out;
    if (length < 25) return out;
    switch (m[0] >> 4) {
    case 0:
        out.uid = cstr(m + 2, 20);
        out.ua = uaType(m[1] & 0x0F);
        break;
    case 1:
        out.position = {readI32(m + 5) * 1e-7, readI32(m + 9) * 1e-7};
        out.altitude_m = static_cast<double>(readU16(m + 15)) * 0.5 - 1000.0;
        break;
    case 4:
        out.operator_position = {readI32(m + 2) * 1e-7,
                                 readI32(m + 6) * 1e-7};
        break;
    case 5:
        out.operator_id = cstr(m + 2, 20);
        break;
    default:
        break;
    }
    return out;
}

void mergeFields(RemoteIdFields& dst, const RemoteIdFields& src) {
    if (src.uid) dst.uid = src.uid;
    if (src.ua) dst.ua = src.ua;
    if (src.position) dst.position = src.position;
    if (src.altitude_m) dst.altitude_m = src.altitude_m;
    if (src.operator_position) dst.operator_position = src.operator_position;
    if (src.operator_id) dst.operator_id = src.operator_id;
}

} // namespace

RemoteIdFields RemoteIdParser::parsePack(const std::vector<std::uint8_t>& d) {
    RemoteIdFields out;
    if (d.size() >= 3 && (d[0] >> 4) == 0xF) {
        const std::size_t size = d[1];
        const std::size_t count = d[2];
        for (std::size_t i = 0; i < count; ++i) {
            const std::size_t begin = 3 + i * size;
            if (begin + size > d.size()) break;
            mergeFields(out, parseMessage(d.data() + begin, size));
        }
    } else if (!d.empty()) {
        mergeFields(out, parseMessage(d.data(), d.size()));
    }
    return out;
}

bool RemoteIdParser::isAstmVendorFrame(const std::vector<std::uint8_t>& vendor) {
    return vendor.size() > 5 && vendor[0] == 0xfa &&
           vendor[1] == 0x0b && vendor[2] == 0xbc &&
           vendor[3] == 0x0d;
}

RadiotapFrame parseRadiotap(const std::vector<std::uint8_t>& d) {
    RadiotapFrame result;
    if (d.size() < 8) return result;
    result.header_length = d[2] | (d[3] << 8);
    if (result.header_length > d.size()) return result;
    std::uint32_t present = d[4] | (d[5] << 8) |
                            (d[6] << 16) | (d[7] << 24);
    std::size_t off = 8;
    while (present & 0x80000000U) {
        if (off + 4 > d.size()) return {0, std::nullopt};
        present = d[off] | (d[off + 1] << 8) |
                  (d[off + 2] << 16) | (d[off + 3] << 24);
        off += 4;
    }
    static const std::size_t align[] = {8, 1, 1, 2, 1, 1};
    static const std::size_t size[] = {8, 1, 1, 4, 2, 1};
    for (int bit = 0; bit <= 5; ++bit) {
        if (present & (1U << bit)) {
            off = (off + align[bit] - 1) & ~(align[bit] - 1);
            if (bit == 5 && off < d.size()) {
                result.rssi_dbm = static_cast<std::int8_t>(d[off]);
            }
            off += size[bit];
        }
    }
    return result;
}

std::optional<std::pair<std::string, std::vector<std::uint8_t>>>
parseBeaconRemoteId(const std::vector<std::uint8_t>& frame) {
    if (frame.size() < 36 || frame[0] != 0x80) return std::nullopt;
    std::ostringstream address;
    address << std::hex << std::setfill('0');
    for (std::size_t i = 10; i < 16; ++i) {
        if (i != 10) address << ':';
        address << std::setw(2) << static_cast<unsigned>(frame[i]);
    }

    std::size_t i = 36;
    while (i + 2 <= frame.size()) {
        const std::uint8_t id = frame[i];
        const std::size_t length = frame[i + 1];
        if (i + 2 + length > frame.size()) break;
        if (id == 221 && length > 5) {
            std::vector<std::uint8_t> info(frame.begin() + i + 2,
                                            frame.begin() + i + 2 + length);
            if (info.size() > 5 && info[0] == 0xfa && info[1] == 0x0b &&
                info[2] == 0xbc && info[3] == 0x0d) {
                return std::make_pair(address.str(),
                                      std::vector<std::uint8_t>(info.begin() + 5, info.end()));
            }
        }
        i += 2 + length;
    }
    return std::nullopt;
}

} // namespace drone
