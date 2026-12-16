#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace drone {

struct RemoteIdFields {
    std::optional<std::string> uid;
    std::optional<std::string> ua;
    std::optional<std::pair<double, double>> position;
    std::optional<double> altitude_m;
    std::optional<std::pair<double, double>> operator_position;
    std::optional<std::string> operator_id;
};

class RemoteIdParser {
public:
    static RemoteIdFields parsePack(const std::vector<std::uint8_t>& data);
    static bool isAstmVendorFrame(const std::vector<std::uint8_t>& vendor_data);
};

struct RadiotapFrame {
    std::size_t header_length = 0;
    std::optional<int> rssi_dbm;
};

RadiotapFrame parseRadiotap(const std::vector<std::uint8_t>& data);
std::optional<std::pair<std::string, std::vector<std::uint8_t>>>
parseBeaconRemoteId(const std::vector<std::uint8_t>& frame);

} // namespace drone
