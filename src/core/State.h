#pragma once

#include "core/RemoteId.h"
#include "core/RfProcessor.h"

#include <chrono>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace drone {

struct Target {
    std::string source;
    std::string address;
    RemoteIdFields info;
    std::optional<int> rssi_dbm;
    std::chrono::steady_clock::time_point first_seen;
    std::chrono::steady_clock::time_point last_seen;
};

class State {
public:
    void registerTarget(const std::string& source,
                        const std::string& address,
                        std::optional<int> rssi,
                        const RemoteIdFields& fields);
    std::vector<Target> targets(std::chrono::seconds ttl =
                                    std::chrono::seconds(30));
    void setStatus(const std::string& sensor, const std::string& text);
    std::unordered_map<std::string, std::string> statuses();
    void setOwnPosition(std::optional<std::pair<double, double>> position);
    std::optional<std::pair<double, double>> ownPosition();
    void setHeading(double degrees);
    double heading() const;
    void relearn();

private:
    mutable std::mutex mutex_;
    std::unordered_map<std::string, Target> targets_;
    std::unordered_map<std::string, std::string> statuses_ = {
        {"BLE", "starting"}, {"WIFI", "off"}, {"ROUTER", "off"}, {"HACKRF", "starting"}
    };
    std::optional<std::pair<double, double>> own_position_;
    double heading_ = 0.0;
};

} // namespace drone
