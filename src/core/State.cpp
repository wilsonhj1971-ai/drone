#include "core/State.h"

#include <cmath>

namespace drone {

void State::registerTarget(const std::string& source,
                           const std::string& address,
                           std::optional<int> rssi,
                           const RemoteIdFields& fields) {
    std::lock_guard lock(mutex_);
    const std::string key = source + ":" + address;
    auto& target = targets_[key];
    if (target.address.empty()) {
        target.source = source;
        target.address = address;
        target.first_seen = std::chrono::steady_clock::now();
    }
    target.rssi_dbm = rssi;
    target.last_seen = std::chrono::steady_clock::now();
    if (fields.uid) target.info.uid = fields.uid;
    if (fields.ua) target.info.ua = fields.ua;
    if (fields.position) target.info.position = fields.position;
    if (fields.altitude_m) target.info.altitude_m = fields.altitude_m;
    if (fields.operator_position) target.info.operator_position = fields.operator_position;
    if (fields.operator_id) target.info.operator_id = fields.operator_id;
}

std::vector<Target> State::targets(std::chrono::seconds ttl) {
    std::lock_guard lock(mutex_);
    const auto now = std::chrono::steady_clock::now();
    std::vector<Target> result;
    for (auto it = targets_.begin(); it != targets_.end();) {
        if (now - it->second.last_seen > ttl) it = targets_.erase(it);
        else {
            result.push_back(it->second);
            ++it;
        }
    }
    return result;
}

void State::setStatus(const std::string& sensor, const std::string& text) {
    std::lock_guard lock(mutex_);
    statuses_[sensor] = text;
}

std::unordered_map<std::string, std::string> State::statuses() {
    std::lock_guard lock(mutex_);
    return statuses_;
}

void State::setOwnPosition(std::optional<std::pair<double, double>> position) {
    std::lock_guard lock(mutex_);
    own_position_ = position;
}

std::optional<std::pair<double, double>> State::ownPosition() {
    std::lock_guard lock(mutex_);
    return own_position_;
}

void State::setHeading(double degrees) {
    std::lock_guard lock(mutex_);
    heading_ = std::fmod(degrees + 360.0, 360.0);
}

double State::heading() const {
    std::lock_guard lock(mutex_);
    return heading_;
}

void State::relearn() {}

} // namespace drone
