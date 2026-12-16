#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace drone {

struct BandConfig {
    std::string name;
    double low_mhz;
    double high_mhz;
};

struct BandState {
    double delta_db = 0.0;
    int hot_bins = 0;
    bool alert = false;
};

class RfProcessor {
public:
    static constexpr int kBaselineSweeps = 40;
    static constexpr double kThresholdDb = 10.0;

    RfProcessor();
    void relearn();
    void processSweepLine(const std::string& line);
    BandState bandState(const std::string& name) const;
    std::vector<BandConfig> bands() const;

private:
    std::vector<BandConfig> bands_;
    std::unordered_map<std::string, std::map<int, std::vector<double>>> base_samples_;
    std::unordered_map<std::string, std::unordered_map<int, double>> baseline_;
    std::unordered_map<std::string, std::unordered_map<int, double>> sweep_;
    std::unordered_map<std::string, double> noise_;
    std::unordered_map<std::string, int> streak_;
    std::unordered_map<std::string, BandState> states_;
    std::int64_t last_low_hz = 0;
    int sweeps_ = 0;

    std::string bandForMhz(int mhz) const;
};

} // namespace drone
