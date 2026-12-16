#include "core/RfProcessor.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <numeric>
#include <sstream>

namespace drone {

namespace {
double median(std::vector<double> values) {
    if (values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    const std::size_t n = values.size();
    return n % 2 ? values[n / 2] : (values[n / 2 - 1] + values[n / 2]) * 0.5;
}

std::vector<std::string> split(const std::string& text, char delimiter) {
    std::vector<std::string> fields;
    std::string item;
    std::istringstream stream(text);
    while (std::getline(stream, item, delimiter)) {
        fields.push_back(item);
    }
    return fields;
}
} // namespace

RfProcessor::RfProcessor() {
    bands_ = {
        {"433 MHz", 430, 440},
        {"900 MHz", 860, 930},
        {"1.2 GHz", 1150, 1350},
        {"2.4 GHz", 2400, 2500},
        {"5.8 GHz", 5650, 5950},
    };
    for (const auto& band : bands_) states_[band.name] = {};
}

void RfProcessor::relearn() {
    base_samples_.clear();
    baseline_.clear();
    sweep_.clear();
    noise_.clear();
    streak_.clear();
    sweeps_ = 0;
    last_low_hz = 0;
    for (const auto& band : bands_) states_[band.name] = {};
}

std::string RfProcessor::bandForMhz(int mhz) const {
    for (const auto& band : bands_) {
        if (mhz >= band.low_mhz && mhz < band.high_mhz) return band.name;
    }
    return {};
}

std::vector<BandConfig> RfProcessor::bands() const {
    return bands_;
}

BandState RfProcessor::bandState(const std::string& name) const {
    auto it = states_.find(name);
    return it == states_.end() ? BandState{} : it->second;
}

void RfProcessor::processSweepLine(const std::string& line) {
    const auto fields = split(line, ',');
    if (fields.size() < 7) return;

    std::int64_t low_hz = 0;
    double bin_width_hz = 0;
    try {
        low_hz = std::stoll(fields[2]);
        bin_width_hz = std::stod(fields[4]);
    } catch (...) {
        return;
    }

    const bool wrapped = last_low_hz != 0 && low_hz < last_low_hz - 20'000'000;
    if (wrapped) {
        ++sweeps_;
        if (sweeps_ <= kBaselineSweeps) {
            for (const auto& band : bands_) {
                for (const auto& [mhz, value] : sweep_[band.name]) {
                    base_samples_[band.name][mhz].push_back(value);
                }
            }
            if (sweeps_ == kBaselineSweeps) {
                for (const auto& band : bands_) {
                    for (const auto& [mhz, values] : base_samples_[band.name]) {
                        baseline_[band.name][mhz] = median(values);
                    }
                }
            }
        }

        for (const auto& band : bands_) {
            const auto& pw = sweep_[band.name];
            if (pw.empty()) continue;

            std::vector<double> values;
            values.reserve(pw.size());
            for (const auto& [mhz, db] : pw) values.push_back(db);
            std::sort(values.begin(), values.end());
            const double floor = values[static_cast<std::size_t>(0.25 * (values.size() - 1))];
            noise_[band.name] = noise_.count(band.name)
                                    ? 0.9 * noise_[band.name] + 0.1 * floor
                                    : floor;

            std::set<int> hot;
            double peak = 0.0;
            for (const auto& [mhz, db] : pw) {
                const bool baseline_hot =
                    baseline_[band.name].count(mhz) &&
                    db - baseline_[band.name][mhz] > kThresholdDb;
                const bool snr_hot = db - noise_[band.name] > 10.0;
                bool hit = false;
                if (band.name == "2.4 GHz") hit = baseline_hot;
                else hit = baseline_hot || snr_hot;

                if (baseline_hot) peak = std::max(peak, db - baseline_[band.name][mhz]);
                if (snr_hot) peak = std::max(peak, db - noise_[band.name]);
                if (hit) hot.insert(mhz);
            }

            streak_[band.name] = hot.size() >= 3 ? streak_[band.name] + 1 : 0;
            states_[band.name] = {
                peak,
                static_cast<int>(hot.size()),
                streak_[band.name] >= 3,
            };
        }
        for (auto& [name, pw] : sweep_) pw.clear();
    }

    if (wrapped || last_low_hz == 0) last_low_hz = low_hz;
    else last_low_hz = std::max(last_low_hz, low_hz);

    for (std::size_t i = 6; i < fields.size(); ++i) {
        double db;
        try {
            db = std::stod(fields[i]);
        } catch (...) {
            continue;
        }
        const int mhz = static_cast<int>(std::round(
            (low_hz + static_cast<std::int64_t>(i - 6) * bin_width_hz) / 1e6));
        const std::string band = bandForMhz(mhz);
        if (band.empty()) continue;
        auto& pw = sweep_[band];
        if (pw[mhz] < db) pw[mhz] = db;
    }
}

} // namespace drone
