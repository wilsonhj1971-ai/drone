#include "ui_drone_watch.hpp"

#include "baseband_api.hpp"
#include "portapack.hpp"
#include "string_format.hpp"

#include <cstdint>

using namespace portapack;

namespace ui::external_app::drone_watch {

DroneWatchView::DroneWatchView(NavigationView& nav)
    : nav_{nav} {
    add_children({&text_band_,
                  &text_frequency_,
                  &text_peak_,
                  &text_best_,
                  &text_status_,
                  &text_heading_,
                  &field_heading_,
                  &button_band_,
                  &button_scan_,
                  &button_mark_,
                  &rssi_});

    field_heading_.set_value(0);
    button_band_.on_select = [this](Button&) {
        select_band((band_index_ + 1) % 2);
    };
    button_scan_.on_select = [this](Button&) {
        set_scan(!scanning_);
    };
    button_mark_.on_select = [this](Button&) {
        mark_heading();
    };

    baseband::run_image(portapack::spi_flash::image_tag_signal_hunter);
    baseband::set_hunter_config(0xffffffffu, 1000, true);
    receiver_model.set_baseband_bandwidth(1'750'000);
    receiver_model.set_sampling_rate(2'000'000);
    receiver_model.set_target_frequency(frequency_);
    receiver_model.enable();
    retune();
}

DroneWatchView::~DroneWatchView() {
    set_scan(false);
    baseband::set_hunter_config(0xffffffffu, 1000, false);
    receiver_model.disable();
    baseband::shutdown();
}

void DroneWatchView::focus() {
    button_scan_.focus();
}

void DroneWatchView::select_band(uint8_t index) {
    band_index_ = index;
    frequency_ = band_index_ == 0 ? 2'400'000'000ULL : 5'650'000'000ULL;
    sweep_peak_ = 0;
    completed_peak_ = 0;
    peak_frequency_ = frequency_;
    sweep_complete_ = false;
    text_band_.set(band_index_ == 0 ? "Band: 2.4 GHz" : "Band: 5.8 GHz");
    retune();
}

void DroneWatchView::set_scan(bool enabled) {
    scanning_ = enabled;
    sweep_complete_ = false;
    frame_count_ = 0;
    baseband::set_hunter_config(0xffffffffu, 1000, scanning_);
    button_scan_.set_text(scanning_ ? "STOP" : "START");
    text_status_.set(scanning_ ? "Scanning; turn Yagi slowly" : "Stopped");
    if (scanning_) {
        sweep_peak_ = 0;
        frequency_ = band_index_ == 0 ? 2'400'000'000ULL : 5'650'000'000ULL;
        retune();
    }
}

void DroneWatchView::retune() {
    receiver_model.set_target_frequency(frequency_);
    text_frequency_.set("Frequency: " + to_string_short_freq(frequency_));
}

void DroneWatchView::on_frame_sync() {
    if (!scanning_) return;
    if (++frame_count_ < kFramesPerStep) return;
    frame_count_ = 0;

    const uint8_t level = rssi_.get_avg();
    if (level > sweep_peak_) {
        sweep_peak_ = level;
        peak_frequency_ = frequency_;
    }

    const rf::Frequency stop = band_index_ == 0
                                   ? 2'500'000'000ULL
                                   : 5'950'000'000ULL;
    if (frequency_ + kStepHz > stop) {
        finish_sweep();
        frequency_ = band_index_ == 0 ? 2'400'000'000ULL : 5'650'000'000ULL;
    } else {
        frequency_ += kStepHz;
    }
    retune();
}

void DroneWatchView::finish_sweep() {
    sweep_complete_ = true;
    completed_frequency_ = peak_frequency_;
    completed_peak_ = sweep_peak_;
    text_peak_.set("Peak: " + to_string_short_freq(completed_frequency_) +
                   "  relative RSSI " + to_string_dec_uint(completed_peak_));
    scanning_ = false;
    baseband::set_hunter_config(0xffffffffu, 1000, false);
    button_scan_.set_text("START");
    text_status_.set("Sweep stopped; enter heading and MARK");
    sweep_peak_ = 0;
}

void DroneWatchView::mark_heading() {
    if (!sweep_complete_) {
        text_status_.set("Wait for a complete sweep before MARK");
        return;
    }
    if (best_heading_ < 0 || completed_peak_ > best_level_) {
        best_level_ = completed_peak_;
        best_heading_ = field_heading_.value();
        text_best_.set("Best heading: " + to_string_dec_int(best_heading_) +
                       " deg, level " + to_string_dec_uint(best_level_));
    }
    text_status_.set("Marked; rotate, enter heading, then START");
}

}  // namespace ui::external_app::drone_watch
