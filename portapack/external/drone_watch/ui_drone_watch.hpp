#ifndef __UI_DRONE_WATCH_HPP__
#define __UI_DRONE_WATCH_HPP__

#include "message.hpp"
#include "receiver_model.hpp"
#include "ui.hpp"
#include "ui_rssi.hpp"
#include "ui_navigation.hpp"

namespace ui::external_app::drone_watch {

class DroneWatchView : public View {
   public:
    explicit DroneWatchView(NavigationView& nav);
    ~DroneWatchView();

    void focus() override;
    std::string title() const override { return "Drone Watch"; }

   private:
    static constexpr rf::Frequency kStepHz = 5'000'000;
    static constexpr uint8_t kFramesPerStep = 12;

    void on_frame_sync();
    void select_band(uint8_t index);
    void set_scan(bool enabled);
    void finish_sweep();
    void retune();
    void mark_heading();

    NavigationView& nav_;
    uint8_t band_index_{0};
    bool scanning_{false};
    bool sweep_complete_{false};
    uint8_t frame_count_{0};
    rf::Frequency frequency_{2'400'000'000ULL};
    rf::Frequency peak_frequency_{0};
    uint8_t sweep_peak_{0};
    rf::Frequency completed_frequency_{0};
    uint8_t completed_peak_{0};
    uint8_t best_level_{0};
    int32_t best_heading_{-1};

    Text text_band_{{UI_POS_X(0), UI_POS_Y(0), UI_POS_WIDTH(30), UI_POS_HEIGHT(1)}, "Band: 2.4 GHz"};
    Text text_frequency_{{UI_POS_X(0), UI_POS_Y(1), UI_POS_WIDTH(30), UI_POS_HEIGHT(1)}, "Frequency: --"};
    Text text_peak_{{UI_POS_X(0), UI_POS_Y(2), UI_POS_WIDTH(30), UI_POS_HEIGHT(1)}, "Sweep peak: --"};
    Text text_best_{{UI_POS_X(0), UI_POS_Y(3), UI_POS_WIDTH(30), UI_POS_HEIGHT(1)}, "Best heading: --"};
    Text text_status_{{UI_POS_X(0), UI_POS_Y(4), UI_POS_WIDTH(30), UI_POS_HEIGHT(1)}, "Stopped"};
    Text text_heading_{{UI_POS_X(0), UI_POS_Y(5), UI_POS_WIDTH(10), UI_POS_HEIGHT(1)}, "Heading:"};

    NumberField field_heading_{{UI_POS_X(10), UI_POS_Y(5)}, 3, {0, 359}, 5, '0'};
    Button button_band_{{UI_POS_X(0), UI_POS_Y(7), UI_POS_WIDTH(9), UI_POS_HEIGHT(2)}, "BAND"};
    Button button_scan_{{UI_POS_X(10), UI_POS_Y(7), UI_POS_WIDTH(9), UI_POS_HEIGHT(2)}, "START"};
    Button button_mark_{{UI_POS_X(20), UI_POS_Y(7), UI_POS_WIDTH(9), UI_POS_HEIGHT(2)}, "MARK"};
    RSSI rssi_{{UI_POS_X(0), UI_POS_Y(10), UI_POS_WIDTH(30), UI_POS_HEIGHT(1)}};

    MessageHandlerRegistration message_handler_frame_sync{
        Message::ID::DisplayFrameSync,
        [this](const Message* const) { on_frame_sync(); }};
};

}  // namespace ui::external_app::drone_watch

#endif
