#include "ui.hpp"
#include "ui_drone_watch.hpp"
#include "ui_navigation.hpp"
#include "external_app.hpp"

namespace ui::external_app::drone_watch {
void initialize_app(ui::NavigationView& nav) {
    nav.push<DroneWatchView>();
}
}  // namespace ui::external_app::drone_watch

extern "C" {
__attribute__((section(".external_app.app_drone_watch.application_information"), used)) application_information_t _application_information_drone_watch = {
    /*.memory_location = */ (uint8_t*)0x00000000,
    /*.externalAppEntry = */ ui::external_app::drone_watch::initialize_app,
    /*.header_version = */ CURRENT_HEADER_VERSION,
    /*.app_version = */ VERSION_MD5,
    /*.app_name = */ "Drone Watch",
    /*.bitmap_data = */ {
        0x00, 0x00, 0xF0, 0x0F, 0x18, 0x18, 0x0C, 0x30,
        0x06, 0x60, 0x03, 0xC0, 0x03, 0xC0, 0x06, 0x60,
        0x0C, 0x30, 0x18, 0x18, 0xF0, 0x0F, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    },
    /*.icon_color = */ ui::Color::green().v,
    /*.menu_location = */ app_location_t::RX,
    /*.desired_menu_position = */ -1,
    /*.m4_app_tag = portapack::spi_flash::image_tag_signal_hunter */ {'H', 'U', 'N', 'T'},
    /*.m4_app_offset = */ 0x00000000,
};
}
