#include "app/MainWindow.h"

#include <QApplication>

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    app.setApplicationName("Drone Radar");
    drone::MainWindow window;
    window.show();
    return app.exec();
}
