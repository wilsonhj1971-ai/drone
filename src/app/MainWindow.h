#pragma once

#include "core/RfProcessor.h"
#include "core/State.h"

#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QProcess>
#include <QSlider>
#include <QTableWidget>
#include <QTimer>

namespace drone {

class RadarWidget : public QWidget {
    Q_OBJECT
public:
    explicit RadarWidget(const RfProcessor& processor, QWidget* parent = nullptr);

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    const RfProcessor& processor_;
};

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    MainWindow();

private slots:
    void refresh();
    void startHackRf();
    void readHackRf();
    void relearn();

private:
    State state_;
    RfProcessor processor_;
    QTimer timer_;
    QProcess hackrf_;
    QLabel banner_;
    QLabel status_;
    QTableWidget targets_;
    QLineEdit latitude_;
    QLineEdit longitude_;
    QSlider heading_;
    RadarWidget radar_;

    void setupUi();
};

} // namespace drone
