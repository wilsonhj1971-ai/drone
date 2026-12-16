#pragma once

#include "core/State.h"

#include <QObject>
#include <QTcpServer>
#include <QBluetoothDeviceDiscoveryAgent>

namespace drone {

class RouterSensor : public QObject {
    Q_OBJECT
public:
    explicit RouterSensor(State* state, QObject* parent = nullptr);
    bool listen(quint16 port);

private:
    State* state_;
    QTcpServer server_;
};

class BleSensor : public QObject {
    Q_OBJECT
public:
    explicit BleSensor(State* state, QObject* parent = nullptr);
    void start();
    void stop();

private:
    State* state_;
    QBluetoothDeviceDiscoveryAgent discovery_;
};

} // namespace drone
