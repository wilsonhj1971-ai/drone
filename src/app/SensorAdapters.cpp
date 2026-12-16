#include "app/SensorAdapters.h"

#include "core/RemoteId.h"

#include <QTcpSocket>
#include <QBluetoothUuid>

namespace drone {

RouterSensor::RouterSensor(State* state, QObject* parent)
    : QObject(parent), state_(state) {
    connect(&server_, &QTcpServer::newConnection, this, [this]() {
        while (QTcpServer* s = &server_) {
            auto socket = s->nextPendingConnection();
            if (!socket) break;
            state_->setStatus("ROUTER",
                              QString("connected %1").arg(socket->peerAddress().toString()).toStdString());
            connect(socket, &QTcpSocket::readyRead, this, [this, socket]() {
                static QByteArray pending;
                pending.append(socket->readAll());
                while (pending.size() >= 24) {
                    std::uint32_t magic = pending[0] |
                        (static_cast<std::uint32_t>(static_cast<std::uint8_t>(pending[1])) << 8) |
                        (static_cast<std::uint32_t>(static_cast<std::uint8_t>(pending[2])) << 16) |
                        (static_cast<std::uint32_t>(static_cast<std::uint8_t>(pending[3])) << 24);
                    (void)magic;
                    const unsigned char* p = reinterpret_cast<const unsigned char*>(pending.constData());
                    std::uint32_t link = p[20] | (p[21] << 8) | (p[22] << 16) | (p[23] << 24);
                    if (link != 127) {
                        socket->disconnectFromHost();
                        pending.clear();
                        break;
                    }
                    pending.remove(0, 24);
                    while (pending.size() >= 16) {
                        const auto* r = reinterpret_cast<const unsigned char*>(pending.constData());
                        std::uint32_t included = r[8] | (r[9] << 8) |
                                                 (r[10] << 16) | (r[11] << 24);
                        pending.remove(0, 16);
                        if (pending.size() < static_cast<int>(included)) {
                            pending.clear();
                            break;
                        }
                        std::vector<std::uint8_t> frame(
                            reinterpret_cast<const std::uint8_t*>(pending.constData()),
                            reinterpret_cast<const std::uint8_t*>(pending.constData()) + included);
                        pending.remove(0, static_cast<int>(included));

                        const auto radiotap = parseRadiotap(frame);
                        if (!radiotap.header_length || frame.size() < radiotap.header_length + 36) continue;
                        std::vector<std::uint8_t> dot11(
                            frame.begin() + static_cast<long>(radiotap.header_length), frame.end());
                        const auto remote = parseBeaconRemoteId(dot11);
                        if (remote) {
                            state_->registerTarget("ROUTER", remote->first, radiotap.rssi_dbm,
                                                   RemoteIdParser::parsePack(remote->second));
                        }
                    }
                    break;
                }
            });
            connect(socket, &QTcpSocket::disconnected, socket, &QObject::deleteLater);
        }
    });
}

bool RouterSensor::listen(quint16 port) {
    if (!server_.listen(QHostAddress::Any, port)) {
        state_->setStatus("ROUTER", "ERROR: " + server_.errorString().toStdString());
        return false;
    }
    state_->setStatus("ROUTER", "waiting on TCP " + std::to_string(port));
    return true;
}

BleSensor::BleSensor(State* state, QObject* parent)
    : QObject(parent), state_(state), discovery_(this) {
    connect(&discovery_, &QBluetoothDeviceDiscoveryAgent::deviceDiscovered,
            this, [this](const QBluetoothDeviceInfo& device) {
        const auto astm = QBluetoothUuid(QStringLiteral(
            "0000fffa-0000-1000-8000-00805f9b34fb"));
        const QByteArray payload = device.serviceData(astm);
        if (payload.size() > 2 &&
            static_cast<std::uint8_t>(payload[0]) == 0x0d) {
            std::vector<std::uint8_t> data(
                reinterpret_cast<const std::uint8_t*>(payload.constData()) + 2,
                reinterpret_cast<const std::uint8_t*>(payload.constData()) + payload.size());
            state_->registerTarget(
                "BLE",
                device.address().toString().toStdString(),
                device.rssi(),
                RemoteIdParser::parsePack(data));
        }
    });
    connect(&discovery_, &QBluetoothDeviceDiscoveryAgent::errorOccurred,
            this, [this](QBluetoothDeviceDiscoveryAgent::Error error) {
        state_->setStatus("BLE", "ERROR: " +
                          std::to_string(static_cast<int>(error)));
    });
}

void BleSensor::start() {
    state_->setStatus("BLE", "scanning");
    discovery_.start();
}

void BleSensor::stop() {
    discovery_.stop();
}

} // namespace drone
