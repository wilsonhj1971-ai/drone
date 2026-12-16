#include "app/MainWindow.h"

#include "app/SensorAdapters.h"

#include <QApplication>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QPushButton>
#include <QPainter>
#include <QStandardPaths>
#include <QVBoxLayout>

#include <cmath>

namespace drone {

RadarWidget::RadarWidget(const RfProcessor& processor, QWidget* parent)
    : QWidget(parent), processor_(processor) {
    setMinimumSize(320, 320);
}

void RadarWidget::paintEvent(QPaintEvent*) {
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.fillRect(rect(), QColor("#0B0F19"));

    const double size = std::min(width(), height());
    const QPointF center(width() / 2.0, height() / 2.0);
    const double radius = size / 2.0 - 30.0;
    painter.setPen(QPen(QColor("#1F2937"), 1));
    for (double fraction : {1.0 / 3.0, 2.0 / 3.0, 1.0}) {
        painter.drawEllipse(center, radius * fraction, radius * fraction);
    }
    painter.setPen(QPen(QColor("#9CA3AF"), 1));
    painter.drawText(QPointF(12, 18), "RF ACTIVITY");

    int index = 0;
    const auto bands = processor_.bands();
    for (const auto& band : bands) {
        const BandState state = processor_.bandState(band.name);
        const double angle = -90.0 + index * 360.0 / std::max<std::size_t>(1, bands.size());
        const double radians = angle * M_PI / 180.0;
        const double bar = std::min(state.delta_db, 40.0) / 40.0 * radius;
        QPointF end(center.x() + bar * std::cos(radians),
                    center.y() + bar * std::sin(radians));
        painter.setPen(QPen(state.alert ? QColor("#EF4444") : QColor("#06B6D4"), 7));
        painter.drawLine(center, end);
        painter.setPen(QPen(QColor("#9CA3AF"), 1));
        painter.drawText(QRectF(end.x() - 45, end.y() - 15, 90, 30),
                         Qt::AlignCenter, QString::fromStdString(band.name));
        ++index;
    }
}

MainWindow::MainWindow()
    : QMainWindow(), radar_(processor_) {
    setupUi();

    timer_.setInterval(500);
    connect(&timer_, &QTimer::timeout, this, &MainWindow::refresh);
    timer_.start();

    connect(&hackrf_, &QProcess::readyReadStandardOutput,
            this, &MainWindow::readHackRf);
    connect(&hackrf_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError) {
        state_.setStatus("HACKRF", "ERROR: hackrf_sweep could not start");
    });
    connect(&hackrf_, &QProcess::finished, this, [this](int, QProcess::ExitStatus) {
        state_.setStatus("HACKRF", "STOPPED (process exited)");
    });

    auto* ble = new BleSensor(&state_, this);
    state_.setStatus("WIFI", "off (configure Npcap/WinPcap capture separately)");
    ble->start();
    auto* router = new RouterSensor(&state_, this);
    router->listen(9000);
    startHackRf();
}

void MainWindow::setupUi() {
    setWindowTitle("DRONE EARLY WARNING");
    resize(980, 820);
    QWidget* central = new QWidget(this);
    central->setStyleSheet("background:#0B0F19;color:#FFFFFF;");
    setCentralWidget(central);

    auto* layout = new QVBoxLayout(central);
    banner_.setAlignment(Qt::AlignCenter);
    banner_.setStyleSheet("color:#10B981;font-size:22px;font-weight:bold;");
    banner_.setText("NO DETECTION");
    layout->addWidget(&banner_);

    QLabel* warning = new QLabel(
        "Remote ID + RF activity only. No bearing/range is shown. "
        "Silence does not guarantee safety.");
    warning->setAlignment(Qt::AlignCenter);
    warning->setStyleSheet("color:#9CA3AF;font-size:10px;");
    layout->addWidget(warning);

    status_.setStyleSheet("color:#FFFFFF;font-family:monospace;");
    status_.setAlignment(Qt::AlignCenter);
    layout->addWidget(&status_);

    targets_.setColumnCount(5);
    targets_.setHorizontalHeaderLabels({"Source", "ID", "Info", "RSSI", "Age"});
    targets_.setSelectionBehavior(QAbstractItemView::SelectRows);
    targets_.setEditTriggers(QAbstractItemView::NoEditTriggers);
    targets_.setMinimumHeight(180);
    layout->addWidget(&targets_);

    auto* controls = new QHBoxLayout();
    controls->addWidget(new QLabel("OWN LAT"));
    latitude_.setMaximumWidth(100);
    controls->addWidget(&latitude_);
    controls->addWidget(new QLabel("LON"));
    longitude_.setMaximumWidth(100);
    controls->addWidget(&longitude_);
    QPushButton* setPosition = new QPushButton("SET");
    controls->addWidget(setPosition);
    layout->addLayout(controls);
    connect(setPosition, &QPushButton::clicked, this, [this]() {
        bool latOk = false, lonOk = false;
        const double lat = latitude_.text().toDouble(&latOk);
        const double lon = longitude_.text().toDouble(&lonOk);
        if (latOk && lonOk && lat >= -90 && lat <= 90 && lon >= -180 && lon <= 180) {
            state_.setOwnPosition(std::make_pair(lat, lon));
        } else {
            state_.setOwnPosition(std::nullopt);
        }
    });

    auto* headingRow = new QHBoxLayout();
    headingRow->addWidget(new QLabel("ANTENNA HEADING"));
    heading_.setOrientation(Qt::Horizontal);
    heading_.setRange(0, 359);
    headingRow->addWidget(&heading_);
    connect(&heading_, &QSlider::valueChanged, this, [this](int value) {
        state_.setHeading(value);
    });
    layout->addLayout(headingRow);

    layout->addWidget(&radar_);

    QPushButton* relearnButton =
        new QPushButton("RE-LEARN RF BASELINE (area must be drone-free)");
    layout->addWidget(relearnButton);
    connect(relearnButton, &QPushButton::clicked, this, &MainWindow::relearn);
}

void MainWindow::startHackRf() {
    hackrf_.setProcessChannelMode(QProcess::SeparateChannels);
    const QString executable = QStandardPaths::findExecutable("hackrf_sweep");
    if (executable.isEmpty()) {
        state_.setStatus("HACKRF", "NOT FOUND (hackrf_sweep not on PATH)");
        return;
    }
    QStringList arguments;
    arguments << "-w" << "1000000" << "-l" << "32" << "-g" << "30";
    for (const auto& band : processor_.bands()) {
        arguments << "-f"
                  << QString("%1:%2")
                         .arg(static_cast<long long>(band.low_mhz))
                         .arg(static_cast<long long>(band.high_mhz));
    }
    state_.setStatus("HACKRF", "learning baseline");
    hackrf_.start(executable, arguments);
}

void MainWindow::readHackRf() {
    while (hackrf_.canReadLine()) {
        const QString line = QString::fromUtf8(hackrf_.readLine()).trimmed();
        processor_.processSweepLine(line.toStdString());
    }
    radar_.update();
}

void MainWindow::relearn() {
    processor_.relearn();
    state_.setStatus("HACKRF", "learning baseline");
}

void MainWindow::refresh() {
    const auto targets = state_.targets(std::chrono::seconds(30));
    targets_.setRowCount(static_cast<int>(targets.size()));
    for (int row = 0; row < static_cast<int>(targets.size()); ++row) {
        const auto& target = targets[row];
        QStringList values{
            QString::fromStdString(target.source),
            QString::fromStdString(target.address),
            QString::fromStdString(target.info.uid.value_or("(partial data)")),
            target.rssi_dbm ? QString("%1 dBm").arg(*target.rssi_dbm) : "n/a",
            "live",
        };
        for (int column = 0; column < values.size(); ++column) {
            targets_.setItem(row, column, new QTableWidgetItem(values[column]));
        }
    }

    QStringList statusParts;
    for (const auto& [sensor, text] : state_.statuses()) {
        statusParts << QString("%1: %2")
                           .arg(QString::fromStdString(sensor),
                                QString::fromStdString(text));
    }
    status_.setText(statusParts.join("   "));

    bool detected = !targets.empty();
    for (const auto& band : processor_.bands()) {
        detected |= processor_.bandState(band.name).alert;
    }
    if (detected) {
        banner_.setText("WARNING");
        banner_.setStyleSheet("color:#EF4444;font-size:22px;font-weight:bold;");
    } else {
        banner_.setText("NO DETECTION");
        banner_.setStyleSheet("color:#10B981;font-size:22px;font-weight:bold;");
    }
    radar_.update();
}

} // namespace drone
