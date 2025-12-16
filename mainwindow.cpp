#include "mainwindow.h"
#include "ui_mainwindow.h"
#include <QDebug>
#include "imu_udp.h"
#include <QRegularExpression>  // Add this at the top
#include <QFileDialog>
#include <QScreen>
#include <QGuiApplication>
#include <QBoxLayout>
#include <QSizePolicy>
#include <QPushButton>
#include <QSlider>
#include <QSpinBox>
#include <QComboBox>
#include <cmath>
#include <QDateTime>

// Global pointer used by the Qt message handler to mirror console output into the UI.
static MainWindow* g_mainWindow_for_qt_handler = nullptr;

// Simple Qt message handler that mirrors Qt log messages to stdout and the main window QTextEdit.
// Installed via qInstallMessageHandler in MainWindow constructor.
static void qtMessageHandler(QtMsgType type, const QMessageLogContext &context, const QString &msg) {
    Q_UNUSED(context);
    QString prefix;
    switch (type) {
        case QtDebugMsg: prefix = "DEBUG"; break;
        case QtWarningMsg: prefix = "WARN"; break;
        case QtCriticalMsg: prefix = "CRIT"; break;
        case QtFatalMsg: prefix = "FATAL"; break;
        default: prefix = "LOG"; break;
    }
    QString out = QString("[%1] %2").arg(prefix, msg);

    // Mirror to main window textEdit on the GUI thread if available
    if (g_mainWindow_for_qt_handler) {
        QMetaObject::invokeMethod(g_mainWindow_for_qt_handler, "appendLog",
                                  Qt::QueuedConnection, Q_ARG(QString, out));
    }

    // Also print to stdout so console still receives messages.
    QByteArray local = out.toLocal8Bit();
    fprintf(stdout, "%s\n", local.constData());
    fflush(stdout);
}

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent), ui(new Ui::MainWindow), m_imuFilter(0.01)
{
    ui->setupUi(this);

    // Install global Qt message handler to mirror console output into the UI textEdit.
    // Set global pointer used by the handler so it can enqueue UI updates.
    g_mainWindow_for_qt_handler = this;
    qInstallMessageHandler(qtMessageHandler);

    // Try to find a SonarView if the .ui promoted the widget
    m_sonarView = findChild<SonarView*>("sonarView");

    if (!m_sonarView) {
        // If not promoted, find the QOpenGLWidget placeholder in the UI and replace it
        QWidget *orig = ui->centralwidget->findChild<QWidget*>("sonarView");
        if (orig) {
            QWidget *parentWidget = orig->parentWidget();
            QLayout *layout = parentWidget ? parentWidget->layout() : nullptr;
            int insertIndex = -1;
            if (layout) insertIndex = layout->indexOf(orig);

            // remove original widget from layout and delete it
            if (layout) layout->removeWidget(orig);
            orig->hide();
            orig->deleteLater();

            // create our SonarView and insert at the same place
            m_sonarView = new SonarView(parentWidget);
            m_sonarView->setObjectName("sonarView");

            // QLayout doesn't provide insertWidget; cast to QBoxLayout when possible.
            QBoxLayout *box = qobject_cast<QBoxLayout*>(layout);
            if (box && insertIndex >= 0) {
                box->insertWidget(insertIndex, m_sonarView);
                box->setStretch(insertIndex, 1);
            } else if (layout) {
                // fallback to appending to whatever layout exists
                layout->addWidget(m_sonarView);
                // try to set stretch if it's a box
                QBoxLayout *box2 = qobject_cast<QBoxLayout*>(layout);
                int idx = layout->indexOf(m_sonarView);
                if (box2 && idx >= 0) box2->setStretch(idx, 1);
            } else if (parentWidget) {
                m_sonarView->setParent(parentWidget);
                m_sonarView->setGeometry(orig->geometry());
            } else {
                // fallback: set as central widget (rare)
                m_sonarView = new SonarView(this);
                setCentralWidget(m_sonarView);
            }
        } else {
            // ultimate fallback: create and set as central
            m_sonarView = new SonarView(this);
            setCentralWidget(m_sonarView);
        }
    }

    // Ensure the SonarView is visible, fills the placeholder and log geometry for debugging.
    if (m_sonarView) {
        m_sonarView->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        m_sonarView->setMinimumSize(200, 200);
        m_sonarView->show();
        m_sonarView->raise();

        QWidget *pw = qobject_cast<QWidget*>(m_sonarView->parentWidget());
        if (pw) {
            pw->updateGeometry();
            pw->adjustSize();
        }

        qDebug() << "SonarView geometry" << m_sonarView->geometry()
                 << "parent" << (m_sonarView->parent() ? m_sonarView->parent()->objectName() : QString("null"))
                 << "visible" << m_sonarView->isVisible();
    }

    // Setup external window on second monitor if available
    QList<QScreen*> screens = QGuiApplication::screens();
    if (screens.size() > 1) {
        // Auto-start external window if 2nd monitor exists
        on_toggleExternalWindowButton_clicked(true);
        
        // Update button state
        QPushButton* btn = findChild<QPushButton*>("toggleExternalWindowButton");
        if (btn) btn->setChecked(true);
    } else {
        // Disable button if no 2nd monitor
        QPushButton* btn = findChild<QPushButton*>("toggleExternalWindowButton");
        if (btn) btn->setEnabled(false);
    }

    // ========================================================================
    // UI Reorganization: Split controls into two rows
    // Row 1: Main controls (Dir, Ext Window, Play, PointCloud Toggle)
    // Row 2: 3D Settings (Render Mode, Brightness, Frames, Size, Camera Mode) - Hidden by default
    // ========================================================================

    // Create a container for the second row of controls
    QWidget* settingsContainer = new QWidget(this);
    QHBoxLayout* settingsLayout = new QHBoxLayout(settingsContainer);
    settingsLayout->setContentsMargins(0, 0, 0, 0);
    
    // Find the main vertical layout to insert the settings row
    // In ui_mainwindow.h, centralwidget has a verticalLayout.
    // We want to insert settingsContainer AFTER controlsLayout (index 0) and BEFORE sonarView.
    if (ui->verticalLayout) {
        ui->verticalLayout->insertWidget(1, settingsContainer);
    }
    
    // Move widgets from controlsLayout (Row 1) to settingsLayout (Row 2)
    // We need to find them by name or pointer.
    
    auto moveWidgetToSettings = [&](const QString& name) {
        QWidget* w = findChild<QWidget*>(name);
        if (w && ui->controlsLayout) {
            ui->controlsLayout->removeWidget(w);
            settingsLayout->addWidget(w);
        }
    };
    
    // Reorder: Render, Orbit/Look Around, Frames, Brightness, Size
    moveWidgetToSettings("renderModeLabel");
    moveWidgetToSettings("renderModeCombo");
    
    // Add Camera Mode Combo Box to Row 2
    QComboBox* camModeCombo = new QComboBox(this);
    camModeCombo->addItem("Orbit Object");
    camModeCombo->addItem("Look Around");
    camModeCombo->setToolTip("Select Camera Mode: Orbit around object vs Look around from center");
    settingsLayout->addWidget(camModeCombo);
    
    moveWidgetToSettings("frameHistoryLabel");
    moveWidgetToSettings("frameHistorySpinBox");
    moveWidgetToSettings("brightnessLabel");
    moveWidgetToSettings("brightnessSlider");
    moveWidgetToSettings("objectScaleLabel");
    moveWidgetToSettings("objectScaleSlider");
    
    // Add a spacer to push everything to the left in Row 2
    settingsLayout->addStretch();

    // Initially hide the settings row
    settingsContainer->setVisible(false);

    // Connect Camera Mode
    connect(camModeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int index){
        SonarView::CameraMode mode = (index == 0) ? SonarView::ORBIT_OBJECT : SonarView::LOOK_AROUND;
        if (m_sonarView) m_sonarView->setCameraMode(mode);
        if (m_externalSonarView) m_externalSonarView->setCameraMode(mode);
    });

    // Connect UI pointCloudToggle
    QPushButton* pointCloudToggle = findChild<QPushButton*>("pointCloudToggle");
    if (pointCloudToggle) {
        connect(pointCloudToggle, &QPushButton::toggled, this, [this, settingsContainer](bool checked){
            // Toggle visibility of settings row
            settingsContainer->setVisible(checked);
            
            // Main view
            if (m_sonarView) {
                m_sonarView->clearAccumulatedCloud();
                m_sonarView->setShowPointCloud(checked);
                if (checked) {
                    std::vector<PointCloudBuilder::Point> cloud;
                    QSlider* brightnessSlider = findChild<QSlider*>("brightnessSlider");
                    uint8_t threshold = brightnessSlider ? brightnessSlider->value() : 80;
                    m_sonarView->buildPointCloudForFrame(m_frameIndex, cloud, threshold, 1, 0.0f);
                    m_sonarView->update();
                } else {
                    m_sonarView->update();
                }
            }
            // External view
            if (m_externalSonarView) {
                m_externalSonarView->clearAccumulatedCloud();
                m_externalSonarView->setShowPointCloud(checked);
                if (checked) {
                    std::vector<PointCloudBuilder::Point> cloud;
                    QSlider* brightnessSlider = findChild<QSlider*>("brightnessSlider");
                    uint8_t threshold = brightnessSlider ? brightnessSlider->value() : 80;
                    m_externalSonarView->buildPointCloudForFrame(m_frameIndex, cloud, threshold, 1, 0.0f);
                    m_externalSonarView->update();
                } else {
                    m_externalSonarView->update();
                }
            }
        });
    }
    
    // Connect brightness slider to SonarView
    QSlider* brightnessSlider = findChild<QSlider*>("brightnessSlider");
    if (brightnessSlider) {
        connect(brightnessSlider, &QSlider::valueChanged, this, [this](int value){
            uint8_t val = static_cast<uint8_t>(value);
            if (m_sonarView) {
                m_sonarView->setBrightnessThreshold(val);
                if (m_sonarView->showPointCloud()) {
                    m_sonarView->clearAccumulatedCloud();
                    std::vector<PointCloudBuilder::Point> cloud;
                    m_sonarView->buildPointCloudForFrame(m_frameIndex, cloud, val, 1, 0.0f);
                    m_sonarView->update();
                }
            }
            if (m_externalSonarView) {
                m_externalSonarView->setBrightnessThreshold(val);
                if (m_externalSonarView->showPointCloud()) {
                    m_externalSonarView->clearAccumulatedCloud();
                    std::vector<PointCloudBuilder::Point> cloud;
                    m_externalSonarView->buildPointCloudForFrame(m_frameIndex, cloud, val, 1, 0.0f);
                    m_externalSonarView->update();
                }
            }
        });
    }
    
    // Connect frame history spinner to SonarView
    QSpinBox* frameHistorySpinBox = findChild<QSpinBox*>("frameHistorySpinBox");
    if (frameHistorySpinBox) {
        connect(frameHistorySpinBox, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int value){
            if (m_sonarView) {
                m_sonarView->setFrameHistoryLimit(value);
                m_sonarView->update();
            }
            if (m_externalSonarView) {
                m_externalSonarView->setFrameHistoryLimit(value);
                m_externalSonarView->update();
            }
        });
    }
    
    // Connect render mode combo box to SonarView
    QComboBox* renderModeCombo = findChild<QComboBox*>("renderModeCombo");
    if (renderModeCombo) {
        connect(renderModeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
                this, [this, renderModeCombo](int index){
            auto mode = static_cast<SonarView::RenderMode>(index);
            if (m_sonarView) {
                m_sonarView->setRenderMode(mode);
                m_sonarView->update();
            }
            if (m_externalSonarView) {
                m_externalSonarView->setRenderMode(mode);
                m_externalSonarView->update();
            }

            // brightness and size visibility: only when CUBES selected
            bool showExtra = (index == static_cast<int>(SonarView::CUBES));
            QWidget* brightnessLabel = findChild<QWidget*>("brightnessLabel");
            QWidget* brightnessSlider = findChild<QWidget*>("brightnessSlider");
            QWidget* objectSizeLabel = findChild<QWidget*>("objectScaleLabel");
            QWidget* objectSizeSlider = findChild<QWidget*>("objectScaleSlider");
            if (brightnessLabel) brightnessLabel->setVisible(showExtra);
            if (brightnessSlider) brightnessSlider->setVisible(showExtra);
            if (objectSizeLabel) objectSizeLabel->setVisible(showExtra);
            if (objectSizeSlider) objectSizeSlider->setVisible(showExtra);
        });

        // Set initial visibility according to current selection
        int initIdx = renderModeCombo->currentIndex();
        bool initShow = (initIdx == static_cast<int>(SonarView::CUBES));
        QWidget* brightnessLabelW = findChild<QWidget*>("brightnessLabel");
        QWidget* brightnessSliderW = findChild<QWidget*>("brightnessSlider");
        QWidget* objectSizeLabelW = findChild<QWidget*>("objectScaleLabel");
        QWidget* objectSizeSliderW = findChild<QWidget*>("objectScaleSlider");
        if (brightnessLabelW) brightnessLabelW->setVisible(initShow);
        if (brightnessSliderW) brightnessSliderW->setVisible(initShow);
        if (objectSizeLabelW) objectSizeLabelW->setVisible(initShow);
        if (objectSizeSliderW) objectSizeSliderW->setVisible(initShow);
    }
    
    // Connect object scale slider to SonarView
    QSlider* objectScaleSlider = findChild<QSlider*>("objectScaleSlider");
    if (objectScaleSlider) {
        connect(objectScaleSlider, &QSlider::valueChanged, this, [this](int value){
            float scale = value / 1000.0f;
            if (m_sonarView) m_sonarView->setObjectScale(scale);
            if (m_externalSonarView) m_externalSonarView->setObjectScale(scale);
        });
    }

    imuReceiver = new IMUReceiver(this);
    if (!imuReceiver->start(9999)) {
        qDebug() << "IMUReceiver failed to start on port 9999";
    } else {
        connect(imuReceiver, &IMUReceiver::sampleReceived,
                this, &MainWindow::imuSampleReceived);
        qDebug() << "IMUReceiver started on UDP port 9999";
    }


    // Statusbar point cloud toggle removed — use the UI button `pointCloudToggle` instead.


    m_timer = new QTimer(this);
    connect(m_timer, &QTimer::timeout, this, &MainWindow::advanceFrame);


    ui->frameSlider->setMinimum(0);
    ui->frameSlider->setMaximum(0);


    // UI slots are auto-connected by ui->setupUi(this) (connectSlotsByName).
    // Manual connects removed to avoid duplicate slot invocations.
    // If explicit connections are needed, re-add them here with Qt::UniqueConnection.

}

MainWindow::~MainWindow()
{
    if (imuReceiver) {
        imuReceiver->stop();
        imuReceiver->deleteLater(); // Schedule deletion
        imuReceiver = nullptr;
    }
    if (m_externalSonarView) {
        delete m_externalSonarView;
        m_externalSonarView = nullptr;
    }
    delete ui;
}

void MainWindow::processPendingDatagrams()
{
    // Legacy handler - IMU data is delivered via IMUReceiver::sampleReceived.
    qDebug() << "processPendingDatagrams called (legacy).";
}

void MainWindow::imuSampleReceived(const AccGyroSample &s)
{
    // Calculate dt in seconds
    double dt = 0.0;
    if (m_lastImuTimestamp > 0 && s.timestamp > m_lastImuTimestamp) {
        // timestamp appears to be microseconds based on diffs of ~2300 for ~430Hz
        dt = (double)(s.timestamp - m_lastImuTimestamp) * 1e-6;
    }
    m_lastImuTimestamp = s.timestamp;

    // If dt is too large (e.g. first sample or gap), clamp it to avoid filter explosion
    if (dt <= 0.0 || dt > 1.0) {
        dt = 0.0023; // assume ~430Hz if unknown
    }

    // Hardcoded Sensor Configuration
    // Based on testing: Inv Acc Z: ON, Inv Gyro Z: ON, Swap Y/Z: ON, Others: OFF
    const bool invAccX = false;
    const bool invAccY = false;
    const bool invAccZ = true;
    const bool invGyroX = false;
    const bool invGyroY = false;
    const bool invGyroZ = true;
    const bool swapYZ = true;

    // Raw values
    double raw_ax = s.accel[0];
    double raw_ay = s.accel[1];
    double raw_az = s.accel[2];
    double raw_gx = s.gyro[0];
    double raw_gy = s.gyro[1];
    double raw_gz = s.gyro[2];

    // Apply Inversions
    if (invAccX) raw_ax = -raw_ax;
    if (invAccY) raw_ay = -raw_ay;
    if (invAccZ) raw_az = -raw_az;
    if (invGyroX) raw_gx = -raw_gx;
    if (invGyroY) raw_gy = -raw_gy;
    if (invGyroZ) raw_gz = -raw_gz;

    // Map sensor axes to filter axes (NED/ENU convention for Madgwick)
    // Standard mapping if Y/Z are swapped (common for phone/module orientation):
    // Sensor Y (Up) -> Filter Z (Up)
    // Sensor Z (Forward) -> Filter Y (Forward)
    // Sensor X (Right) -> Filter X (Right)
    
    double gx, gy, gz, ax, ay, az;

    if (swapYZ) {
        gx = raw_gx;
        gy = raw_gz; // Z -> Y
        gz = raw_gy; // Y -> Z
        
        ax = raw_ax;
        ay = raw_az; // Z -> Y
        az = raw_ay; // Y -> Z
    } else {
        gx = raw_gx;
        gy = raw_gy;
        gz = raw_gz;
        
        ax = raw_ax;
        ay = raw_ay;
        az = raw_az;
    }

    // Gyroscope deadzone: ignore small rotations caused by sensor noise.
    // If the magnitude of the angular rate is below the threshold, zero it out.
    const double GYRO_DEADZONE = 0.2; // rad/s
    double gyroMag = std::sqrt(gx*gx + gy*gy + gz*gz);
    if (gyroMag < GYRO_DEADZONE) {
        gx = gy = gz = 0.0;
    }

    m_imuFilter.update(gx, gy, gz, ax, ay, az, dt);

    // Get orientation quaternion
    auto q = m_imuFilter.getQuaternion();
    // Madgwick returns {w, x, y, z} (Filter frame: Z=Up, X=Right, Y=Forward)
    
    // Convert to OpenGL frame (Y=Up, X=Right, Z=Back)
    // Mapping:
    // Filter X (Right)   -> GL X (Right)
    // Filter Y (Forward) -> GL -Z (Forward is -Z)
    // Filter Z (Up)      -> GL Y (Up)
    //
    // Quaternion components (w, x, y, z) map to (w, x, -z, y) ?
    // Rotation vector v_f = [x, y, z]. v_gl = [x, z, -y].
    // So q_gl components: x->x, y->z, z->-y ? No, wait.
    // If v_gl = [x, z, -y], then q_gl.x = q.x, q_gl.y = q.z, q_gl.z = -q.y
    
    QQuaternion quat(q[0], q[1], q[3], -q[2]);

    // Pass to SonarView
    if (m_sonarView) {
        m_sonarView->setViewRotation(quat);
        // Debug: print quaternion occasionally to verify it's changing, throttled to 1s
        {
            qint64 nowMs = QDateTime::currentMSecsSinceEpoch();
            if (nowMs - m_lastImuConsoleMs >= 1000) {
                qDebug() << "IMU Update -> dt:" << dt << "Quat:" << quat;
                m_lastImuConsoleMs = nowMs;
            }
        }
    }
    if (m_externalSonarView) {
        m_externalSonarView->setViewRotation(quat);
    }

    QString msg = QString("Acc: [%1, %2, %3] Gyro: [%4, %5, %6] ts: %7")
            .arg(s.accel[0], 0, 'f', 6).arg(s.accel[1], 0, 'f', 6).arg(s.accel[2], 0, 'f', 6)
            .arg(s.gyro[0], 0, 'f', 6).arg(s.gyro[1], 0, 'f', 6).arg(s.gyro[2], 0, 'f', 6)
            .arg(s.timestamp);
    // Legacy UI append removed; console output is mirrored to textEdit via qtMessageHandler.
}

void MainWindow::on_selectDirButton_clicked() {
    QString dir = QFileDialog::getExistingDirectory(this, tr("Select Directory"), m_currentDir,
                                                    QFileDialog::ShowDirsOnly | QFileDialog::DontResolveSymlinks | QFileDialog::DontUseNativeDialog);
    if (dir.isEmpty()) return;

    m_currentDir = dir;
    qDebug() << "Selected directory:" << dir;

    loadImages(dir);
    bool trajOk = loadTrajectory(dir);
    if (!trajOk) qDebug() << "No trajectory.txt found or failed to parse in" << dir;
    
    // prepare sonar view
    m_sonarView->loadSequence(m_imageFiles, m_poses);
    if (m_externalSonarView) {
        m_externalSonarView->loadSequence(m_imageFiles, m_poses);
    }

    ui->frameSlider->setMaximum(m_sonarView->frameCount() > 0 ? m_sonarView->frameCount()-1 : 0);
    ui->frameSlider->setValue(0);

    // Force the SonarView to be visible and request a repaint so the image/GL is shown.
    if (m_sonarView) {
        m_sonarView->setVisible(true);
        m_sonarView->show();
        m_sonarView->raise();
        m_sonarView->update();
        m_sonarView->repaint();
    }
    if (m_externalSonarView) {
        m_externalSonarView->update();
        m_externalSonarView->repaint();
    }
}


void MainWindow::loadImages(const QString &folder) {
    QDir d(folder);
    QStringList nameFilters;
    nameFilters << "*.jpg" << "*.jpeg" << "*.png";
    m_imageFiles = d.entryList(nameFilters, QDir::Files, QDir::Name);
    // make absolute
    for (int i = 0; i < m_imageFiles.size(); ++i) m_imageFiles[i] = d.absoluteFilePath(m_imageFiles[i]);
}


bool MainWindow::loadTrajectory(const QString &folder) {
    QFile f(folder + "/trajectory.txt");
    if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) return false;


    m_poses.clear();
    QTextStream in(&f);
    while (!in.atEnd()) {
        QString line = in.readLine().trimmed();
        if (line.isEmpty()) continue;
        QStringList parts = line.split(QRegularExpression("\\s+"), Qt::SkipEmptyParts);
        if (parts.size() < 16) continue;
        QMatrix4x4 m;
        // The file appears row-major 16 values per line
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                bool ok = false;
                float v = parts[r*4 + c].toFloat(&ok);
                if (!ok) v = 0.0f;
                m(r, c) = v;
            }
        }
        Pose p; 
        p.mat = m;
        m_poses.push_back(p);
    }
    return true;
}


void MainWindow::on_playPauseButton_clicked() {
    if (m_sonarView->frameCount() <= 1) return;

    if (!m_timer->isActive()) {
        m_timer->start(100); // 10 fps, adjust as desired
        ui->playPauseButton->setText(tr("Pause"));
        isPlaying = true;
    } else {
        m_timer->stop();
        ui->playPauseButton->setText(tr("Play"));
        isPlaying = false;
    }
}

void MainWindow::on_toggleExternalWindowButton_clicked(bool checked) {
    if (checked) {
        if (!m_externalSonarView) {
            QList<QScreen*> screens = QGuiApplication::screens();
            if (screens.size() > 1) {
                QScreen *secondScreen = screens.at(1);
                m_externalSonarView = new SonarView(); // Top-level window
                m_externalSonarView->setWindowTitle("Sonar View - External");
                m_externalSonarView->setAttribute(Qt::WA_QuitOnClose, false);

                // Share data with main view to save memory
                if (m_sonarView) {
                    m_externalSonarView->setSharedData(m_sonarView->getSharedData());
                }

                // Position on second screen
                QRect screenGeo = secondScreen->geometry();
                m_externalSonarView->move(screenGeo.x(), screenGeo.y());
                m_externalSonarView->resize(screenGeo.width(), screenGeo.height());
                
                m_externalSonarView->showFullScreen();
                
                // Sync state with main view
                if (m_sonarView) {
                    // Load data (actually just triggers local texture creation since data is shared)
                    m_externalSonarView->loadSequence(m_imageFiles, m_poses);
                    m_externalSonarView->setFrame(m_frameIndex);
                    
                    // Sync settings
                    m_externalSonarView->setShowPointCloud(m_sonarView->showPointCloud());
                    m_externalSonarView->setBrightnessThreshold(m_sonarView->brightnessThreshold());
                    m_externalSonarView->setFrameHistoryLimit(m_sonarView->frameHistoryLimit());
                    m_externalSonarView->setRenderMode(m_sonarView->renderMode());
                    m_externalSonarView->setObjectScale(m_sonarView->objectScale());
                    
                    // If point cloud is active, rebuild it for current frame
                    if (m_externalSonarView->showPointCloud()) {
                        std::vector<PointCloudBuilder::Point> cloud;
                        m_externalSonarView->buildPointCloudForFrame(m_frameIndex, cloud, m_externalSonarView->brightnessThreshold(), 1, 0.0f);
                    }
                }
                
                qDebug() << "External SonarView created on screen:" << secondScreen->name();
            } else {
                qDebug() << "No second screen available for external window";
                // Uncheck button if failed
                QPushButton* btn = findChild<QPushButton*>("toggleExternalWindowButton");
                if (btn) btn->setChecked(false);
            }
        }
    } else {
        if (m_externalSonarView) {
            m_externalSonarView->close();
            delete m_externalSonarView;
            m_externalSonarView = nullptr;
            qDebug() << "External SonarView closed";
        }
    }
}

/*
void MainWindow::on_stopButton_clicked() {
    m_timer->stop();
}
*/

void MainWindow::advanceFrame() {
    int count = m_sonarView->frameCount();
    if (count == 0) return;
    m_frameIndex = (m_frameIndex + 1) % count;
    m_sonarView->setFrame(m_frameIndex);
    if (m_externalSonarView) m_externalSonarView->setFrame(m_frameIndex);
    ui->frameSlider->setValue(m_frameIndex);
}


void MainWindow::on_frameSlider_valueChanged(int value) {
    m_frameIndex = value;
    if (m_sonarView) m_sonarView->setFrame(m_frameIndex);
    if (m_externalSonarView) m_externalSonarView->setFrame(m_frameIndex);
}

void MainWindow::appendLog(const QString &text) {
    // Appends a single line of log text to the UI textEdit. Called via queued invoke from the global message handler.
    if (ui && ui->textEdit) {
        ui->textEdit->append(text);
    }
}

