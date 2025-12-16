#ifndef MAINWINDOW_HPP
#define MAINWINDOW_HPP

#include <QMainWindow>
#include <QTimer>
#include <QDir>
#include <QVector>
#include <QMatrix4x4>
#include <QStringList>
#include "imu_udp.h"
#include "imu_filter.h"

#include "sonarview.h"

QT_BEGIN_NAMESPACE
namespace Ui { class MainWindow; }
QT_END_NAMESPACE

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow();

private slots:
    void processPendingDatagrams();
    void imuSampleReceived(const AccGyroSample& s);
    void on_selectDirButton_clicked();
    void on_playPauseButton_clicked();
    void on_toggleExternalWindowButton_clicked(bool checked);
    void on_frameSlider_valueChanged(int value);
    void advanceFrame();

    // Append a log line to the main textEdit (used by the global Qt message handler)
    void appendLog(const QString &text);

private:
    bool loadTrajectory(const QString &path);
    void loadImages(const QString &path);

    Ui::MainWindow *ui;
    int m_frameIndex = 0;
    SonarView *m_sonarView;
    SonarView *m_externalSonarView = nullptr; // Extra window for 2nd monitor
    QString m_currentDir;
    QStringList m_imageFiles;
    std::vector<Pose> m_poses;
    QTimer *m_timer = nullptr;
    bool isPlaying = false;

    IMUReceiver *imuReceiver = nullptr;
    MadgwickFilter m_imuFilter;
    quint64 m_lastImuTimestamp = 0;
    // Timestamp (ms since epoch) of last IMU message printed to console to throttle messages to 1s.
    quint64 m_lastImuConsoleMs = 0;
};

#endif // MAINWINDOW_HPP
