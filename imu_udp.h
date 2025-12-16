#ifndef IMU_UDP_H
#define IMU_UDP_H

#include <QObject>
#include <QUdpSocket>
#include <QMutex>
#include <QVector>
#include <QQueue>
#include <QRegularExpression>
#include <QByteArray>
#include <QHostAddress>
#include <cstdint>

struct AccGyroSample {
    double accel[3];
    double gyro[3];
    quint64 timestamp = 0;
};

class IMUReceiver : public QObject {
    Q_OBJECT
public:
    explicit IMUReceiver(QObject* parent = nullptr);
    ~IMUReceiver() override;

    bool start(quint16 port);
    void stop();

    // thread-safe access
    bool popSample(AccGyroSample& out); // pop oldest, return false if empty
    int queuedSamples() const;

signals:
    void sampleReceived(const AccGyroSample& s);

private slots:
    void handleReadyRead();

private:
    bool parseAccGyroText(const QString& s, AccGyroSample& out);

    mutable QMutex m_mutex;
    QQueue<AccGyroSample> m_queue;
    QUdpSocket* m_socket = nullptr;
    quint16 m_port = 0;
    QRegularExpression m_floatRe;
};

/* Implementation moved to imu_udp.cpp (non-inline definitions) */

#endif // IMU_UDP_H