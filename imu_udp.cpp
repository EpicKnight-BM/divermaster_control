#include "imu_udp.h"
#include <QMetaType>
#include <QDateTime>
#include <QDebug>

/* Ensure AccGyroSample is registered with Qt's meta-type system so it can be used with signals/slots. */
namespace {
    struct IMUMetaRegistrar {
        IMUMetaRegistrar() { qRegisterMetaType<AccGyroSample>("AccGyroSample"); }
    };
    static IMUMetaRegistrar imu_meta_registered;
}

/* Non-inline IMUReceiver method implementations
   Moved out of the header so only one translation unit owns the UDP socket logic.
*/

IMUReceiver::IMUReceiver(QObject* parent)
    : QObject(parent),
      m_socket(nullptr),
      m_floatRe("(-?\\d+\\.?\\d*(?:[eE][+-]?\\d+)?)")
{
}

IMUReceiver::~IMUReceiver()
{
    stop();
}

bool IMUReceiver::start(quint16 port)
{
    QMutexLocker locker(&m_mutex);
    if (m_socket) return true;

    m_socket = new QUdpSocket(this);
    bool ok = m_socket->bind(QHostAddress::AnyIPv4, port,
                             QUdpSocket::ShareAddress | QUdpSocket::ReuseAddressHint);
    if (!ok) {
        qWarning() << "IMUReceiver: failed to bind port" << port;
        delete m_socket;
        m_socket = nullptr;
        return false;
    }

    m_port = port;
    connect(m_socket, &QUdpSocket::readyRead, this, &IMUReceiver::handleReadyRead);
    qDebug() << "IMUReceiver listening on UDP port" << port;
    return true;
}

void IMUReceiver::stop()
{
    QMutexLocker locker(&m_mutex);
    if (m_socket) {
        m_socket->close();
        m_socket->deleteLater();
        m_socket = nullptr;
    }
    m_queue.clear();
    m_port = 0;
}

bool IMUReceiver::popSample(AccGyroSample& out)
{
    QMutexLocker locker(&m_mutex);
    if (m_queue.isEmpty()) return false;
    out = m_queue.dequeue();
    return true;
}

int IMUReceiver::queuedSamples() const
{
    QMutexLocker locker(&m_mutex);
    return m_queue.size();
}

void IMUReceiver::handleReadyRead()
{
    // Read all pending datagrams and parse them.
    while (m_socket && m_socket->hasPendingDatagrams()) {
        QByteArray buf;
        buf.resize(static_cast<int>(m_socket->pendingDatagramSize()));
        QHostAddress sender;
        quint16 senderPort = 0;
        m_socket->readDatagram(buf.data(), buf.size(), &sender, &senderPort);

        QString s = QString::fromUtf8(buf);
        AccGyroSample sample;
        if (parseAccGyroText(s, sample)) {
            {
                QMutexLocker locker(&m_mutex);
                m_queue.enqueue(sample);
                // limit queue size to avoid unbounded memory growth
                while (m_queue.size() > 1000) m_queue.dequeue();
            }
            emit sampleReceived(sample);
        } else {
            qDebug() << "IMUReceiver: unparsed UDP packet:" << s.left(200);
        }
    }
}

bool IMUReceiver::parseAccGyroText(const QString& s, AccGyroSample& out)
{
    // find all float-like tokens in the string
    QRegularExpressionMatchIterator it = m_floatRe.globalMatch(s);
    QList<QString> tokens;
    while (it.hasNext()) {
        QRegularExpressionMatch m = it.next();
        tokens.push_back(m.captured(1));
    }

    // Expect at least 7 numbers: ax ay az gx gy gz timestamp
    if (tokens.size() < 7) return false;

    bool ok = true;
    for (int i = 0; i < 3; ++i) out.accel[i] = tokens.value(i).toDouble(&ok);
    for (int i = 0; i < 3; ++i) out.gyro[i] = tokens.value(3 + i).toDouble(&ok);
    // timestamp may be integer; take last token
    QString tsStr = tokens.last();
    quint64 ts = tsStr.toULongLong(&ok);
    if (!ok) ts = 0;
    out.timestamp = ts;
    return true;
}