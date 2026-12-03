#pragma once
// Serial input worker. Lives in its own QThread; owns a QSerialPort opened at
// 921600 8N1. Scans the byte stream for the 0x49 0x4D sync word, validates
// CRC/version via protocol::FrameAssembler (handles half/sticky packets and
// byte-wise resync), unwraps the MCU timestamp, and emits one FrameData per
// valid frame. Printable lines before the binary stream starts are reported
// as text (ACK/log lines) instead of being silently dropped.
#include <QByteArray>
#include <QMutex>
#include <QObject>
#include <QSerialPort>
#include <QString>

#include "communication/protocol.h"
#include "navigation/nav_worker.h"  // FrameData

using mpu::protocol::FrameAssembler;   // NOLINT: local shorthand for worker members
using mpu::protocol::TsUnwrapper;

class SerialWorker : public QObject {
  Q_OBJECT
 public:
  explicit SerialWorker(QObject* parent = nullptr);

 public slots:
  void start(const SerialConfig& cfg);  // open + begin reading
  void stop();                          // close port
  void sendCommand(const QString& cmd);

 signals:
  void frameReady(const FrameData& f);
  void textLine(const QString& line);
  void opened(const QString& port);
  void closed();
  void errorText(const QString& msg);

 private slots:
  void onReadyRead();
  void onError(QSerialPort::SerialPortError e);

 private:
  void consumeTextCandidate(const QByteArray& chunk);

  QSerialPort* port_ = nullptr;
  mpu::protocol::FrameAssembler assembler_;
  mpu::protocol::TsUnwrapper unwrapper_;
  QByteArray pending_;
  bool saw_binary_ = false;
  QByteArray text_acc_;
  bool opening_ = false;  // true while start() is inside QSerialPort::open()
};
