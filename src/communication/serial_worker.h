#pragma once
// Serial input worker for the HiPNUC HI04S2. Lives in its own QThread; owns a
// QSerialPort opened at 921600 8N1. Scans the byte stream for the 0x5A 0xA5
// sync word, validates CRC via hi83::FrameAssembler (variable-length HI83
// frames; handles half/sticky packets and byte-wise resync), checks the
// sensor u64 timestamp for resets, and emits one FrameData per valid frame.
// Printable lines before the binary stream starts are reported as text
// (ACK/log lines) instead of being silently dropped.
#include <QByteArray>
#include <QMutex>
#include <QObject>
#include <QSerialPort>
#include <QString>

#include "communication/hi83_protocol.h"
#include "navigation/nav_worker.h"  // FrameData

using hi83::FrameAssembler;   // NOLINT: local shorthand for worker members
using hi83::TsUnwrapper;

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
  hi83::FrameAssembler assembler_;
  hi83::TsUnwrapper unwrapper_;   // HI83 u64 us timestamps
  hi83::TsUnwrap32 unwrap_ms_;    // HI91 u32 ms timestamps (factory default pkg)
  QByteArray pending_;
  bool saw_binary_ = false;
  QByteArray text_acc_;
  bool opening_ = false;  // true while start() is inside QSerialPort::open()
};
