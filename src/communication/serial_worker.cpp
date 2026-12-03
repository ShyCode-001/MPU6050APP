#include "serial_worker.h"

SerialWorker::SerialWorker(QObject* parent) : QObject(parent) {}

void SerialWorker::start(const SerialConfig& cfg) {
  stop();
  port_ = new QSerialPort(this);
  port_->setPortName(cfg.port_name);
  port_->setBaudRate(cfg.baud);
  port_->setDataBits(QSerialPort::Data8);
  port_->setParity(QSerialPort::NoParity);
  port_->setStopBits(QSerialPort::OneStop);
  port_->setFlowControl(QSerialPort::NoFlowControl);
  connect(port_, &QSerialPort::readyRead, this, &SerialWorker::onReadyRead);
  connect(port_, &QSerialPort::errorOccurred, this, &SerialWorker::onError);
  assembler_.clear();
  unwrapper_.reset();
  unwrap_ms_.reset();
  pending_.clear();
  saw_binary_ = false;
  text_acc_.clear();
  opening_ = true;  // onError may fire synchronously inside open(); it must not clear port_
  const bool ok = port_->open(QIODevice::ReadOnly);
  opening_ = false;
  if (!ok) {
    const QString err = port_ ? port_->errorString() : QStringLiteral("端口对象不可用");
    port_->close();
    port_->deleteLater();
    port_ = nullptr;
    emit errorText(QStringLiteral("串口打开失败 %1: %2").arg(cfg.port_name, err));
    return;
  }
  emit opened(cfg.port_name);
}

void SerialWorker::stop() {
  if (port_) {
    port_->close();
    port_->deleteLater();
    port_ = nullptr;
    emit closed();
  }
}

void SerialWorker::sendCommand(const QString& cmd) {
  if (!port_ || !port_->isWritable()) return;
  port_->write((cmd + QLatin1Char('\n')).toUtf8());
}

void SerialWorker::onError(QSerialPort::SerialPortError e) {
  if (e == QSerialPort::NoError) return;
  if (opening_) return;  // start() owns open-failure handling; port_ must stay valid
  if (e == QSerialPort::ResourceError || e == QSerialPort::DeviceNotFoundError ||
      e == QSerialPort::PermissionError || e == QSerialPort::OpenError) {
    const QString msg = port_ ? port_->errorString() : QString();
    emit errorText(QStringLiteral("串口错误: %1").arg(msg));
    stop();
  }
}

void SerialWorker::consumeTextCandidate(const QByteArray& chunk) {
  // Heuristic: before any binary frame is seen, a run of printable ASCII
  // terminated by '\n' is treated as a firmware text line (log/ACK), not data.
  for (int i = 0; i < chunk.size(); ++i) {
    char c = chunk[i];
    if (c == '\n') {
      if (!text_acc_.isEmpty()) emit textLine(QString::fromLatin1(text_acc_.trimmed()));
      text_acc_.clear();
      continue;
    }
    bool printable = (c >= 0x20 && c < 0x7F) || c == '\r' || c == '\t';
    if (!printable) {
      // binary data begins (or garbage) — hand everything back to the parser
      pending_ += chunk.mid(i);
      text_acc_.clear();
      return;
    }
    text_acc_.append(c);
  }
}

void SerialWorker::onReadyRead() {
  if (!port_) return;
  const QByteArray chunk = port_->readAll();
  if (!saw_binary_) {
    consumeTextCandidate(chunk);
    if (!saw_binary_ && pending_.isEmpty() && text_acc_.isEmpty()) return;
  } else {
    pending_ += chunk;
  }
  std::vector<hi83::Frame> frames;
  assembler_.feed(reinterpret_cast<const uint8_t*>(pending_.constData()),
                  size_t(pending_.size()), frames);
  pending_.clear();
  if (!frames.empty()) saw_binary_ = true;
  for (const auto& fr : frames) {
    FrameData f;
    bool reset = false;
    if (fr.time_ms) {  // HI91: u32 ms counter, unwrap rollover then scale
      f.ts_us = unwrap_ms_.unwrap(fr.ts_ms32, reset) * 1000ull;
    } else {           // HI83: u64 us
      f.ts_us = unwrapper_.unwrap(fr.ts_us, reset);
    }
    f.ts_reset = reset;
    f.seq = fr.seq;
    f.flags = 0;  // HI83 carries no firmware fault bits
    f.ax = fr.ax; f.ay = fr.ay; f.az = fr.az;
    f.gx = fr.gx; f.gy = fr.gy; f.gz = fr.gz;
    f.qw = fr.qw; f.qx = fr.qx; f.qy = fr.qy; f.qz = fr.qz;
    f.has_fq = fr.has_fq;
    emit frameReady(f);
  }
}
