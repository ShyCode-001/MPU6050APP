#include "recorder.h"

Recorder::Recorder(QObject* parent) : QObject(parent) {}

void Recorder::start(const QString& path, const QString& meta_line) {
  stop();
  std::string err;
  if (!writer_.open(path.toStdString(), err)) {
    emit stopped(0);
    return;
  }
  writer_.writeComment(meta_line.toStdString());
  writer_.writeHeader();
  rows_ = 0;
  open_ = true;
  emit started(path);
}

void Recorder::onRow(const mpu::CsvRow& row) {
  if (!open_) return;
  writer_.writeRow(row);
  rows_++;
}

void Recorder::stop() {
  if (!open_) return;
  writer_.flush();
  writer_.close();
  open_ = false;
  emit stopped(rows_);
}
