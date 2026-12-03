#pragma once
// CSV session recorder. Lives in its own QThread and receives rows through a
// queued signal, so the 500 Hz navigation thread never blocks on disk I/O.
#include <QObject>
#include <QString>

#include "io/csv_io.h"

class Recorder : public QObject {
  Q_OBJECT
 public:
  explicit Recorder(QObject* parent = nullptr);

 public slots:
  void start(const QString& path, const QString& meta_line);
  void onRow(const mpu::CsvRow& row);
  void stop();

 signals:
  void started(const QString& path);
  void stopped(uint64_t rows);

 private:
  mpu::CsvWriter writer_;
  uint64_t rows_ = 0;
  bool open_ = false;
};
