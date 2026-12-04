#pragma once
// MainWindow: top toolbar (serial /量程 / connect / start / stop / reset /
// record / replay / calibration), left attitude card, right 3D trajectory,
// bottom curves, status bar with the fixed algorithm tag 15D_ALL_LIVE.
//
// Wiring: SerialWorker (serial thread) or ReplayWorker (replay thread) ->
// NavWorker::onFrame (nav thread) -> Navigator::push. Connecting the serial
// port never starts navigation; integration begins on 开始导航 and stops
// immediately on 结束. Recording runs on its own thread via queued rows.
#include <QCheckBox>
#include <QComboBox>
#include <QLabel>
#include <QMainWindow>
#include <QPushButton>
#include <QThread>
#include <QTimer>
#include <vector>

#include "navigation/nav_worker.h"

class AttitudeView;
class TrajectoryView;
class PlotView;
class SerialWorker;
class ReplayWorker;
class Recorder;

class MainWindow : public QMainWindow {
  Q_OBJECT
 public:
  explicit MainWindow(QWidget* parent = nullptr);
  ~MainWindow() override;

  // Offscreen self-test: fast-replay a CSV through the real GUI pipeline and
  // finish; results are printed to stdout by main().
  void startSelfTest(const QString& csv_path);
  NavSnapshot selfTestSnapshot() const { return selftest_snap_; }
  size_t selfTestTrajCount() const { return selftest_traj_count_; }

 signals:
  void selfTestDone();
  void sigSerialStart(SerialConfig cfg);
  void sigSerialStop();
  void sigNavStart(NavStartConfig cfg);
  void sigNavStop();
  void sigNavReset();
  void sigReplayStart(QString path, bool realtime, double speed);
  void sigReplayStop();
  void sigRecStart(QString path, QString meta);
  void sigRecStop();
  void sigRawFrame(FrameData f);

 private slots:
  void refreshPorts();
  void onConnectToggled(bool on);
  void onStartNav();
  void onStopNav();
  void onResetNav();
  void onReplayStart();
  void onReplayStop();
  void onRecordToggled(bool on);
  void onSixFaceCalib();
  void onGuiTick();
  void onRawFrame(const FrameData& f);
  void onNavInvalidated(const QString& reason);
  void onSerialError(const QString& msg);

 private:
  void buildUi();
  void connectInputToNav();
  void disconnectInputFromNav();
  void refreshGui();
  mpu::CalibParams currentCalib() const;

  // threads & workers
  QThread serial_thread_;
  QThread nav_thread_;
  QThread replay_thread_;
  QThread rec_thread_;
  SerialWorker* serial_ = nullptr;
  NavWorker* nav_ = nullptr;
  ReplayWorker* replay_ = nullptr;
  Recorder* recorder_ = nullptr;

  // ui
  QComboBox* port_combo_ = nullptr;
  QComboBox* baud_combo_ = nullptr;
  QPushButton* connect_btn_ = nullptr;
  QPushButton* start_btn_ = nullptr;
  QPushButton* stop_btn_ = nullptr;
  QPushButton* reset_btn_ = nullptr;
  QCheckBox* record_check_ = nullptr;
  QPushButton* replay_file_btn_ = nullptr;
  QCheckBox* replay_rt_check_ = nullptr;
  QPushButton* replay_start_btn_ = nullptr;
  QPushButton* replay_stop_btn_ = nullptr;
  QComboBox* calib_combo_ = nullptr;
  QComboBox* tau_combo_ = nullptr;   // V3 progressive-correction tau (0.2/0.5/1.0 s)
  QPushButton* sixface_btn_ = nullptr;
  QLabel* range_label_ = nullptr;
  AttitudeView* attitude_ = nullptr;
  TrajectoryView* traj_ = nullptr;
  PlotView* plots_ = nullptr;
  QLabel* status_label_ = nullptr;
  QTimer gui_timer_;

  // state
  QMetaObject::Connection nav_conn_;
  QString replay_path_;
  bool nav_running_ = false;
  bool recording_ = false;
  QString record_path_;
  // six-face calibration capture
  struct FaceCapture {
    int face = -1;  // 0:+X 1:-X 2:+Y 3:-Y 4:+Z 5:-Z
    qint64 start_ms = 0;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    int n = 0;
  } capture_;
  Eigen::Vector3d face_means_[6];
  bool face_done_[6] = {false, false, false, false, false, false};
  int faces_done_ = 0;
  mpu::CalibParams custom_calib_;
  bool has_custom_calib_ = false;

  // self-test
  bool selftest_ = false;
  NavSnapshot selftest_snap_;
  size_t selftest_traj_count_ = 0;
};
