#include "main_window.h"

#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QMessageBox>
#include <QSerialPortInfo>
#include <QSettings>
#include <QSpinBox>
#include <QSplitter>
#include <QStatusBar>
#include <QVBoxLayout>
#include <vector>
#include <chrono>

#include "attitude_view.h"
#include "calibration/calibration.h"
#include "communication/serial_worker.h"
#include "io/recorder.h"
#include "io/replay_worker.h"
#include "navigation/nav_worker.h"
#include "plot_view.h"
#include "trajectory_view.h"

using namespace mpu;

namespace {
QString nowTag() {
  return QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss"));
}
}  // namespace

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
  setWindowTitle(QStringLiteral("HI04S2_live — 15D_ALL_LIVE 实时导航上位机"));
  resize(1500, 940);
  buildUi();

  serial_ = new SerialWorker;
  serial_->moveToThread(&serial_thread_);
  nav_ = new NavWorker;
  nav_->moveToThread(&nav_thread_);
  replay_ = new ReplayWorker;
  replay_->moveToThread(&replay_thread_);
  recorder_ = new Recorder;
  recorder_->moveToThread(&rec_thread_);
  serial_thread_.start();
  nav_thread_.start();
  replay_thread_.start();
  rec_thread_.start();

  // V3 progressive-correction tau: live, queued into the nav thread
  connect(tau_combo_, &QComboBox::currentTextChanged, this, [this](const QString& t) {
    if (nav_) QMetaObject::invokeMethod(nav_, "setTau", Qt::QueuedConnection,
                                        Q_ARG(double, t.toDouble()));
  });

  connect(this, &MainWindow::sigSerialStart, serial_, &SerialWorker::start);
  connect(this, &MainWindow::sigSerialStop, serial_, &SerialWorker::stop);
  connect(serial_, &SerialWorker::frameReady, this, &MainWindow::onRawFrame);  // raw tap
  connect(serial_, &SerialWorker::textLine, this, [this](const QString& l) {
    statusBar()->showMessage(QStringLiteral("设备文本: %1").arg(l), 3000);
  });
  connect(serial_, &SerialWorker::errorText, this, &MainWindow::onSerialError);
  connect(serial_, &SerialWorker::opened, this, [this](const QString&) { refreshGui(); });
  connect(serial_, &SerialWorker::closed, this, [this]() { refreshGui(); });

  connect(this, &MainWindow::sigNavStart, nav_, &NavWorker::start);
  connect(this, &MainWindow::sigNavStop, nav_, &NavWorker::stop);
  connect(this, &MainWindow::sigNavReset, nav_, &NavWorker::reset);
  connect(nav_, &NavWorker::invalidated, this, &MainWindow::onNavInvalidated);
  connect(nav_, &NavWorker::rowLogged, recorder_, &Recorder::onRow);

  connect(this, &MainWindow::sigReplayStart, replay_, &ReplayWorker::start);
  connect(this, &MainWindow::sigReplayStop, replay_, &ReplayWorker::stop);
  connect(replay_, &ReplayWorker::finished, nav_, &NavWorker::onInputFinished);
  connect(replay_, &ReplayWorker::finished, this, [this](bool ok, const QString& msg) {
    statusBar()->showMessage(QStringLiteral("回放: %1").arg(msg), 5000);
    if (!selftest_ && !ok) QMessageBox::warning(this, QStringLiteral("回放"), msg);
  });

  connect(this, &MainWindow::sigRecStart, recorder_, &Recorder::start);
  connect(this, &MainWindow::sigRecStop, recorder_, &Recorder::stop);
  connect(recorder_, &Recorder::stopped, this, [this](uint64_t rows) {
    if (recording_) statusBar()->showMessage(QStringLiteral("记录完成: %1 帧 → %2").arg(rows).arg(record_path_), 8000);
    recording_ = false;
  });

  // restore custom calibration — isolated QSettings identity: the HI04S2 ships
  // factory-calibrated, so the default remains scale=(1,1,1), offset=(0,0,0)
  // unless the user explicitly runs a calibration here; MPU6050 parameters are
  // never loaded.
  QSettings st(QStringLiteral("HI04S2_live"), QStringLiteral("HI04S2_live"));
  if (st.contains(QStringLiteral("calib/scale_x"))) {
    custom_calib_ = calibFromScalars(
        st.value(QStringLiteral("calib/name"), QStringLiteral("custom")).toString().toStdString(),
        st.value(QStringLiteral("calib/scale_x")).toDouble(),
        st.value(QStringLiteral("calib/scale_y")).toDouble(),
        st.value(QStringLiteral("calib/scale_z")).toDouble(),
        st.value(QStringLiteral("calib/offset_x")).toDouble(),
        st.value(QStringLiteral("calib/offset_y")).toDouble(),
        st.value(QStringLiteral("calib/offset_z")).toDouble(),
        false);
    has_custom_calib_ = true;
  }

  gui_timer_.setInterval(20);  // 50 Hz display refresh
  connect(&gui_timer_, &QTimer::timeout, this, &MainWindow::onGuiTick);
  gui_timer_.start();
  refreshPorts();
  refreshGui();
}

MainWindow::~MainWindow() {
  sigRecStop();
  sigReplayStop();
  sigSerialStop();
  sigNavStop();
  serial_thread_.quit();
  nav_thread_.quit();
  replay_thread_.quit();
  rec_thread_.quit();
  serial_thread_.wait(2000);
  nav_thread_.wait(2000);
  replay_thread_.wait(2000);
  rec_thread_.wait(2000);
}

void MainWindow::buildUi() {
  auto central = new QWidget(this);
  auto root = new QVBoxLayout(central);

  // ---- top toolbar row 1: serial + nav control
  auto bar1 = new QHBoxLayout();
  port_combo_ = new QComboBox(this);
  port_combo_->setMinimumWidth(140);
  auto refresh_btn = new QPushButton(QStringLiteral("刷新"), this);
  connect(refresh_btn, &QPushButton::clicked, this, &MainWindow::refreshPorts);
  baud_combo_ = new QComboBox(this);
  baud_combo_->addItems({QStringLiteral("921600"), QStringLiteral("460800"),
                         QStringLiteral("230400"), QStringLiteral("115200")});
  connect_btn_ = new QPushButton(QStringLiteral("连接串口"), this);
  connect_btn_->setCheckable(true);
  connect(connect_btn_, &QPushButton::toggled, this, &MainWindow::onConnectToggled);
  start_btn_ = new QPushButton(QStringLiteral("开始导航"), this);
  stop_btn_ = new QPushButton(QStringLiteral("结束导航"), this);
  reset_btn_ = new QPushButton(QStringLiteral("重置"), this);
  connect(start_btn_, &QPushButton::clicked, this, &MainWindow::onStartNav);
  connect(stop_btn_, &QPushButton::clicked, this, &MainWindow::onStopNav);
  connect(reset_btn_, &QPushButton::clicked, this, &MainWindow::onResetNav);
  record_check_ = new QCheckBox(QStringLiteral("记录CSV"), this);
  connect(record_check_, &QCheckBox::toggled, this, &MainWindow::onRecordToggled);
  tau_combo_ = new QComboBox(this);
  tau_combo_->addItems({QStringLiteral("0.2"), QStringLiteral("0.5"), QStringLiteral("1.0")});
  tau_combo_->setCurrentText(QStringLiteral("0.5"));
  tau_combo_->setToolTip(QStringLiteral("V3 渐进位置修正时间常数 τ (s)，即时生效"));
  auto tau_label = new QLabel(QStringLiteral("τ:"), this);
  bar1->addWidget(port_combo_);
  bar1->addWidget(refresh_btn);
  bar1->addWidget(baud_combo_);
  bar1->addWidget(connect_btn_);
  bar1->addSpacing(12);
  bar1->addWidget(start_btn_);
  bar1->addWidget(stop_btn_);
  bar1->addWidget(reset_btn_);
  bar1->addSpacing(12);
  bar1->addWidget(record_check_);
  bar1->addSpacing(12);
  bar1->addWidget(tau_label);
  bar1->addWidget(tau_combo_);
  bar1->addStretch(1);
  root->addLayout(bar1);

  // ---- top toolbar row 2: replay + calibration
  auto bar2 = new QHBoxLayout();
  replay_file_btn_ = new QPushButton(QStringLiteral("选择回放CSV…"), this);
  connect(replay_file_btn_, &QPushButton::clicked, this, [this]() {
    const QString p = QFileDialog::getOpenFileName(this, QStringLiteral("选择原始CSV"), {},
                                                   QStringLiteral("CSV (*.csv)"));
    if (!p.isEmpty()) {
      replay_path_ = p;
      replay_file_btn_->setText(QFileInfo(p).fileName());
    }
  });
  replay_rt_check_ = new QCheckBox(QStringLiteral("真实时间回放"), this);
  replay_start_btn_ = new QPushButton(QStringLiteral("回放开始"), this);
  replay_stop_btn_ = new QPushButton(QStringLiteral("回放停止"), this);
  connect(replay_start_btn_, &QPushButton::clicked, this, &MainWindow::onReplayStart);
  connect(replay_stop_btn_, &QPushButton::clicked, this, &MainWindow::onReplayStop);
  calib_combo_ = new QComboBox(this);
  calib_combo_->addItem(QStringLiteral("标定: 默认 scale=1"));
  calib_combo_->addItem(QStringLiteral("标定: 冻结矩形回归(仅参考CSV)"));
  calib_combo_->addItem(QStringLiteral("标定: 自定义(六面)"));
  sixface_btn_ = new QPushButton(QStringLiteral("六面标定…"), this);
  connect(sixface_btn_, &QPushButton::clicked, this, &MainWindow::onSixFaceCalib);
  range_label_ = new QLabel(QStringLiteral("量程: ±8g / ±500°/s (固件默认, 待回读确认)"), this);
  bar2->addWidget(replay_file_btn_);
  bar2->addWidget(replay_rt_check_);
  bar2->addWidget(replay_start_btn_);
  bar2->addWidget(replay_stop_btn_);
  bar2->addSpacing(12);
  bar2->addWidget(calib_combo_);
  bar2->addWidget(sixface_btn_);
  bar2->addSpacing(12);
  bar2->addWidget(range_label_);
  bar2->addStretch(1);
  root->addLayout(bar2);

  // ---- middle: attitude (left) + trajectory (right)
  auto split = new QSplitter(Qt::Horizontal, this);
  attitude_ = new AttitudeView(this);
  traj_ = new TrajectoryView(this);
  split->addWidget(attitude_);
  split->addWidget(traj_);
  split->setStretchFactor(0, 2);
  split->setStretchFactor(1, 3);
  auto vsplit = new QSplitter(Qt::Vertical, this);
  vsplit->addWidget(split);
  plots_ = new PlotView(this);
  vsplit->addWidget(plots_);
  vsplit->setStretchFactor(0, 4);
  vsplit->setStretchFactor(1, 1);
  root->addWidget(vsplit, 1);
  setCentralWidget(central);

  status_label_ = new QLabel(this);
  statusBar()->addWidget(status_label_, 1);
}

void MainWindow::refreshPorts() {
  port_combo_->clear();
  for (const auto& info : QSerialPortInfo::availablePorts())
    port_combo_->addItem(QStringLiteral("%1  %2").arg(info.portName(), info.description()));
}

mpu::CalibParams MainWindow::currentCalib() const {
  switch (calib_combo_->currentIndex()) {
    case 1: return rectangleReferenceCalib();
    case 2: return has_custom_calib_ ? custom_calib_ : defaultCalib();
    default: return defaultCalib();
  }
}

void MainWindow::refreshGui() {
  const bool connected = connect_btn_->isChecked();
  start_btn_->setEnabled((connected || selftest_) && !nav_running_);
  stop_btn_->setEnabled(nav_running_);
  reset_btn_->setEnabled(true);
  replay_start_btn_->setEnabled(!replay_path_.isEmpty() && !nav_running_);
  replay_stop_btn_->setEnabled(nav_running_);
}

void MainWindow::onConnectToggled(bool on) {
  if (on) {
    if (port_combo_->count() == 0) {
      QMessageBox::warning(this, QStringLiteral("串口"), QStringLiteral("没有可用串口"));
      connect_btn_->setChecked(false);
      return;
    }
    SerialConfig cfg;
    cfg.port_name = port_combo_->currentText().section(QStringLiteral("  "), 0, 0);
    cfg.baud = baud_combo_->currentText().toInt();
    emit sigSerialStart(cfg);
  } else {
    emit sigSerialStop();
  }
}

void MainWindow::connectInputToNav() {
  if (nav_conn_) return;
  if (selftest_)
    nav_conn_ = connect(replay_, &ReplayWorker::frameReady, nav_, &NavWorker::onFrame);
  else if (connect_btn_->isChecked())
    nav_conn_ = connect(serial_, &SerialWorker::frameReady, nav_, &NavWorker::onFrame);
  else
    nav_conn_ = connect(replay_, &ReplayWorker::frameReady, nav_, &NavWorker::onFrame);
}

void MainWindow::disconnectInputFromNav() {
  if (nav_conn_) {
    disconnect(nav_conn_);  // drops pending queued frames of the ended session
    nav_conn_ = QMetaObject::Connection();
  }
}

void MainWindow::onStartNav() {
  NavStartConfig cfg;
  cfg.calib = currentCalib();
  cfg.position_tau = tau_combo_->currentText().toDouble();
  cfg.source_name = connect_btn_->isChecked()
                        ? QStringLiteral("serial:%1").arg(port_combo_->currentText())
                        : QStringLiteral("csv:%1").arg(replay_path_);
  // explicit session id = wall time tag
  record_path_ = QStringLiteral("nav_session_%1.csv").arg(nowTag());
  if (record_check_->isChecked() && !selftest_) {
    recording_ = true;
    emit sigRecStart(record_path_,
                     QStringLiteral("session=%1 source=%2 calib=%3 scale=%4,%5,%6 offset=%7,%8,%9 "
                                    "algo=15D_PREINT_PROG_V3 navigation_update_hz=50 "
                                    "position_correction_tau=%10")
                         .arg(nowTag(), cfg.source_name,
                              QString::fromStdString(cfg.calib.name))
                         .arg(cfg.calib.scale.x(), 0, 'f', 8)
                         .arg(cfg.calib.scale.y(), 0, 'f', 8)
                         .arg(cfg.calib.scale.z(), 0, 'f', 8)
                         .arg(cfg.calib.offset.x(), 0, 'f', 8)
                         .arg(cfg.calib.offset.y(), 0, 'f', 8)
                         .arg(cfg.calib.offset.z(), 0, 'f', 8)
                         .arg(tau_combo_->currentText()));
  }
  connectInputToNav();
  emit sigNavStart(cfg);
  nav_running_ = true;
  traj_->clearPath();
  plots_->clearPlots();
  statusBar()->showMessage(
      QStringLiteral("导航会话开始 (%1), 标定=%2, 需保持静止 1 s 初始化")
          .arg(cfg.source_name, QString::fromStdString(cfg.calib.name)),
      5000);
  refreshGui();
}

void MainWindow::onStopNav() {
  disconnectInputFromNav();
  emit sigNavStop();
  if (recording_) emit sigRecStop();
  nav_running_ = false;
  statusBar()->showMessage(QStringLiteral("导航已结束, 当前会话积分已停止"), 5000);
  refreshGui();
}

void MainWindow::onResetNav() {
  disconnectInputFromNav();
  emit sigNavStop();
  emit sigNavReset();
  if (recording_) emit sigRecStop();
  nav_running_ = false;
  traj_->clearPath();
  plots_->clearPlots();
  statusBar()->showMessage(QStringLiteral("已重置: 新原点需重新开始导航并静止初始化"), 5000);
  refreshGui();
}

void MainWindow::onReplayStart() {
  if (replay_path_.isEmpty()) {
    QMessageBox::information(this, QStringLiteral("回放"), QStringLiteral("请先选择回放CSV"));
    return;
  }
  if (nav_running_) onStopNav();
  // start nav session in the same action: replay input drives the same algorithm
  selftest_ = false;
  NavStartConfig cfg;
  cfg.calib = currentCalib();
  cfg.position_tau = tau_combo_->currentText().toDouble();
  cfg.source_name = QStringLiteral("csv:%1").arg(replay_path_);
  record_path_ = QStringLiteral("nav_session_%1.csv").arg(nowTag());
  if (record_check_->isChecked()) {
    recording_ = true;
    emit sigRecStart(record_path_, QStringLiteral("session=%1 replay=%2 algo=15D_PREINT_PROG_V3 "
                                                  "navigation_update_hz=50 position_correction_tau=%3")
                                               .arg(nowTag(), replay_path_, tau_combo_->currentText()));
  }
  connectInputToNav();
  emit sigNavStart(cfg);
  nav_running_ = true;
  traj_->clearPath();
  plots_->clearPlots();
  emit sigReplayStart(replay_path_, replay_rt_check_->isChecked(), 1.0);
  refreshGui();
}

void MainWindow::onReplayStop() {
  emit sigReplayStop();
  onStopNav();
}

void MainWindow::onRecordToggled(bool on) {
  if (!on && recording_) {
    emit sigRecStop();
    return;
  }
  if (on) {
    const QString p = QFileDialog::getSaveFileName(
        this, QStringLiteral("选择记录文件"), QStringLiteral("nav_session_%1.csv").arg(nowTag()),
        QStringLiteral("CSV (*.csv)"));
    if (p.isEmpty()) {
      record_check_->setChecked(false);
      return;
    }
    record_path_ = p;
  }
}

void MainWindow::onNavInvalidated(const QString& reason) {
  statusBar()->showMessage(QStringLiteral("导航区间失效: %1 (轨迹保持, 不再积分; 重置后重新初始化)").arg(reason), 10000);
}

void MainWindow::onSerialError(const QString& msg) {
  QMessageBox::warning(this, QStringLiteral("串口错误"), msg);
  connect_btn_->setChecked(false);
}

void MainWindow::onRawFrame(const FrameData& f) {
  // raw tap: six-face calibration capture + port throughput
  if (capture_.face >= 0) {
    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    if (now - capture_.start_ms >= 1000) {
      const Eigen::Vector3d mean = capture_.sum / std::max(1, capture_.n);
      face_means_[capture_.face] = mean;
      face_done_[capture_.face] = true;
      faces_done_++;
      capture_.face = -1;
    } else {
      capture_.sum += Eigen::Vector3d(f.ax, f.ay, f.az);
      capture_.n++;
    }
  }
}

void MainWindow::onSixFaceCalib() {
  QDialog dlg(this);
  dlg.setWindowTitle(QStringLiteral("六面标定 (每面静止放置 1 s 采集)"));
  auto lay = new QVBoxLayout(&dlg);
  const char* names[6] = {"+X 面向上", "-X 面向上", "+Y 面向上", "-Y 面向上", "+Z 面向上", "-Z 面向上"};
  std::vector<QLabel*> labels;
  for (int i = 0; i < 6; ++i) {
    labels.push_back(new QLabel(QStringLiteral("待采集"), &dlg));
  }
  auto grid = new QGridLayout();
  for (int i = 0; i < 6; ++i) {
    auto b = new QPushButton(QString::fromUtf8(names[i]), &dlg);
    const int face = i;
    connect(b, &QPushButton::clicked, this, [this, face]() {
      if (!connect_btn_->isChecked()) {
        QMessageBox::warning(this, QStringLiteral("六面标定"), QStringLiteral("请先连接串口"));
        return;
      }
      capture_.face = face;
      capture_.start_ms = QDateTime::currentMSecsSinceEpoch();
      capture_.sum.setZero();
      capture_.n = 0;
    });
    grid->addWidget(b, i, 0);
    grid->addWidget(labels[i], i, 1);
  }
  lay->addLayout(grid);
  auto status = new QLabel(&dlg);
  lay->addWidget(status);
  auto info = new QLabel(
      QStringLiteral("scale_i = 2g/(pos_i - neg_i);  核心用 offset_core = -scale*off"), &dlg);
  lay->addWidget(info);
  auto bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
  connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
  connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
  lay->addWidget(bb);
  for (int i = 0; i < 6; ++i) labels[i]->setText(QStringLiteral("待采集"));

  // Live capture feedback: onRawFrame runs outside this dialog and cannot
  // touch labels, so poll the capture state at 100 ms instead. The mean is
  // computed on frame arrival; the label only mirrors it here.
  auto timer = new QTimer(&dlg);
  connect(timer, &QTimer::timeout, this, [this, &labels, &status]() {
    if (capture_.face >= 0) {
      const double remain = 1.0 - (QDateTime::currentMSecsSinceEpoch() - capture_.start_ms) / 1000.0;
      labels[capture_.face]->setText(
          QStringLiteral("采集中… 剩余 %1 s (已采 %2 帧)")
              .arg(remain, 0, 'f', 1)
              .arg(capture_.n));
    }
    for (int i = 0; i < 6; ++i) {
      if (face_done_[i] && capture_.face != i) {
        labels[i]->setText(QStringLiteral("✓ 完成 (%1, %2, %3) m/s²")
                               .arg(face_means_[i].x(), 0, 'f', 2)
                               .arg(face_means_[i].y(), 0, 'f', 2)
                               .arg(face_means_[i].z(), 0, 'f', 2));
      }
    }
    status->setText(QStringLiteral("已采面数: %1 / 6").arg(faces_done_));
  });
  timer->start(100);

  if (dlg.exec() != QDialog::Accepted) return;
  timer->stop();

  if (faces_done_ < 6) {
    QMessageBox::warning(this, QStringLiteral("六面标定"),
                         QStringLiteral("还有 %1 个面未完成采集, 请全部采集后再应用标定")
                             .arg(6 - faces_done_));
    return;
  }

  SixFaceSamples s;
  // face order: 0:+X up, 1:-X up, 2:+Y up, 3:-Y up, 4:+Z up, 5:-Z up
  s.pos[0] = face_means_[0]; s.neg[0] = face_means_[1];
  s.pos[1] = face_means_[2]; s.neg[1] = face_means_[3];
  s.pos[2] = face_means_[4]; s.neg[2] = face_means_[5];
  CalibParams out;
  std::string err;
  if (!computeSixFace(s, 9.80665, out, err)) {
    QMessageBox::warning(this, QStringLiteral("六面标定"), QString::fromStdString(err));
    return;
  }
  custom_calib_ = out;
  has_custom_calib_ = true;
  calib_combo_->setCurrentIndex(2);
  QSettings st(QStringLiteral("HI04S2_live"), QStringLiteral("HI04S2_live"));
  st.setValue(QStringLiteral("calib/name"), QString::fromStdString(out.name));
  st.setValue(QStringLiteral("calib/scale_x"), out.scale.x());
  st.setValue(QStringLiteral("calib/scale_y"), out.scale.y());
  st.setValue(QStringLiteral("calib/scale_z"), out.scale.z());
  st.setValue(QStringLiteral("calib/offset_x"), out.offset.x());
  st.setValue(QStringLiteral("calib/offset_y"), out.offset.y());
  st.setValue(QStringLiteral("calib/offset_z"), out.offset.z());
  QMessageBox::information(
      this, QStringLiteral("六面标定"),
      QStringLiteral("标定完成: scale=[%1, %2, %3], offset=[%4, %5, %6]")
          .arg(out.scale.x(), 0, 'f', 6)
          .arg(out.scale.y(), 0, 'f', 6)
          .arg(out.scale.z(), 0, 'f', 6)
          .arg(out.offset.x(), 0, 'f', 6)
          .arg(out.offset.y(), 0, 'f', 6)
          .arg(out.offset.z(), 0, 'f', 6));
}

void MainWindow::onGuiTick() {
  const NavSnapshot s = nav_->snapshot();
  attitude_->setSnapshot(s);
  const std::vector<TrajPoint> tp = nav_->takePendingTraj();
  if (!tp.empty()) traj_->appendPoints(tp);
  const std::vector<PlotPoint> pp = nav_->takePendingPlot();
  if (!pp.empty()) plots_->appendPoints(pp);
  selftest_traj_count_ += tp.size();

  QString txt = QStringLiteral("p=[%1, %2, %3] m  |v|=%4 m/s  q=[%5]  σ=%6 m  %7 Hz  丢帧%8  ")
                    .arg(s.p[0], 0, 'f', 4)
                    .arg(s.p[1], 0, 'f', 4)
                    .arg(s.p[2], 0, 'f', 4)
                    .arg(std::sqrt(s.v[0] * s.v[0] + s.v[1] * s.v[1] + s.v[2] * s.v[2]), 0, 'f', 4)
                    .arg(QString::asprintf("%.4f,%.4f,%.4f,%.4f", s.qw, s.qx, s.qy, s.qz))
                    .arg(s.sigma, 0, 'f', 4)
                    .arg(s.freq, 0, 'f', 0)
                    .arg(s.dropped);
  txt += QStringLiteral(" 状态=%1  算法=15D_ALL_LIVE").arg(s.state);
  status_label_->setText(txt);
  refreshGui();
}

// ---------------- self test ----------------
void MainWindow::startSelfTest(const QString& csv_path) {
  selftest_ = true;
  replay_path_ = csv_path;
  replay_file_btn_->setText(QFileInfo(csv_path).fileName());
  calib_combo_->setCurrentIndex(1);  // frozen rectangle reference, explicit
  NavStartConfig cfg;
  cfg.calib = rectangleReferenceCalib();
  cfg.source_name = QStringLiteral("selftest:%1").arg(csv_path);
  connectInputToNav();
  emit sigNavStart(cfg);
  nav_running_ = true;
  traj_->clearPath();
  plots_->clearPlots();
  connect(replay_, &ReplayWorker::finished, this, [this](bool ok, const QString&) {
    if (!ok) {
      fprintf(stderr, "SELFTEST replay failed\n");
      emit selfTestDone();
      return;
    }
  });
  // drained fires from the nav thread after the last queued frame was processed
  connect(nav_, &NavWorker::drained, this, [this](uint64_t) {
    QTimer::singleShot(400, this, [this]() {  // let the recorder queue flush
      if (recording_) emit sigRecStop();
      selftest_snap_ = nav_->snapshot();
      emit selfTestDone();
    });
  });
  if (qEnvironmentVariableIsSet("MPU_DEBUG")) fprintf(stderr, "[dbg] selftest armed\n");
  if (qEnvironmentVariableIsSet("MPU_RECORD")) {
    recording_ = true;
    emit sigRecStart(QStringLiteral("reference/selftest_record.csv"),
                     QStringLiteral("selftest=%1 algo=15D_PREINT_PROG_V3").arg(csv_path));
  }
  emit sigReplayStart(csv_path, false, 1.0);
}
