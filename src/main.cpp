#include <QApplication>
#include <cstdio>
#include <cstring>

#include "ui/main_window.h"

int main(int argc, char** argv) {
  QApplication app(argc, argv);
  // Independent settings identity; never inherits any previous host settings.
  QApplication::setApplicationName(QStringLiteral("HI04S2_live"));
  QApplication::setOrganizationName(QStringLiteral("HI04S2_live"));

  qRegisterMetaType<FrameData>("FrameData");
  qRegisterMetaType<NavStartConfig>("NavStartConfig");
  qRegisterMetaType<SerialConfig>("SerialConfig");
  qRegisterMetaType<mpu::CsvRow>("mpu::CsvRow");

  const char* selftest_csv = nullptr;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--selftest") == 0 && i + 1 < argc) selftest_csv = argv[++i];
  }

  MainWindow w;
  if (selftest_csv) {
    QObject::connect(&w, &MainWindow::selfTestDone, &app, &QCoreApplication::quit);
    w.startSelfTest(QString::fromLocal8Bit(selftest_csv));
    app.exec();
    const NavSnapshot s = w.selfTestSnapshot();
    std::printf(
        "SELFTEST_P %.17g %.17g %.17g\n"
        "SELFTEST_V %.17g %.17g %.17g\n"
        "SELFTEST_Q %.17g %.17g %.17g %.17g\n"
        "SELFTEST_SIGMA %.17g\n"
        "SELFTEST_COUNTS %d %d %d\n"
        "SELFTEST_REJ %d %d %d\n"
        "SELFTEST_T %.17g\n"
        "SELFTEST_FRAMES %llu\n",
        s.p[0], s.p[1], s.p[2], s.v[0], s.v[1], s.v[2], s.qw, s.qx, s.qy, s.qz, s.sigma,
        s.accepted[0], s.accepted[1], s.accepted[2], s.rejected[0], s.rejected[1],
        s.rejected[2], s.t, (unsigned long long)s.frames);
    return 0;
  }

  w.show();
  return app.exec();
}
