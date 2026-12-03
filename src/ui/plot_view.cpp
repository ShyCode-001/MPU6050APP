#include "plot_view.h"

#include <QComboBox>
#include <QLabel>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

namespace {
constexpr double WINDOW_S = 10.0;   // visible time window
constexpr size_t MAX_POINTS = 6000; // 12 s at 500 Hz

struct SeriesDef {
  const char* title;
  int n;
  int kind;  // 0=raw acc 1=cal acc 2=gyro 3=lin 4=v 5=p 6=shoe
};
const SeriesDef kSeries[] = {
    {"原始加速度 raw_a [m/s²]", 3, 0},
    {"校准加速度 cal_a [m/s²]", 3, 1},
    {"角速度 gyro [rad/s]", 3, 2},
    {"线性加速度 lin [m/s²]", 3, 3},
    {"速度 v [m/s]", 3, 4},
    {"位置 p [m]", 3, 5},
    {"SHOE 评分 / 静止", 1, 6},
};
constexpr int N_SERIES = int(sizeof(kSeries) / sizeof(kSeries[0]));
const QColor kColors[3] = {QColor(0xe0, 0x5a, 0x4a), QColor(0x43, 0xc0, 0x5e),
                           QColor(0x4f, 0x8f, 0xe0)};
}  // namespace

PlotView::PlotView(QWidget* parent) : QWidget(parent) {
  selector_ = new QComboBox(this);
  for (const auto& s : kSeries) selector_->addItem(QString::fromUtf8(s.title));
  connect(selector_, &QComboBox::currentIndexChanged, this, [this](int i) {
    selected_ = i;
    update();
  });
  auto lay = new QVBoxLayout(this);
  lay->setContentsMargins(0, 0, 0, 0);
  lay->setSpacing(0);
  auto top = new QHBoxLayout();
  top->setContentsMargins(6, 2, 6, 2);
  top->addWidget(new QLabel(QStringLiteral("曲线: "), this));
  top->addWidget(selector_);
  top->addStretch(1);
  lay->addLayout(top);
  auto spacer = new QWidget(this);
  spacer->setAttribute(Qt::WA_TransparentForMouseEvents);
  lay->addWidget(spacer, 1);
  setMinimumHeight(190);
}

void PlotView::appendPoints(const std::vector<PlotPoint>& pts) {
  for (const auto& p : pts) {
    buf_.push_back(p);
    while (buf_.size() > MAX_POINTS) buf_.pop_front();
  }
  update();
}

void PlotView::clearPlots() {
  buf_.clear();
  update();
}

void PlotView::paintEvent(QPaintEvent*) {
  QPainter g(this);
  g.fillRect(rect(), QColor(0x17, 0x1b, 0x21));
  const QRectF area(46, 26, width() - 52, height() - 34);
  if (area.width() < 50 || area.height() < 30) return;

  const SeriesDef& def = kSeries[selected_];
  double t1 = buf_.empty() ? 0 : buf_.back().t;
  double t0 = t1 - WINDOW_S;
  std::deque<PlotPoint> win;
  for (auto it = buf_.rbegin(); it != buf_.rend(); ++it) {
    if (it->t < t0) break;
    win.push_front(*it);
  }

  auto fieldOf = [&](const PlotPoint& p, int i) -> double {
    switch (def.kind) {
      case 0: return p.raw[i];
      case 1: return p.cal[i];
      case 2: return p.raw[3 + i];
      case 3: return p.lin[i];
      case 4: return p.v[i];
      case 5: return p.p[i];
      default: return p.score;
    }
  };

  double lo = 0, hi = 1;
  if (!win.empty()) {
    lo = hi = fieldOf(win.front(), 0);
    for (const auto& p : win)
      for (int i = 0; i < def.n; ++i) {
        const double v = fieldOf(p, i);
        lo = std::min(lo, v);
        hi = std::max(hi, v);
      }
  }
  if (def.kind == 6) lo = std::min(lo, 0.0);
  if (hi - lo < 1e-6) hi = lo + 1e-3;
  const double pad = (hi - lo) * 0.08;
  lo -= pad;
  hi += pad;

  g.setPen(QPen(QColor(0x3a, 0x42, 0x4c), 1));
  g.drawRect(area);
  g.drawText(QRectF(0, 2, width(), 20), Qt::AlignLeft,
             QString::fromUtf8(def.title) + QStringLiteral("   (最近 %1 s)").arg(WINDOW_S, 0, 'f', 0));
  for (int i = 0; i <= 4; ++i) {
    const double v = lo + (hi - lo) * i / 4;
    const double yy = area.bottom() - (v - lo) / (hi - lo) * area.height();
    g.setPen(QPen(QColor(0x2a, 0x30, 0x38), 1, Qt::DotLine));
    g.drawLine(QPointF(area.left(), yy), QPointF(area.right(), yy));
    g.setPen(QColor(0x8a, 0x94, 0x9e));
    g.drawText(QRectF(0, yy - 7, 42, 14), Qt::AlignRight, QString::number(v, 'g', 3));
  }

  // stationary shading
  if (!win.empty()) {
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(0x1f, 0x5f, 0xc4, 36));
    double seg_start = -1;
    for (const auto& p : win) {
      if (p.stationary && seg_start < 0) seg_start = p.t;
      if (!p.stationary && seg_start >= 0) {
        const double x0 = area.left() + (seg_start - t0) / WINDOW_S * area.width();
        const double x1 = area.left() + (p.t - t0) / WINDOW_S * area.width();
        g.drawRect(QRectF(x0, area.top(), x1 - x0, area.height()));
        seg_start = -1;
      }
    }
    if (seg_start >= 0) {
      const double x0 = area.left() + (seg_start - t0) / WINDOW_S * area.width();
      g.drawRect(QRectF(x0, area.top(), area.right() - x0, area.height()));
    }
  }

  // curves
  for (int i = 0; i < def.n; ++i) {
    g.setPen(QPen(kColors[i], 1.3));
    QPointF prev;
    bool started = false;
    for (const auto& p : win) {
      const double x = area.left() + (p.t - t0) / WINDOW_S * area.width();
      const double v = fieldOf(p, i);
      const double y = area.bottom() - (v - lo) / (hi - lo) * area.height();
      if (!started) {
        g.drawPoint(QPointF(x, y));
        started = true;
      } else {
        g.drawLine(prev, QPointF(x, y));
      }
      prev = QPointF(x, y);
    }
  }
  // legend
  if (def.kind == 6) {
    g.setPen(kColors[0]);
    g.drawText(QRectF(area.left() + 4, area.top() + 2, 200, 14), Qt::AlignLeft,
               QStringLiteral("SHOE 评分 (蓝色底=静止)"));
  } else {
    const char* axes[3] = {"X", "Y", "Z"};
    for (int i = 0; i < def.n; ++i) {
      g.setPen(kColors[i]);
      g.drawText(QRectF(area.left() + 4 + i * 44, area.top() + 2, 42, 14), Qt::AlignLeft,
                 QString::fromUtf8(axes[i]));
    }
  }
}
