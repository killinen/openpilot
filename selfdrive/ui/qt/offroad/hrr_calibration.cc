#include "selfdrive/ui/qt/offroad/hrr_calibration.h"

#include <algorithm>
#include <functional>
#include <string>

#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QVBoxLayout>

namespace {

const char *kRequestParam = "HrrTorqueCalibration";
const char *kCommandParam = "HrrTorqueCalibrationCommand";
const char *kStatusParam = "HrrTorqueCalibrationStatus";

QLabel *makeLabel(const QString &text, const QString &style, QWidget *parent) {
  QLabel *label = new QLabel(text, parent);
  label->setWordWrap(true);
  label->setStyleSheet(style);
  return label;
}

QLabel *makeTitle(const QString &text, QWidget *parent) {
  return makeLabel(text, "font-size: 70px; font-weight: bold;", parent);
}

QLabel *makeBody(const QString &text, QWidget *parent) {
  QLabel *label = makeLabel(text, "font-size: 45px; font-weight: light; color: #C9C9C9;", parent);
  label->setTextFormat(Qt::RichText);
  return label;
}

QPushButton *makeButton(const QString &text, bool primary, QWidget *parent) {
  QPushButton *btn = new QPushButton(text, parent);
  if (primary) {
    btn->setStyleSheet("QPushButton { background-color: #465BEA; } QPushButton:pressed { background-color: #3049F4; }");
  }
  return btn;
}

QWidget *makePage(QWidget *parent, QVBoxLayout **layout) {
  QWidget *page = new QWidget(parent);
  *layout = new QVBoxLayout(page);
  (*layout)->setContentsMargins(60, 60, 60, 60);
  (*layout)->setSpacing(30);
  return page;
}

QHBoxLayout *addButtonRow(QVBoxLayout *layout) {
  QHBoxLayout *row = new QHBoxLayout();
  row->setSpacing(30);
  layout->addStretch(1);
  layout->addLayout(row);
  return row;
}

bool isTerminal(const QString &state) {
  return state == "done" || state == "aborted" || state == "error";
}

}  // namespace

// One adjustable integer setting for the advanced page: title, -, value, +.
class HrrValueRow : public QWidget {
public:
  using Formatter = std::function<QString(int)>;

  HrrValueRow(const QString &title, const QString &suffix, int step, QWidget *parent, Formatter formatter = nullptr)
      : QWidget(parent), suffix(suffix), step(step), formatter(formatter) {
    QHBoxLayout *layout = new QHBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(25);
    layout->addWidget(makeLabel(title, "font-size: 50px;", this), 1);

    QPushButton *minus = new QPushButton("−", this);
    QPushButton *plus = new QPushButton("+", this);
    for (QPushButton *btn : {minus, plus}) {
      btn->setFixedSize(150, 130);
      btn->setAutoRepeat(true);
    }
    value_label = makeLabel("", "font-size: 55px; font-weight: 500;", this);
    value_label->setAlignment(Qt::AlignCenter);
    value_label->setFixedWidth(330);

    layout->addWidget(minus);
    layout->addWidget(value_label);
    layout->addWidget(plus);
    connect(minus, &QPushButton::clicked, [=]() { setValue(value - this->step); });
    connect(plus, &QPushButton::clicked, [=]() { setValue(value + this->step); });
  }

  void configure(int minimum_value, int maximum_value, int initial) {
    minimum = minimum_value;
    maximum = maximum_value;
    setValue(initial);
  }

  int current() const { return value; }

private:
  void setValue(int new_value) {
    value = std::clamp(new_value, minimum, maximum);
    value_label->setText(formatter ? formatter(value) : QString::number(value) + suffix);
  }

  QString suffix;
  int step;
  Formatter formatter;
  int minimum = 0;
  int maximum = 0;
  int value = 0;
  QLabel *value_label;
};

HrrTorqueCalibrationDialog::HrrTorqueCalibrationDialog(QWidget *parent) : DialogBase(parent) {
  QVBoxLayout *main_layout = new QVBoxLayout(this);
  main_layout->setContentsMargins(0, 0, 0, 0);
  QFrame *container = new QFrame(this);
  container->setStyleSheet("QFrame { background-color: #1B1B1B; }");
  main_layout->addWidget(container);

  stack = new QStackedLayout(container);
  stack->insertWidget(INTRO, buildIntro());
  stack->insertWidget(WAITING, buildWaiting());
  stack->insertWidget(READY, buildReady());
  stack->insertWidget(ADVANCED, buildAdvanced());
  stack->insertWidget(MANUAL, buildManual());
  stack->insertWidget(RUNNING, buildRunning());
  stack->insertWidget(RESULT, buildResult());
  stack->insertWidget(FINISHED, buildFinished());

  // Re-opening the dialog while a calibration is active resumes its status.
  session_seen = !params.get(kRequestParam).empty();
  if (!session_seen) {
    params.remove(kStatusParam);
  }
  stack->setCurrentIndex(INTRO);

  connect(&timer, &QTimer::timeout, this, &HrrTorqueCalibrationDialog::poll);
  timer.start(250);
  poll();
}

QWidget *HrrTorqueCalibrationDialog::buildIntro() {
  QVBoxLayout *layout;
  QWidget *page = makePage(this, &layout);
  layout->addWidget(makeTitle(tr("HRR Torque Calibration"), page));
  layout->addWidget(makeBody(tr(
    "Finds the HRR <b>DLY</b> and <b>SVEC zero offset</b> that make the measured steering torque read zero "
    "with no load, then checks the best candidates with a small torque in both directions. "
    "It takes about 10 minutes.<br><br>"
    "<b>Before you start:</b><br>"
    "• The car is parked and secured.<br>"
    "• Nobody touches the steering wheel or linkage during the run.<br>"
    "• Be ready to switch off the ignition.<br><br>"
    "openpilot's Panda connection is stopped while calibrating and comes back when you close this screen. "
    "Nothing is written to the HRR flash unless you choose Save at the end.<br><br>"
    "After connecting you can also enter DLY and zero offset values by hand instead of calibrating."), page));

  QHBoxLayout *buttons = addButtonRow(layout);
  QPushButton *cancel = makeButton(tr("Cancel"), false, page);
  QPushButton *start = makeButton(tr("Connect to HRR"), true, page);
  buttons->addWidget(cancel);
  buttons->addWidget(start);
  connect(cancel, &QPushButton::clicked, this, &HrrTorqueCalibrationDialog::reject);
  connect(start, &QPushButton::clicked, this, &HrrTorqueCalibrationDialog::requestSession);
  return page;
}

QWidget *HrrTorqueCalibrationDialog::buildWaiting() {
  QVBoxLayout *layout;
  QWidget *page = makePage(this, &layout);
  waiting_title = makeTitle(tr("Starting calibration…"), page);
  waiting_hint = makeBody("", page);
  layout->addWidget(waiting_title);
  layout->addWidget(waiting_hint);

  QHBoxLayout *buttons = addButtonRow(layout);
  QPushButton *cancel = makeButton(tr("Cancel"), false, page);
  buttons->addWidget(cancel);
  connect(cancel, &QPushButton::clicked, this, &HrrTorqueCalibrationDialog::cancelSession);
  return page;
}

QWidget *HrrTorqueCalibrationDialog::buildReady() {
  QVBoxLayout *layout;
  QWidget *page = makePage(this, &layout);
  layout->addWidget(makeTitle(tr("HRR connected"), page));
  ready_current = makeBody("", page);
  ready_warning = makeLabel("", "font-size: 45px; color: #FFB020;", page);
  ready_warning->setVisible(false);
  layout->addWidget(ready_current);
  layout->addWidget(ready_warning);

  default_btn = makeButton("", true, page);
  default_btn->setStyleSheet(default_btn->styleSheet() + " QPushButton { height: 200px; }");
  QPushButton *advanced = makeButton(tr("Advanced…"), false, page);
  QPushButton *manual = makeButton(tr("Enter values manually…"), false, page);
  layout->addSpacing(20);
  layout->addWidget(default_btn);
  QHBoxLayout *more = new QHBoxLayout();
  more->setSpacing(30);
  more->addWidget(advanced);
  more->addWidget(manual);
  layout->addLayout(more);

  QHBoxLayout *buttons = addButtonRow(layout);
  QPushButton *cancel = makeButton(tr("Cancel"), false, page);
  buttons->addWidget(cancel);

  connect(default_btn, &QPushButton::clicked, [=]() {
    QJsonObject defaults = params.get(kStatusParam).empty() ? QJsonObject() :
      QJsonDocument::fromJson(QByteArray::fromStdString(params.get(kStatusParam))).object()["defaults"].toObject();
    startCalibration(current["dly"].toInt(), defaults["dly_offset"].toInt(5), defaults["validation_torque"].toInt(100));
  });
  connect(advanced, &QPushButton::clicked, [=]() {
    QJsonObject status = QJsonDocument::fromJson(QByteArray::fromStdString(params.get(kStatusParam))).object();
    QJsonObject limits = status["limits"].toObject();
    QJsonObject defaults = status["defaults"].toObject();
    dly_row->configure(0, limits["max_dly"].toInt(127), current["dly"].toInt());
    offset_row->configure(0, limits["max_dly_offset"].toInt(20), defaults["dly_offset"].toInt(5));
    torque_row->configure(0, limits["max_validation_torque"].toInt(300), defaults["validation_torque"].toInt(100));
    subpage_open = true;
    stack->setCurrentIndex(ADVANCED);
  });
  connect(manual, &QPushButton::clicked, [=]() {
    QJsonObject limits = QJsonDocument::fromJson(QByteArray::fromStdString(params.get(kStatusParam))).object()["limits"].toObject();
    const int max_zero = limits["max_zero"].toInt(135);
    manual_dly_row->configure(0, limits["max_dly"].toInt(127), current["dly"].toInt());
    manual_zero_row->configure(-max_zero, max_zero, current["zero"].toInt());
    subpage_open = true;
    stack->setCurrentIndex(MANUAL);
  });
  connect(cancel, &QPushButton::clicked, this, &HrrTorqueCalibrationDialog::cancelSession);
  return page;
}

QWidget *HrrTorqueCalibrationDialog::buildAdvanced() {
  QVBoxLayout *layout;
  QWidget *page = makePage(this, &layout);
  layout->addWidget(makeTitle(tr("Advanced calibration"), page));
  dly_row = new HrrValueRow(tr("DLY sweep centre"), "", 1, page);
  offset_row = new HrrValueRow(tr("DLY sweep ±"), "", 1, page);
  torque_row = new HrrValueRow(tr("Validation torque"), " Ncm", 10, page);
  layout->addWidget(dly_row);
  layout->addWidget(offset_row);
  layout->addWidget(torque_row);
  layout->addWidget(makeBody(tr(
    "Every DLY from centre − offset to centre + offset is tested. Widen the sweep if the last run "
    "warned that the best DLY was at the edge. Use a validation torque that cannot turn the wheel; "
    "0 Ncm skips the loaded check."), page));

  QHBoxLayout *buttons = addButtonRow(layout);
  QPushButton *back = makeButton(tr("Back"), false, page);
  QPushButton *start = makeButton(tr("Start"), true, page);
  buttons->addWidget(back);
  buttons->addWidget(start);
  connect(back, &QPushButton::clicked, [=]() {
    subpage_open = false;
    stack->setCurrentIndex(READY);
  });
  connect(start, &QPushButton::clicked, [=]() {
    startCalibration(dly_row->current(), offset_row->current(), torque_row->current());
  });
  return page;
}

QWidget *HrrTorqueCalibrationDialog::buildManual() {
  QVBoxLayout *layout;
  QWidget *page = makePage(this, &layout);
  layout->addWidget(makeTitle(tr("Enter values manually"), page));
  manual_dly_row = new HrrValueRow(tr("DLY"), "", 1, page);
  manual_zero_row = new HrrValueRow(tr("SVEC zero offset"), "", 1, page, [](int tenths) {
    return QString("%1%2°").arg(tenths > 0 ? "+" : "").arg(tenths / 10.0, 0, 'f', 1);
  });
  layout->addWidget(manual_dly_row);
  layout->addWidget(manual_zero_row);
  layout->addWidget(makeBody(tr(
    "Writes these values straight to the HRR flash, with no sweep or check. "
    "They start out as the HRR's current values. The zero offset moves in 0.1° steps."), page));

  QHBoxLayout *buttons = addButtonRow(layout);
  QPushButton *back = makeButton(tr("Back"), false, page);
  QPushButton *save = makeButton(tr("Save to HRR"), true, page);
  buttons->addWidget(back);
  buttons->addWidget(save);
  connect(back, &QPushButton::clicked, [=]() {
    subpage_open = false;
    stack->setCurrentIndex(READY);
  });
  connect(save, &QPushButton::clicked, [=]() {
    const int dly = manual_dly_row->current();
    const int zero = manual_zero_row->current();
    if (dly == current["dly"].toInt() && zero == current["zero"].toInt() && !current["dirty"].toBool()) {
      ConfirmationDialog::alert(tr("These are already the HRR's saved values."), this);
      return;
    }
    const QString prompt = tr("Write DLY %1 and zero offset %2 (%3°) to the HRR flash?")
                           .arg(dly).arg(zero).arg(zero / 10.0, 0, 'f', 1);
    if (!ConfirmationDialog::confirm(prompt, tr("Save"), this)) {
      return;
    }
    sendCommand({{"cmd", "manual"}, {"dly", dly}, {"zero", zero}});
    subpage_open = false;
    command_pending = true;
    running_stage->setText(tr("Saving to HRR flash…"));
    running_progress->setValue(0);
    running_log->clear();
    stack->setCurrentIndex(RUNNING);
  });
  return page;
}

QWidget *HrrTorqueCalibrationDialog::buildRunning() {
  QVBoxLayout *layout;
  QWidget *page = makePage(this, &layout);
  layout->addWidget(makeTitle(tr("Calibrating — hands off the wheel"), page));
  running_stage = makeLabel("", "font-size: 50px;", page);
  running_progress = new QProgressBar(page);
  running_progress->setRange(0, 1000);
  running_progress->setTextVisible(false);
  running_progress->setFixedHeight(40);
  running_progress->setStyleSheet(
    "QProgressBar { background-color: #333333; border-radius: 10px; }"
    "QProgressBar::chunk { background-color: #465BEA; border-radius: 10px; }");
  running_log = makeLabel("", "font-size: 30px; font-family: 'JetBrains Mono', monospace; color: #9A9A9A;", page);
  running_log->setTextFormat(Qt::PlainText);
  running_log->setAlignment(Qt::AlignLeft | Qt::AlignTop);
  running_warnings = makeLabel("", "font-size: 40px; color: #FFB020;", page);
  running_warnings->setTextFormat(Qt::PlainText);
  running_warnings->setVisible(false);
  layout->addWidget(running_stage);
  layout->addWidget(running_progress);
  layout->addWidget(running_warnings);
  layout->addWidget(running_log, 1);

  QHBoxLayout *buttons = new QHBoxLayout();
  layout->addLayout(buttons);
  QPushButton *abort = makeButton(tr("Abort"), false, page);
  abort->setStyleSheet("QPushButton { background-color: #E22C2C; } QPushButton:pressed { background-color: #FF2424; }");
  buttons->addWidget(abort);
  connect(abort, &QPushButton::clicked, [=]() {
    if (ConfirmationDialog::confirm(tr("Abort the calibration? The original HRR settings will be restored."), tr("Abort"), this)) {
      sendCommand({{"cmd", "abort"}});
    }
  });
  return page;
}

QWidget *HrrTorqueCalibrationDialog::buildResult() {
  QVBoxLayout *layout;
  QWidget *page = makePage(this, &layout);
  layout->addWidget(makeTitle(tr("Calibration result"), page));
  result_summary = makeBody("", page);
  result_details = makeBody("", page);
  layout->addWidget(result_summary);
  layout->addWidget(result_details);

  QHBoxLayout *buttons = addButtonRow(layout);
  QPushButton *discard = makeButton(tr("Discard"), false, page);
  QPushButton *save = makeButton(tr("Save to HRR"), true, page);
  buttons->addWidget(discard);
  buttons->addWidget(save);
  connect(discard, &QPushButton::clicked, [=]() { sendCommand({{"cmd", "discard"}}); });
  connect(save, &QPushButton::clicked, [=]() {
    if (ConfirmationDialog::confirm(tr("Write the recommended DLY and zero offset to the HRR flash?"), tr("Save"), this)) {
      sendCommand({{"cmd", "save"}});
    }
  });
  return page;
}

QWidget *HrrTorqueCalibrationDialog::buildFinished() {
  QVBoxLayout *layout;
  QWidget *page = makePage(this, &layout);
  finished_title = makeTitle("", page);
  finished_details = makeBody("", page);
  layout->addWidget(finished_title);
  layout->addWidget(finished_details);

  QHBoxLayout *buttons = addButtonRow(layout);
  QPushButton *close = makeButton(tr("Close"), true, page);
  buttons->addWidget(close);
  connect(close, &QPushButton::clicked, this, &HrrTorqueCalibrationDialog::closeDialog);
  return page;
}

void HrrTorqueCalibrationDialog::requestSession() {
  params.remove(kCommandParam);
  params.remove(kStatusParam);
  params.put(kRequestParam, "1");
  session_seen = true;
  subpage_open = false;
  command_pending = false;
  cancelling = false;
  waiting_title->setText(tr("Starting calibration…"));
  waiting_hint->setText(tr("Stopping pandad and opening the Panda."));
  stack->setCurrentIndex(WAITING);
}

void HrrTorqueCalibrationDialog::sendCommand(const QJsonObject &command) {
  params.put(kCommandParam, QJsonDocument(command).toJson(QJsonDocument::Compact).toStdString());
}

void HrrTorqueCalibrationDialog::startCalibration(int dly_start, int dly_offset, int validation_torque) {
  bool allow_dirty = false;
  if (current["dirty"].toBool()) {
    if (!ConfirmationDialog::confirm(tr("The HRR has active settings that differ from its flash. "
                                        "Calibrate from them anyway?"), tr("Start"), this)) {
      return;
    }
    allow_dirty = true;
  }
  sendCommand({{"cmd", "start"}, {"dly_start", dly_start}, {"dly_offset", dly_offset},
               {"validation_torque", validation_torque}, {"allow_dirty", allow_dirty}});
  subpage_open = false;
  command_pending = true;
  running_stage->setText(tr("Starting…"));
  running_progress->setValue(0);
  running_log->clear();
  stack->setCurrentIndex(RUNNING);
}

void HrrTorqueCalibrationDialog::cancelSession() {
  if (params.get(kStatusParam).empty()) {
    // The calibration process has not started yet: withdrawing the request is enough.
    params.remove(kRequestParam);
    reject();
    return;
  }
  sendCommand({{"cmd", "abort"}});
  command_pending = true;
  cancelling = true;
  waiting_title->setText(tr("Cancelling…"));
  waiting_hint->setText("");
  stack->setCurrentIndex(WAITING);
}

void HrrTorqueCalibrationDialog::closeDialog() {
  if (params.get(kRequestParam).empty()) {
    params.remove(kStatusParam);
  }
  accept();
}

void HrrTorqueCalibrationDialog::poll() {
  if (!session_seen) {
    return;
  }
  const bool active = !params.get(kRequestParam).empty();
  const std::string raw = params.get(kStatusParam);
  QJsonObject status = raw.empty() ? QJsonObject() : QJsonDocument::fromJson(QByteArray::fromStdString(raw)).object();

  if (!active && !isTerminal(status["state"].toString())) {
    status["state"] = "error";
    status["message"] = tr("The calibration process stopped unexpectedly.");
    status["hint"] = tr("Check the HRR settings with hrr_can_test.py before driving.");
  }
  if (status.isEmpty()) {
    return;  // request sent, process not up yet: keep the WAITING page
  }
  showStatus(status);
}

void HrrTorqueCalibrationDialog::showStatus(const QJsonObject &status) {
  const QString state = status["state"].toString();
  if (status.contains("current")) {
    current = status["current"].toObject();
  }

  if (state == "starting" || state == "waiting_hrr") {
    // Keep a pending "Cancelling…" on screen until the process reports the outcome.
    if (!cancelling) {
      waiting_title->setText(status["message"].toString());
      waiting_hint->setText(status["hint"].toString());
    }
    stack->setCurrentIndex(WAITING);

  } else if (state == "ready") {
    if (command_pending) {
      return;  // a start or cancel command is on its way
    }
    const int dly = current["dly"].toInt();
    const int zero = current["zero"].toInt();
    ready_current->setText(tr("Current HRR settings: <b>DLY %1</b>, <b>zero %2</b> (%3°).")
                           .arg(dly).arg(zero > 0 ? "+" + QString::number(zero) : QString::number(zero))
                           .arg(zero / 10.0, 0, 'f', 1));
    ready_warning->setText(tr("The HRR has unsaved active settings (they differ from flash)."));
    ready_warning->setVisible(current["dirty"].toBool());
    QJsonObject defaults = status["defaults"].toObject();
    default_btn->setText(tr("Default calibration\nDLY %1 ± %2 · %3 Ncm check")
                         .arg(dly).arg(defaults["dly_offset"].toInt(5)).arg(defaults["validation_torque"].toInt(100)));
    if (!subpage_open) {
      stack->setCurrentIndex(READY);
    }

  } else if (state == "running" || state == "saving") {
    command_pending = false;
    running_stage->setText(state == "saving" ? tr("Saving to HRR flash…") : status["stage"].toString());
    running_progress->setValue(static_cast<int>(status["progress"].toDouble() * 1000));
    QStringList lines;
    for (const QJsonValue &line : status["log"].toArray()) {
      lines << line.toString();
    }
    running_log->setText(lines.join("\n"));
    // EPS warnings (intermittent or pending faults): the run continues, so show only the latest few.
    QStringList warnings;
    for (const QJsonValue &warning : status["warnings"].toArray()) {
      warnings << "⚠ " + warning.toString();
    }
    running_warnings->setText(warnings.mid(std::max(0, static_cast<int>(warnings.size()) - 3)).join("\n"));
    running_warnings->setVisible(!warnings.isEmpty());
    stack->setCurrentIndex(RUNNING);

  } else if (state == "result") {
    if (stack->currentIndex() == RESULT) {
      return;
    }
    const QJsonObject result = status["result"].toObject();
    const int dly = result["dly"].toInt();
    const int zero = result["zero"].toInt();
    auto signedText = [](int value) { return value > 0 ? "+" + QString::number(value) : QString::number(value); };
    result_summary->setText(tr("Recommended <b>DLY %1</b> (now %2) and <b>zero %3</b> = %4° (now %5).")
                            .arg(dly).arg(current["dly"].toInt())
                            .arg(signedText(zero)).arg(zero / 10.0, 0, 'f', 1)
                            .arg(signedText(current["zero"].toInt())));
    QString details = tr("Unloaded torque %1 Ncm, noise %2 Ncm.")
                      .arg(result["zero_mean"].toDouble(), 0, 'f', 1).arg(result["zero_std"].toDouble(), 0, 'f', 1);
    if (result.contains("response")) {
      details += "<br>" + tr("Loaded response %1 Ncm, asymmetry %2 %, return to zero %3 Ncm RMS.")
                 .arg(result["response"].toDouble(), 0, 'f', 1).arg(result["asymmetry"].toDouble(), 0, 'f', 0)
                 .arg(result["return_rms"].toDouble(), 0, 'f', 1);
    }
    const QJsonArray cautions = result["cautions"].toArray();
    if (cautions.isEmpty()) {
      details += "<br><br><span style='color:#4CD964;'><b>" + tr("PASS") + "</b></span> " +
                 (result.contains("response") ? tr("centred, symmetric, repeatable and stable under load.")
                                              : tr("centred with no load (loaded check skipped)."));
    } else {
      details += "<br><br><span style='color:#FFB020;'><b>" + tr("CAUTION") + "</b></span>";
      for (const QJsonValue &caution : cautions) {
        details += "<br>• " + caution.toString().toHtmlEscaped();
      }
    }
    result_details->setText(details);
    stack->setCurrentIndex(RESULT);

  } else if (isTerminal(state)) {
    command_pending = false;
    cancelling = false;
    if (state == "done") {
      finished_title->setText(status["saved"].toBool() ? tr("Calibration saved") : tr("Calibration not saved"));
    } else {
      finished_title->setText(state == "aborted" ? tr("Calibration aborted") :
                              status["eps_hard_fault"].toBool() ? tr("EPS hard fault") : tr("Calibration failed"));
    }
    QString details = status["message"].toString().toHtmlEscaped();
    if (!status["hint"].toString().isEmpty()) {
      details += "<br>" + status["hint"].toString().toHtmlEscaped();
    }
    if (status["restore_failed"].toBool()) {
      details += "<br><br><span style='color:#FFB020;'>" +
                 tr("The original settings could not be restored. Power-cycle the HRR to reload them from flash.") +
                 "</span>";
    }
    if (status.contains("log_path")) {
      details += "<br><br>" + tr("Full log: %1").arg(status["log_path"].toString().toHtmlEscaped());
    }
    finished_details->setText(details);
    stack->setCurrentIndex(FINISHED);
  }
}
