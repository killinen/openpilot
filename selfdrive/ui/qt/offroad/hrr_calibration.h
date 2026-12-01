#pragma once

#include <QJsonObject>
#include <QLabel>
#include <QProgressBar>
#include <QPushButton>
#include <QStackedLayout>
#include <QTimer>

#include "common/params.h"
#include "selfdrive/ui/qt/widgets/input.h"

class HrrValueRow;

// Guided HRR torque calibration (DLY + SVEC_ZERO_OFFSET) for the LS600h.
// The work is done by selfdrive/debug/hrr_torque_calibd.py, which manager runs in place of pandad
// while the HrrTorqueCalibration param is set. This dialog only writes commands and shows status.
class HrrTorqueCalibrationDialog : public DialogBase {
  Q_OBJECT

public:
  explicit HrrTorqueCalibrationDialog(QWidget *parent);

private:
  enum Page { INTRO, WAITING, READY, ADVANCED, MANUAL, RUNNING, RESULT, FINISHED };

  QWidget *buildIntro();
  QWidget *buildWaiting();
  QWidget *buildReady();
  QWidget *buildAdvanced();
  QWidget *buildManual();
  QWidget *buildRunning();
  QWidget *buildResult();
  QWidget *buildFinished();

  void poll();
  void showStatus(const QJsonObject &status);
  void requestSession();
  void sendCommand(const QJsonObject &command);
  void startCalibration(int dly_start, int dly_offset, int validation_torque);
  void cancelSession();
  void closeDialog();

  Params params;
  QTimer timer;
  QStackedLayout *stack;
  bool session_seen = false;
  bool subpage_open = false;  // Advanced or manual page is showing
  bool command_pending = false;
  bool cancelling = false;
  QJsonObject current;

  QLabel *waiting_title;
  QLabel *waiting_hint;
  QLabel *ready_current;
  QLabel *ready_warning;
  QPushButton *default_btn;
  HrrValueRow *dly_row;
  HrrValueRow *offset_row;
  HrrValueRow *torque_row;
  HrrValueRow *manual_dly_row;
  HrrValueRow *manual_zero_row;
  QLabel *running_stage;
  QProgressBar *running_progress;
  QLabel *running_log;
  QLabel *running_warnings;
  QLabel *result_summary;
  QLabel *result_details;
  QLabel *finished_title;
  QLabel *finished_details;
};
