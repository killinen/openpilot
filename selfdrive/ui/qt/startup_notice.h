#pragma once

#include <QFrame>
#include <QLabel>
#include <QPushButton>

#include "common/params.h"
#include "selfdrive/ui/qt/widgets/scrollview.h"
#include "selfdrive/ui/ui.h"

// Shows the messages in selfdrive/ui/startup_notices.json, one at a time, when the car is switched on.
// A message comes back on every ignition until it is confirmed on the screen. Driving off closes it
// unconfirmed, because it covers the road view and the alerts.
//
// To show something new, replace the entries in the file: [{"title": "...", "text": "..."}]. An edited
// entry counts as a new message. tests/test_startup_notices.py checks that they fit on the screen.
class StartupNotice : public QFrame {
  Q_OBJECT

public:
  explicit StartupNotice(QWidget *parent = nullptr);
  bool loadNext();  // false when every message has been confirmed

signals:
  void closed();

private:
  void showEvent(QShowEvent *event) override;
  void updateState(const UIState &s);
  void confirm();

  Params params;
  QString notice_id;
  int frames_shown = 0;

  QLabel *title;
  QLabel *text;
  ScrollView *scroll;
  QPushButton *confirm_btn;
};
