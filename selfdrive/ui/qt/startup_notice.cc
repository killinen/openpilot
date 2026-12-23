#include "selfdrive/ui/qt/startup_notice.h"

#include <cmath>
#include <string>

#include <QCryptographicHash>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QScrollBar>
#include <QVBoxLayout>

#include "common/util.h"

const std::string CONFIRMED_PARAM = "ConfirmedStartupNotices";
const float DRIVING_SPEED = 1.0;  // m/s

StartupNotice::StartupNotice(QWidget *parent) : QFrame(parent) {
  QVBoxLayout *main_layout = new QVBoxLayout(this);
  main_layout->setContentsMargins(80, 60, 80, 60);
  main_layout->setSpacing(40);

  title = new QLabel(this);
  title->setObjectName("title");
  title->setTextFormat(Qt::PlainText);
  main_layout->addWidget(title);

  text = new QLabel(this);
  text->setTextFormat(Qt::PlainText);
  text->setAlignment(Qt::AlignTop | Qt::AlignLeft);
  text->setWordWrap(true);
  scroll = new ScrollView(text, this);
  scroll->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);
  main_layout->addWidget(scroll, 1);

  confirm_btn = new QPushButton(this);
  main_layout->addWidget(confirm_btn);

  setStyleSheet(R"(
    StartupNotice { background-color: black; }
    QLabel { color: white; font-size: 55px; }
    #title { font-size: 80px; font-weight: 600; }
    QPushButton {
      height: 160px;
      border-radius: 10px;
      color: white;
      background-color: #465BEA;
      font-size: 55px;
      font-weight: 500;
    }
    QPushButton:pressed { background-color: #3049F4; }
    QPushButton:disabled { background-color: #4F4F4F; }
  )");

  QObject::connect(confirm_btn, &QPushButton::clicked, this, &StartupNotice::confirm);
  QObject::connect(uiState(), &UIState::uiUpdate, this, &StartupNotice::updateState);
}

bool StartupNotice::loadNext() {
  const QString confirmed = QString::fromStdString(params.get(CONFIRMED_PARAM));
  const QByteArray file = QByteArray::fromStdString(util::read_file("startup_notices.json"));

  for (const QJsonValue &value : QJsonDocument::fromJson(file).array()) {
    const QString new_title = value["title"].toString();
    const QString new_text = value["text"].toString();
    const QString id = QCryptographicHash::hash((new_title + "\n" + new_text).toUtf8(), QCryptographicHash::Sha1).toHex();
    if (confirmed.contains(id)) continue;

    notice_id = id;
    frames_shown = 0;
    title->setText(new_title);
    text->setText(new_text);
    scroll->verticalScrollBar()->setValue(0);
    confirm_btn->setText("Got it");
    confirm_btn->setEnabled(false);
    return true;
  }
  return false;
}

void StartupNotice::showEvent(QShowEvent *event) {
  // The text was set while hidden, when Qt does not update the scroll range
  text->updateGeometry();
}

void StartupNotice::updateState(const UIState &s) {
  if (!isVisible()) return;

  const SubMaster &sm = *(s.sm);
  if (sm.rcv_frame("carState") > s.scene.started_frame &&
      std::abs(sm["carState"].getCarState().getVEgo()) > DRIVING_SPEED) {
    emit closed();
    return;
  }

  // Keep the screen lit, also when it is set to stay dark while driving
  device()->resetInteractiveTimeout();

  // Unlock the button once all of the text has been on the screen
  if (!confirm_btn->isEnabled() && device()->isAwake() && ++frames_shown > UI_FREQ) {
    const QScrollBar *bar = scroll->verticalScrollBar();
    const bool all_seen = bar->value() >= bar->maximum();
    confirm_btn->setText(all_seen ? "Got it" : "Scroll down to continue");
    confirm_btn->setEnabled(all_seen);
  }
}

void StartupNotice::confirm() {
  params.put(CONFIRMED_PARAM, params.get(CONFIRMED_PARAM) + notice_id.toStdString() + "\n");
  if (!loadNext()) {
    emit closed();
  }
}
