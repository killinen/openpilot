import json
import textwrap
from pathlib import Path

NOTICES = Path(__file__).parents[1] / "startup_notices.json"

# What qt/startup_notice.cc shows on the 2160x1080 screen without scrolling. Average text gets a few
# more characters on a line, so this errs on the safe side.
MAX_TITLE_CHARS = 40
MAX_LINE_CHARS = 60
MAX_LINES = 9


def lines_on_screen(text: str) -> int:
  return sum(len(textwrap.wrap(paragraph, MAX_LINE_CHARS)) or 1 for paragraph in text.split("\n"))


def test_notices_fit_on_the_screen():
  notices = json.loads(NOTICES.read_text(encoding="utf-8"))
  assert isinstance(notices, list)

  for notice in notices:
    assert set(notice) == {"title", "text"}
    title, text = notice["title"], notice["text"]
    assert title.strip() and text.strip()
    assert len(title) <= MAX_TITLE_CHARS
    assert "\n" not in title
    assert max(map(len, text.split())) <= MAX_LINE_CHARS  # longer words are cut off
    assert lines_on_screen(text) <= MAX_LINES
