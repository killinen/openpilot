#pragma once

#include <fcntl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <string>

#include "cereal/messaging/messaging.h"
#include "common/timing.h"
#include "common/util.h"

// The UI already receives these events. A private datagram socket exists only
// while the phone server needs copies. A slow receiver can drop a sample.
class PhoneTelemetryRelay {
public:
  explicit PhoneTelemetryRelay(const std::string &path) {
    address.sun_family = AF_UNIX;
    if (path.size() < sizeof(address.sun_path)) {
      memcpy(address.sun_path, path.c_str(), path.size() + 1);
    }
  }

  void update(const SubMaster &sm) {
    const uint64_t now = nanos_monotonic();
    if (now < next_send) return;
    next_send = now + 1000000000;
    if (!address.sun_path[0] || access(address.sun_path, F_OK) != 0) return;
    if (fd < 0) {
      fd = socket(AF_UNIX, SOCK_DGRAM, 0);
      if (fd < 0) return;
      fcntl(fd, F_SETFD, FD_CLOEXEC);
    }

    next_send = now + 200000000;
    for (const char *topic : {"carState", "controlsState", "deviceState"}) {
      if (!sm.rcv_frame(topic)) continue;
      MessageBuilder msg;
      msg.setRoot(sm[topic]);
      auto bytes = msg.toBytes();
      if (sendto(fd, bytes.begin(), bytes.size(), MSG_DONTWAIT,
                 reinterpret_cast<const sockaddr *>(&address), sizeof(address)) < 0) {
        if (errno == ENOENT || errno == ECONNREFUSED) {
          next_send = now + 1000000000;
          break;
        }
      }
    }
  }

private:
  sockaddr_un address = {};
  unique_fd fd;
  uint64_t next_send = 0;
};
