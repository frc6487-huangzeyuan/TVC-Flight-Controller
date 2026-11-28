#pragma once
#include "Protocol.h"

namespace tvc {

// USB 与网络共用解析器，状态/参数读取可并行，动作控制由一个连接持有。
struct CommandRouter {
  Commands &commands;
  int owner = -1;

  const char *dispatch(char *line, uint32_t now, int source) {
    const bool stop = std::strcmp(line,"stop") == 0;
    const bool query = std::strcmp(line,"status") == 0 || std::strcmp(line,"config") == 0;
    const bool ping = std::strcmp(line,"ping") == 0;
    if (!stop && !query && owner >= 0 && owner != source) return "controller_busy";
    if (ping && owner != source) return nullptr;
    const char *error = commands.parse(line,now);
    if (stop) owner = -1;
    else if (!error && !query && !ping) owner = source;
    return error;
  }

  void disconnected(int source) {
    if (owner != source) return;
    commands.b.halt("controller_disconnected");
    owner = -1;
  }
};

struct CommandInput {
  char text[240]{};
  size_t used = 0;
  bool invalid = false;

  bool feed(int ch) {
    if (ch == '\r') return false;
    if (ch == '\n') {
      text[used] = 0;
      return true;
    }
    if (invalid) return false;
    if (used+1 < sizeof(text) && (ch == '\t' || (ch >= 32 && ch <= 126))) text[used++] = char(ch);
    else invalid = true;
    return false;
  }

  void reset() { used = 0; invalid = false; }

  const char *execute(CommandRouter &router, uint32_t now, int source) {
    if (invalid) return "invalid_line";
    if (used == 0) return nullptr;
    if (!checkFrame(text)) return "crc_mismatch";
    return router.dispatch(text,now,source);
  }
};

}  // namespace tvc
