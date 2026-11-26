#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <modbus/modbus.h>
#include <poll.h>

#include "config.h"
#include "softrobot_servo.h"

static volatile bool running = true;

static void handle_signal(int) { running = false; }

static void usage(const char *name) {
  std::cerr << "Usage: " << name << " [options] [tty]\n"
            << "Options:\n"
            << "  -b <baud>    Servo baud rate (default: " << SERVO_BAUD
            << ")\n"
            << "  -p <port>    Modbus TCP port (default: " << MODBUS_PORT
            << ")\n"
            << "  -d, --debug  Print all commands and states\n"
            << "  -h, --help   Show this help\n"
            << "Args:\n"
            << "  tty          Serial device for servos (default: " << SERVO_TTY
            << ")\n";
}

static int32_t combine_i32(uint16_t lo, uint16_t hi) {
  return static_cast<int32_t>(static_cast<uint32_t>(lo) |
                               (static_cast<uint32_t>(hi) << 16));
}

int main(int argc, char *argv[]) {
  const char *tty = SERVO_TTY;
  int baud = SERVO_BAUD;
  int port = MODBUS_PORT;
  bool debug = false;

  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "-h") == 0 ||
        std::strcmp(argv[i], "--help") == 0) {
      usage(argv[0]);
      return 0;
    } else if (std::strcmp(argv[i], "-b") == 0 && i + 1 < argc) {
      baud = std::stoi(argv[++i]);
    } else if (std::strcmp(argv[i], "-p") == 0 && i + 1 < argc) {
      port = std::stoi(argv[++i]);
    } else if (std::strcmp(argv[i], "-d") == 0 ||
               std::strcmp(argv[i], "--debug") == 0) {
      debug = true;
    } else {
      tty = argv[i];
    }
  }

  std::signal(SIGINT, handle_signal);
  std::signal(SIGTERM, handle_signal);

  std::cout << "Init servos on " << tty << " at " << baud << " baud\n";
  SoftrobotServos servos;
  if (!servos.init({1, 2, 3}, tty, baud)) {
    std::cerr << "Failed to init servos\n";
    return 1;
  }

  std::cout << "Calibrating offset and homing...\n";
  pos_arr_t initial_pos;
  initial_pos.fill(BACKBONE_LENGTH + 0.005);
  servos.set_current_position(initial_pos);

  pos_arr_t target_pos;
  target_pos.fill(BACKBONE_LENGTH);
  servos.set_goals(target_pos);

  char port_str[16];
  std::snprintf(port_str, sizeof(port_str), "%d", port);

  modbus_t *ctx = modbus_new_tcp_pi("::", port_str);
  if (!ctx) {
    ctx = modbus_new_tcp_pi(nullptr, port_str);
  }
  if (!ctx) {
    std::cerr << "Failed to create modbus context\n";
    return 1;
  }

  modbus_set_slave(ctx, 0xFF);

  modbus_mapping_t *mapping = modbus_mapping_new_start_address(0, 0, 0, 0, 0, 14, 0, 0);
  if (!mapping) {
    std::cerr << "Failed to create modbus mapping\n";
    modbus_free(ctx);
    return 1;
  }

  int listen_fd = modbus_tcp_pi_listen(ctx, 1);
  if (listen_fd < 0) {
    std::cerr << "Failed to listen on port " << port << "\n";
    modbus_mapping_free(mapping);
    modbus_free(ctx);
    return 1;
  }

  bool connected = false;

  struct timeval tv = {0, 10000};

  std::cout << "Roberto firmware ready on port " << port << "\n";

  while (running) {
    if (!connected) {
      struct pollfd pfd = {listen_fd, POLLIN, 0};
      int ret = poll(&pfd, 1, 100);
      if (ret < 0) {
        if (!running)
          break;
        continue;
      }
      if (ret == 0)
        continue;
      if (modbus_tcp_pi_accept(ctx, &listen_fd) < 0) {
        if (!running)
          break;
        continue;
      }
      connected = true;
      modbus_set_byte_timeout(ctx, tv.tv_sec, tv.tv_usec);
      std::cout << "Client connected\n";
    }

    modbus_set_byte_timeout(ctx, tv.tv_sec, tv.tv_usec);

    uint8_t req[MODBUS_TCP_MAX_ADU_LENGTH];
    int rc = modbus_receive(ctx, req);

    if (rc == -1 && errno == ETIMEDOUT) {
      // no-op, continue
    } else if (rc <= 0) {
      std::cout << "Client disconnected\n";
      modbus_close(ctx);
      connected = false;
    } else {
      uint8_t fc = req[7];
      uint16_t addr = (static_cast<uint16_t>(req[8]) << 8) | req[9];

      bool cmd_written = false;
      if (fc == 0x06 && addr >= 2 && addr <= 7) {
        cmd_written = true;
      } else if (fc == 0x10) {
        uint16_t count = (static_cast<uint16_t>(req[10]) << 8) | req[11];
        if (addr <= 7 && addr + count > 2)
          cmd_written = true;
      }

      modbus_reply(ctx, req, rc, mapping);

      if (cmd_written) {
        std::array<double, 3> goals;
        for (int i = 0; i < 3; ++i) {
          uint32_t um = combine_i32(mapping->tab_registers[2 + i * 2],
                                     mapping->tab_registers[2 + i * 2 + 1]);
          goals[i] = static_cast<double>(um) / 1e6;
        }
        if (debug) {
          std::cout << "CMD: " << goals[0] << ", " << goals[1] << ", "
                    << goals[2] << "\n";
        }
        double sum = 0;
        for (int i = 0; i < 3; ++i)
          sum += goals[i];
        if (std::abs(sum / 3.0 - BACKBONE_LENGTH) <= 0.01) {
          pos_arr_t g{goals[0], goals[1], goals[2]};
          servos.set_goals(g);
        }
      }
    }

    if (!servos.update()) {
      std::cerr << "Servo feedback error\n";
    }

    pos_arr_t last = servos.get_last_positions();
    if (debug) {
      std::cout << "POS: " << last[0] << ", " << last[1] << ", " << last[2]
                << "\n";
    }

    for (int i = 0; i < 3; ++i) {
      int32_t um = static_cast<int32_t>(last[i] * 1e6);
      mapping->tab_registers[8 + i * 2] = static_cast<uint16_t>(um & 0xFFFF);
      mapping->tab_registers[8 + i * 2 + 1] =
          static_cast<uint16_t>((static_cast<uint32_t>(um) >> 16) & 0xFFFF);
    }
  }

  std::cout << "Shutting down, homing motors...\n";

  servos.shutdown();

  if (listen_fd >= 0)
    ::close(listen_fd);
  if (mapping)
    modbus_mapping_free(mapping);
  if (ctx)
    modbus_free(ctx);

  return 0;
}
