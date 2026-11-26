#pragma once

#include <scservo/SMS_STS.h>

#include <array>
#include <cstdint>

#include "config.h"

typedef std::array<double, NUM_SERVOS> pos_arr_t;

class SoftrobotServos {
public:
  SoftrobotServos();
  ~SoftrobotServos();

  bool init(std::array<int, NUM_SERVOS> ids, const char *device, int baud);

  void set_goal(int id, double position);
  void set_goals(pos_arr_t goals);
  bool update();

  void set_current_position(pos_arr_t position);

  pos_arr_t get_current_goals() const;
  pos_arr_t get_last_positions() const;

  bool is_connected() const;
  void release();
  void shutdown();

private:
  std::array<int, NUM_SERVOS> ids_;
  SMS_STS st_;
  int current_goals_[NUM_SERVOS];
  int last_positions_[NUM_SERVOS];
  bool connected_;
};
