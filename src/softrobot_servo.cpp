#include <algorithm>
#include <thread>
#include <vector>

#include "config.h"
#include "softrobot_servo.h"

static constexpr double PI = 3.14159265358979323846;

inline int steps_from_position(double position) {
  double rotation = position / (2 * PI * PULLY_RADIUS);
  return static_cast<int>(rotation * 4096);
}

inline double position_from_steps(int steps) {
  double rotation = static_cast<double>(steps) / 4096;
  return (2 * PI * PULLY_RADIUS * rotation);
}

SoftrobotServos::SoftrobotServos() : ids_{}, st_(), connected_{false} {
  for (int i = 0; i < NUM_SERVOS; ++i) {
    current_goals_[i] = 0;
    last_positions_[i] = 0;
  }
}

SoftrobotServos::~SoftrobotServos() {
  if (connected_) {
    st_.end();
  }
}

bool SoftrobotServos::init(std::array<int, NUM_SERVOS> ids, const char *device,
                           int baud) {
  ids_ = ids;

  if (!st_.begin(baud, device)) {
    return false;
  }
  st_.IOTimeOut = 100;

  for (int i = 0; i < NUM_SERVOS; ++i) {
    st_.unLockEeprom(ids_[i]);
    st_.writeByte(ids_[i], SMS_STS_MODE, SMS_STS_MODE_STEPPER);
    st_.writeWord(ids_[i], SMS_STS_MAX_ANGLE_LIMIT_L, 0);
    st_.LockEeprom(ids_[i]);
    st_.EnableTorque(ids_[i], 1);
  }

  connected_ = true;
  return true;
}

void SoftrobotServos::set_goals(pos_arr_t goals) {
  for (int i = 0; i < NUM_SERVOS; ++i) {
    this->set_goal(i, goals[i]);
  }
}

void SoftrobotServos::set_goal(int id, double goal) {
  int goal_steps = steps_from_position(goal);
  if (goal_steps == current_goals_[id])
    return;

  int steps = goal_steps - current_goals_[id];
  st_.WritePosEx(ids_[id], steps, SERVO_SPEED, SERVO_ACC);
  this->current_goals_[id] = goal_steps;
}

bool SoftrobotServos::update() {
  for (int i = 0; i < NUM_SERVOS; ++i) {
    if (st_.FeedBack(ids_[i]) == -1) {
      return false;
    }
    last_positions_[i] = current_goals_[i] - st_.ReadPos(-1);
  }
  return true;
}

pos_arr_t SoftrobotServos::get_current_goals() const {
  pos_arr_t result;
  for (int i = 0; i < NUM_SERVOS; ++i) {
    result[i] = position_from_steps(current_goals_[i]);
  }
  return result;
}

pos_arr_t SoftrobotServos::get_last_positions() const {
  pos_arr_t result;
  for (int i = 0; i < NUM_SERVOS; ++i) {
    result[i] = position_from_steps(last_positions_[i]);
  }
  return result;
}

void SoftrobotServos::set_current_position(pos_arr_t position) {
  for (int i = 0; i < NUM_SERVOS; ++i) {
    st_.CalibrationOfs(ids_[i]);
    current_goals_[i] = steps_from_position(position[i]);
  }
}

void SoftrobotServos::release() {
  for (int i = 0; i < NUM_SERVOS; ++i) {
    st_.EnableTorque(ids_[i], 0);
  }
}

void SoftrobotServos::shutdown() {
  // Home the motors starting with the shortest length, to not break the robot
  pos_arr_t current = get_last_positions();
  std::vector<int> order = {0, 1, 2};
  std::sort(order.begin(), order.end(),
            [&](int a, int b) { return current[a] < current[b]; });

  pos_arr_t target;
  target.fill(BACKBONE_LENGTH);
  for (int idx : order) {
    set_goal(idx, target[idx]);
    for (int i = 0; i < 100; ++i) {
      update();
      pos_arr_t pos = get_last_positions();
      if (std::abs(pos[idx] - BACKBONE_LENGTH) < 0.0005)
        break;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }

  release();
}

bool SoftrobotServos::is_connected() const { return connected_; }
