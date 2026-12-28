// The timers setup() creates: the real setup() runs and ESPHome's scheduler
// fires them in simulated time, so a timer that setup() no longer creates shows
// as something missing on the bus. Included by test_estia_telemetry.cpp after
// test_bus_sim.h.
#pragma once

namespace bus_sim {

// The scheduler is App's, and its timers hold the board: a new one for each
// board, and again once the board is gone. Declare before the Board.
struct SchedulerScope {
  SchedulerScope() { new (&App) Application(); }
  ~SchedulerScope() { new (&App) Application(); }
};

// When each frame the board sent that `is` accepts began, since the start.
static std::vector<uint32_t> sent_at(const Board &board,
                                     const std::function<bool(const std::vector<uint8_t> &)> &is) {
  std::vector<uint32_t> out;
  for (const auto &s : board.sent)
    if (is(s.wire)) out.push_back(s.start - board.start_ms);
  return out;
}

// No announce is answered: it is repeated every 2 s until twice the listen window.
static void scheduled_registration_checks() {
  SchedulerScope scope;
  Board board(0x00, 0x40, FrameFormat::NORMAL);
  board.start_scheduled();
  board.announce_ack_received_ = false;
  board.boot_millis_ = g_sim_ms;
  board.run(100000);
  const auto announces = sent_at(board, [](const std::vector<uint8_t> &w) {
    return w.size() == 7 && w[0] == 0x40 && w[1] == 0xF0 && w[2] == 0x15 && w[5] == 0x0D;
  });
  assert(announces.size() >= 18 && announces.size() <= 21);
  assert(announces.front() >= 40000 && announces.front() < 43000);
  assert(announces.back() > 77000 && announces.back() < 82000);
}

// The header remote's 0x55 temperature report, every ping interval.
static void scheduled_temperature_report_checks() {
  SchedulerScope scope;
  Board board(0x00, 0x40);
  board.ping_interval_ms_ = 20000;
  board.start_scheduled();
  board.run(100000);
  // 18 °C, the target: no TA has been read and there is no sensor.
  const auto reports = sent_at(board, [](const std::vector<uint8_t> &w) {
    return w.size() > 8 && w[2] == 0x55 && w[7] == (18 + 35) * 2;
  });
  // The first after a random delay of up to 5 s.
  assert(reports.size() == 5 && reports.front() < 7000);
  for (size_t i = 1; i < reports.size(); ++i)
    assert(reports[i] - reports[i - 1] > 18000 && reports[i] - reports[i - 1] < 22000);
}

// A question nothing answers is given up, which lets the next one go.
static void scheduled_query_timeout_checks() {
  SchedulerScope scope;
  Board board;
  board.behaviour = [](const Question &q, unsigned) {
    Answer a{};
    if (q.number == 0x68) a.kind = Answer::NONE;
    return a;
  };
  board.start_scheduled();
  board.at(8000, [&]() {
    board.enqueue_sensor_query_(0x68);
    board.enqueue_sensor_query_(0x69);
  });
  board.run(20000);
  uint32_t first = 0, second = 0;
  for (const auto &a : board.asked()) {
    if (a.q.number == 0x68) first = a.at;
    if (a.q.number == 0x69) second = a.at;
  }
  assert(first >= 8000 && second > first + 2500 && second < first + 5000);
  assert(board.sensor_query_timeouts_ == 1 && !board.sensor_query_outstanding_);
}

// A field-setting session ends, settles and releases the guard.
static void scheduled_setting_mode_checks() {
  SchedulerScope scope;
  Board board;
  binary_sensor::BinarySensor session;
  board.set_setting_mode_guard(true);
  board.set_setting_mode_binary_sensor(&session);
  board.start_scheduled();
  board.at(1000, [&]() { board.transmit(hex_bytes(setting_frames::EXIT_10_62)); });
  board.at(3000, [&]() { board.transmit(hex_bytes(setting_frames::AH_STATUS_OFF)); });
  board.run(6000);
  assert(session.state && board.setting_guard_ == TestEstia::SettingGuard::SETTLING);
  const auto commands = [&]() {
    return sent_at(board, [](const std::vector<uint8_t> &w) { return w.size() > 2 && w[2] == 0x11; }).size();
  };
  board.make_call().set_mode(climate::CLIMATE_MODE_HEAT).perform();
  board.run(5000);
  assert(commands() == 0);
  board.run(board.setting_mode_settle_ms_);
  assert(!session.state && board.setting_guard_ == TestEstia::SettingGuard::IDLE);
  board.make_call().set_mode(climate::CLIMATE_MODE_HEAT).perform();
  board.run(3000);
  assert(commands() > 0);
}

// Night operation is sent again every resend_interval.
static void scheduled_night_resend_checks() {
  SchedulerScope scope;
  Board board;
  ToshibaAbFunctionSwitch night{&board, 0};
  board.set_function_switch(0, &night);
  board.set_night_operation_resend_interval(60000);
  board.start_scheduled();
  board.at(10000, [&]() { night.control(true); });
  board.run(160000);
  const auto on = sent_at(board, [](const std::vector<uint8_t> &w) {
    return w.size() > 7 && w[2] == 0x11 && w[5] == 0x54 && w[6] == 0x04 && w[7] == 0x20;
  });
  assert(on.size() == 3);
  for (size_t i = 1; i < on.size(); ++i)
    assert(on[i] - on[i - 1] >= 60000 && on[i] - on[i - 1] < 63000);
}

// A setpoint another remote left below the limit is corrected after 10 s unchanged.
static void scheduled_setpoint_limit_checks() {
  SchedulerScope scope;
  Board board;
  const float minimum = (64.0f - 32.0f) / 1.8f;
  board.set_setpoint_limits(minimum, NAN, NAN, NAN);
  board.set_enforce_setpoint_limits_on_status(true);
  board.start_scheduled();
  board.tcc_state = TccState{};
  board.tcc_state.power = 1;
  board.tcc_state.mode = MODE_COOL;
  board.tcc_state.target_temp = 10.0f;
  board.run(30000);
  const auto corrections = sent_at(board, [&](const std::vector<uint8_t> &w) {
    return w.size() > 8 && w[2] == 0x11 && w[5] == 0x4C && w[8] == temp_celcius_to_payload(minimum);
  });
  assert(corrections.size() == 1 && corrections[0] >= 10000 && corrections[0] < 14000);
}

static void scheduler_checks() {
  scheduled_registration_checks();
  scheduled_temperature_report_checks();
  scheduled_query_timeout_checks();
  scheduled_setting_mode_checks();
  scheduled_night_resend_checks();
  scheduled_setpoint_limit_checks();
  std::cout << "Scheduled timer checks passed\n";
}

}  // namespace bus_sim
