// The HA modes and Off, on the Normal and HM formats: the frames a climate call
// queues, and what the unit's statuses show. Included by
// test_estia_telemetry.cpp after test_bus_sim.h.
#pragma once

namespace mode_test {

static void setup(TestEstia &unit, FrameFormat format) {
  unit.set_frame_format(format);
  unit.set_master_address(0x00);
  unit.set_remote_address(0x40);
  unit.set_autonomous(false);
  unit.announce_ack_received_ = true;
  unit.read_only_ = false;
}

// The unit on in heat, fan low, 22 °C.
static void heating(TestEstia &unit, uint8_t power = 1) {
  unit.tcc_state = TccState{};
  unit.tcc_state.power = power;
  unit.tcc_state.mode = MODE_HEAT;
  unit.tcc_state.fan = FAN_PEED_LOW;
  unit.tcc_state.target_temp = 22.0f;
}

static std::vector<std::vector<uint8_t>> queued(TestEstia &unit) {
  std::vector<std::vector<uint8_t>> out;
  for (auto q = unit.write_queue_; !q.empty(); q.pop())
    out.emplace_back(q.front().raw, q.front().raw + q.front().size());
  unit.write_queue_ = {};
  return out;
}

using Frames = std::vector<std::vector<uint8_t>>;

// Frames from the master, as each bus carries them.
static void from_master(TestEstia &unit, FrameFormat format, uint8_t to, uint8_t opcode,
                        const std::vector<uint8_t> &data) {
  const auto f = hm_wire_frame(format == FrameFormat::HM ? bus_sim::hm_from_unit(0x00, to, opcode, data)
                                                         : bus_sim::classic(0x00, to, opcode, data));
  assert(f.is_hm_wrapped() == (format == FrameFormat::HM));
  assert(unit.receive_data_frame(&f));
}

// 0x1C or 0x58: mode in bits 7-5, power in bit 0; fan in bits 7-5, vent in bit 2.
static void status(TestEstia &unit, FrameFormat format, uint8_t opcode, uint8_t mode, bool power, bool vent = false) {
  from_master(unit, format, 0xFE, opcode,
              {0x80, 0x81, uint8_t(mode << 5 | power), uint8_t(FAN_PEED_LOW << 5 | vent << 2), 0x00, 0x00,
               (22 + 35) * 2, 0x00});
}

// The master's parameter report, the only frame with the cooling (bit 3) and
// heating (bit 0) flags.
static void report(TestEstia &unit, FrameFormat format, uint8_t mode, bool cooling, bool heating) {
  from_master(unit, format, 0x52, OPCODE_PARAMETER,
              {0x80, 0x86, uint8_t(mode << 5 | cooling << 3 | uint8_t(heating)), 0x01});
}

static void command_checks(FrameFormat format) {
  struct Case {
    climate::ClimateMode mode;
    std::vector<uint8_t> frame;
  };
  const Case cases[] = {
      {climate::CLIMATE_MODE_DRY, {0x40, 0x00, 0x11, 0x03, 0x08, 0x42, 0x04, 0x1C}},
      {climate::CLIMATE_MODE_HEAT_COOL, {0x40, 0x00, 0x11, 0x03, 0x08, 0x42, 0x05, 0x1D}},
      {climate::CLIMATE_MODE_FAN_ONLY, {0x40, 0x00, 0x11, 0x03, 0x08, 0x42, 0x03, 0x1B}},
  };
  const std::vector<uint8_t> power_on{0x40, 0x00, 0x11, 0x03, 0x08, 0x41, 0x03, 0x18};
  const std::vector<uint8_t> power_off{0x40, 0x00, 0x11, 0x03, 0x08, 0x41, 0x02, 0x19};
  for (const auto &c : cases) {
    TestEstia unit;
    setup(unit, format);
    heating(unit);
    unit.make_call().set_mode(c.mode).perform();
    assert(queued(unit) == Frames{c.frame});
    // From off, the unit is turned on first.
    heating(unit, 0);
    unit.make_call().set_mode(c.mode).perform();
    assert((queued(unit) == Frames{power_on, c.frame}));
  }
  // Off is the power frame alone, whatever else the call changes.
  TestEstia unit;
  setup(unit, format);
  heating(unit);
  unit.make_call()
      .set_mode(climate::CLIMATE_MODE_OFF)
      .set_fan_mode(climate::CLIMATE_FAN_HIGH)
      .set_target_temperature(26.0f)
      .perform();
  assert(queued(unit) == Frames{power_off});
}

static void status_checks(FrameFormat format) {
  for (const uint8_t opcode : {OPCODE_STATUS, OPCODE_EXTENDED_STATUS}) {
    TestEstia unit;
    setup(unit, format);
    status(unit, format, opcode, MODE_DRY, true);
    assert(unit.mode == climate::CLIMATE_MODE_DRY && unit.action == climate::CLIMATE_ACTION_DRYING);
    status(unit, format, opcode, MODE_FAN_ONLY, true);
    assert(unit.mode == climate::CLIMATE_MODE_FAN_ONLY && unit.action == climate::CLIMATE_ACTION_FAN);
    status(unit, format, opcode, MODE_DRY, false);
    assert(unit.mode == climate::CLIMATE_MODE_OFF && unit.action == climate::CLIMATE_ACTION_OFF);
    // Auto is commanded as 5; a status may say 6.
    for (const uint8_t reported : {MODE_AUTO, uint8_t(6)}) {
      TestEstia automatic;
      setup(automatic, format);
      status(automatic, format, opcode, reported, true);
      assert(automatic.mode == climate::CLIMATE_MODE_HEAT_COOL && automatic.action == climate::CLIMATE_ACTION_IDLE);
      report(automatic, format, MODE_AUTO, true, false);
      assert(automatic.mode == climate::CLIMATE_MODE_HEAT_COOL && automatic.action == climate::CLIMATE_ACTION_COOLING);
      // A status carries no flags: the action stays.
      status(automatic, format, opcode, reported, true);
      assert(automatic.action == climate::CLIMATE_ACTION_COOLING);
      report(automatic, format, MODE_AUTO, false, true);
      assert(automatic.action == climate::CLIMATE_ACTION_HEATING);
      report(automatic, format, MODE_AUTO, false, false);
      assert(automatic.mode == climate::CLIMATE_MODE_HEAT_COOL && automatic.action == climate::CLIMATE_ACTION_IDLE);
    }
  }
}

}  // namespace mode_test

static void mode_checks() {
  for (const auto format : {FrameFormat::NORMAL, FrameFormat::HM}) {
    mode_test::command_checks(format);
    mode_test::status_checks(format);
  }
  std::cout << "Mode and off checks passed\n";
}
