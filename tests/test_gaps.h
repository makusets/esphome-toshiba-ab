// The vent bit, the wait after the board's own frame and the wall-mounted
// louvre select. Included by test_estia_telemetry.cpp after test_modes.h.
#pragma once

static void vent_status_checks() {
  for (const auto format : {FrameFormat::NORMAL, FrameFormat::HM}) {
    TestEstia unit;
    mode_test::setup(unit, format);
    ToshibaAbVentSwitch vent(&unit);
    unit.set_vent_switch(&vent);
    for (const bool on : {true, false, true}) {
      mode_test::status(unit, format, OPCODE_EXTENDED_STATUS, MODE_COOL, true, on);
      assert(unit.tcc_state.vent == on && vent.state == on);
      // The bit beside the fan speed takes nothing from it.
      assert(unit.tcc_state.fan == FAN_PEED_LOW && unit.mode == climate::CLIMATE_MODE_COOL);
    }
  }
}

// With no echo, only the wait after the board's own frame spaces two sends.
static void own_send_spacing_checks() {
  bus_sim::Board board;
  board.pings = false;
  board.echo = false;
  board.run(1000);
  board.send_ping();
  board.send_remote_temp(21.0f);  // a second, different frame: a duplicate would be dropped
  board.run(2000);
  assert(board.sent.size() == 2);
  const uint32_t waited = board.sent[1].start - board.sent[0].end;
  assert(waited >= FRAME_SEND_MILLIS_FROM_LAST_SEND && waited < FRAME_SEND_MILLIS_FROM_LAST_SEND + 40);
}

// A position as the unit reports it: bits 4..2 beside the mode.
static void louvre_status(TestEstia &unit, uint8_t opcode, uint8_t mode, uint8_t position) {
  mode_test::from_master(unit, FrameFormat::NORMAL, 0xFE, opcode,
                         {0x80, 0x81, uint8_t(mode << 5 | position << 2 | 1), uint8_t(FAN_PEED_LOW << 5), 0x00, 0x00,
                          (22 + 35) * 2, 0x00});
}

struct LouvreUnit : TestEstia {
  ToshibaAbWallMountedLouvreSelect louvre{this};
  LouvreUnit() {
    mode_test::setup(*this, FrameFormat::NORMAL);
    louvre.traits.set_options({"Swing", "Top", "Middle", "Bottom", "Lowest"});
    set_wall_mounted_louvre_select(&louvre);
  }
};

static void louvre_checks() {
  using mode_test::Frames;
  using mode_test::queued;
  {
    // Status decoding, from both status frames.
    LouvreUnit unit;
    for (const uint8_t opcode : {OPCODE_STATUS, OPCODE_EXTENDED_STATUS}) {
      for (uint8_t position = 1; position <= 5; ++position) {
        louvre_status(unit, opcode, MODE_HEAT, position);
        assert(unit.louvre.active_index() == size_t(position - 1));
      }
      // A position the select has no name for leaves it alone.
      for (const uint8_t position : {0, 6, 7}) {
        louvre_status(unit, opcode, MODE_HEAT, position);
        assert(unit.louvre.active_index() == size_t(4));
      }
    }
  }
  {
    // The command carries the reported mode and target (issue #221's layout),
    // and the select waits for the unit's status.
    LouvreUnit unit;
    louvre_status(unit, OPCODE_STATUS, MODE_HEAT, 1);
    unit.louvre.make_call().set_option("Middle").perform();
    assert((queued(unit) == Frames{{0x40, 0xF0, 0x11, 0x05, 0x00, 0x4C, 0x21, 0x1B, 0x72, 0xA0}}));
    assert(unit.louvre.active_index() == size_t(0));
    louvre_status(unit, OPCODE_STATUS, MODE_COOL, 1);
    assert(unit.control_wall_mounted_louvre(5));
    assert((queued(unit) == Frames{{0x40, 0xF0, 0x11, 0x05, 0x00, 0x4C, 0x22, 0x2B, 0x72, 0x93}}));
    for (const uint8_t position : {0, 6})
      assert(!unit.control_wall_mounted_louvre(position) && unit.write_queue_.empty());
    // Auto reported as 5 is accepted; as 6 it isn't, see below.
    louvre_status(unit, OPCODE_STATUS, MODE_AUTO, 1);
    assert(unit.control_wall_mounted_louvre(1));
    assert(queued(unit).size() == 1);
  }
  {
    // No status yet.
    LouvreUnit unit;
    unit.tcc_state.target_temp = 22.0f;
    assert(!unit.control_wall_mounted_louvre(3) && unit.write_queue_.empty());
  }
  {
    // An HM bus: refused even with a mode and target known, and its statuses
    // don't move the select.
    LouvreUnit unit;
    louvre_status(unit, OPCODE_STATUS, MODE_HEAT, 2);
    unit.set_frame_format(FrameFormat::HM);
    assert(!unit.control_wall_mounted_louvre(3) && unit.write_queue_.empty());
    mode_test::from_master(unit, FrameFormat::HM, 0xFE, OPCODE_STATUS,  // position 4
                           {0x80, 0x81, uint8_t(MODE_HEAT << 5 | 4 << 2 | 1), 0x00, 0x00, 0x00, (22 + 35) * 2, 0x00});
    assert(unit.louvre.active_index() == size_t(1));
  }
}

// KNOWN FAILURE louvre-auto-6 (tests/README.md): some units report Auto as mode
// 6. The climate entity reads that as Auto, the louvre keeps the 6 and refuses
// every position. This asserts the bug as it is, so that a fix fails here until
// this is turned into the ordinary check.
static void louvre_auto_6_known_failure() {
  LouvreUnit unit;
  louvre_status(unit, OPCODE_STATUS, 6, 1);
  assert(unit.mode == climate::CLIMATE_MODE_HEAT_COOL);
  if (unit.control_wall_mounted_louvre(3)) {
    std::cerr << "KNOWN FAILURE louvre-auto-6 no longer fails: check the frame's mode here instead, "
                 "and drop the note in tests/README.md" << std::endl;
    std::abort();
  }
  assert(unit.write_queue_.empty());
  std::cout << "KNOWN FAILURE louvre-auto-6: louvre refused in Auto reported as mode 6 (tests/README.md)" << std::endl;
}

static void gap_checks() {
  vent_status_checks();
  own_send_spacing_checks();
  louvre_checks();
  louvre_auto_6_known_failure();
  std::cout << "Vent, send spacing and louvre checks passed\n";
}
