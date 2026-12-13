// Included after the existing recording UART, packet/checksum and master fixtures.
static void first_gen_fc_limit_checks() {
  RecordingUart uart;
  TestEstia unit;
  text_sensor::TextSensor diagnostics;
  ToshibaAbEstiaZoneClimate zone(&unit, 1);
  zone.mode = climate::CLIMATE_MODE_HEAT;
  zone.set_visual_min_temperature_override(7);
  zone.set_visual_max_temperature_override(65);
  unit.set_uart_parent(&uart);
  unit.set_frame_format(FrameFormat::ESTIA);
  unit.set_master_address(0x70);unit.set_remote_address(0x61);
  unit.set_autonomous(false);unit.set_zone1_climate(&zone);
  unit.set_zone1_fc_limits(true);unit.set_zone1_fc_limits_status(&diagnostics);
  unit.estia_first_gen_fault_refresh_pending_ = false;
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  auto keepalive = master_keepalive(FrameFormat::ESTIA);
  assert(unit.receive_data_frame(&keepalive));
  auto quiet = [&]() {
    unit.last_received_frame_millis_ = millis()-1000;
    unit.last_sent_frame_millis_ = millis()-1000;
    unit.last_tu2c_received_frame_millis_ = millis()-1000;
    unit.last_tu2c_sent_frame_millis_ = millis()-1000;
    unit.last_master_keepalive_ms_.reset();
    unit.zone1_fc_poll_attempted_=true;unit.zone1_fc_last_poll_ms_=millis();
  };
  auto response = [&](uint8_t code,uint8_t value,uint8_t source=0x70,uint8_t dest=0x61) {
    DataFrame frame{};frame.set_tu2c(true);
    const uint8_t bytes[]={0x0C,source,dest,0xE0,0x80,0x1A,code,value,0};
    std::copy(std::begin(bytes),std::end(bytes),frame.raw);
    frame.raw[8]=dn_checksum(frame.raw,8);return frame;
  };
  auto read = [&](uint8_t code,uint8_t value) {
    unit.send_manual_fc_query(code);assert(unit.estia_service_query_.active);
    quiet();unit.loop();assert(unit.estia_service_query_.transmitted);
    auto packet=response(code,value);assert(unit.receive_data_frame(&packet));
    assert(!unit.estia_service_query_.active);
  };
  // Combined rejected target must produce neither power nor mode side effects.
  auto call=zone.make_call();call.set_mode(climate::CLIMATE_MODE_HEAT).set_target_temperature(34);
  unit.control_estia_zone1(call);
  assert(unit.write_queue_.empty() && !unit.estia_first_gen_pending_zone1_mode_);
  assert(diagnostics.state.find("rejected=missing")!=std::string::npos);
  // Wrong, unsolicited, corrupt and pre-TX replies must not populate the owner.
  auto fc=response(0x1A,55);assert(unit.receive_data_frame(&fc));
  assert(!unit.zone1_fc_limits_.values[0].known);
  unit.send_manual_fc_query(0x1A);assert(unit.receive_data_frame(&fc));
  assert(!unit.zone1_fc_limits_.values[0].known);
  quiet();unit.loop();
  auto wrong=response(0x1A,55,0x71);assert(unit.receive_data_frame(&wrong));
  assert(!unit.zone1_fc_limits_.values[0].known);
  wrong=response(0x1B,20);assert(unit.receive_data_frame(&wrong));
  assert(!unit.zone1_fc_limits_.values[1].known);
  wrong=fc;wrong.raw[8]^=1;assert(!unit.receive_data_frame(&wrong));
  assert(!unit.zone1_fc_limits_.values[0].known);
  assert(unit.receive_data_frame(&fc));
  assert(unit.zone1_fc_limits_.values[0].known);
  unit.send_estia_first_gen_zone1_setpoint(34);assert(unit.write_queue_.empty());
  read(0x1B,20);
  assert(unit.zone1_fc_limits_.contains(false,34,millis()));
  for(float target:{20.0f,34.5f,55.0f}) {
    unit.send_estia_first_gen_zone1_setpoint(target);
    assert(unit.write_queue_.size()==1);unit.write_queue_.pop();
  }
  for(float target:{19.5f,55.5f,NAN,INFINITY})unit.send_estia_first_gen_zone1_setpoint(target);
  assert(unit.write_queue_.empty());
  // Cooling uses its own pair and the unchanged main cooling packet layout.
  unit.send_estia_first_gen_zone1_setpoint(15,climate::CLIMATE_MODE_COOL);
  assert(unit.write_queue_.empty());read(0x18,25);read(0x19,7);
  unit.send_estia_first_gen_zone1_setpoint(15,climate::CLIMATE_MODE_COOL);
  assert(unit.write_queue_.size()==1 && unit.write_queue_.front().raw[6]==1);
  unit.write_queue_.pop();
  // Validate again after queuing: changed device limits revoke the target.
  unit.send_estia_first_gen_zone1_setpoint(50);assert(!unit.write_queue_.empty());
  auto queued=unit.write_queue_.front();
  unit.zone1_fc_limits_.update(0x1A,40,millis());
  size_t before=uart.writes.size();quiet();unit.loop();
  assert(uart.writes.size()==before && unit.write_queue_.empty() && !unit.last_unconfirmed_command_);
  unit.last_unconfirmed_command_=queued;unit.last_unconfirmed_command_attempts_=1;
  unit.last_unconfirmed_command_sent_ms_=millis();quiet();unit.loop();
  assert(!unit.last_unconfirmed_command_ && uart.writes.size()==before);
  unit.zone1_fc_limits_.update(0x1A,55,millis());
  std::vector<uint8_t> raw{0xF0,0xF0};
  raw.insert(raw.end(),queued.raw,queued.raw+queued.size());raw.push_back(0xA0);
  assert(unit.enqueue_raw_frame_(raw));
  unit.zone1_fc_limits_.update(0x1A,40,millis());quiet();unit.loop();
  assert(unit.raw_write_queue_.empty() && uart.writes.size()==before);
  // OFF remains dispatchable even when an accompanying target is rejected.
  auto off_call=zone.make_call();off_call.set_mode(climate::CLIMATE_MODE_OFF).set_target_temperature(50);
  unit.control_estia_zone1(off_call);
  assert(unit.write_queue_.size()==1 && unit.write_queue_.front().raw[5]==0x21 &&
         unit.write_queue_.front().raw[6]==0x02);unit.write_queue_.pop();
  // Stale limits, read-only and bus-session changes do not use restored defaults.
  unit.zone1_fc_limits_.values[0].updated_ms=millis()-EstiaFcLimits::MAX_AGE_MS-1;
  unit.send_estia_first_gen_zone1_setpoint(34);assert(unit.write_queue_.empty());
  unit.set_read_only(true);assert(!unit.zone1_fc_limits_.values[0].known);
  unit.set_read_only(false);assert(!unit.zone1_fc_limits_.contains(false,34,millis()));
  read(0x1A,55);read(0x1B,20);
  unit.set_remote_address(0x62);assert(!unit.zone1_fc_limits_.values[0].known);
  unit.set_remote_address(0x61);unit.set_master_address(0x70);
  assert(unit.receive_data_frame(&keepalive));
  // Automatic reads share PR319's owner and respect disabled climate modes.
  zone.set_supports_cool(false);unit.zone1_fc_poll_attempted_=false;
  unit.update_zone1_fc_limits_();
  assert(unit.estia_service_query_.active && unit.estia_service_query_.code==0x1A &&
         !unit.estia_service_query_.manual);
  quiet();unit.loop();assert(unit.estia_service_query_.transmitted);
  assert(unit.receive_data_frame(&fc));
  // Fresh object: an unsolicited FC frame cannot resurrect learned limits.
  TestEstia restarted;restarted.set_frame_format(FrameFormat::ESTIA);
  restarted.set_master_address(0x70);restarted.set_remote_address(0x61);restarted.set_zone1_fc_limits(true);
  assert(restarted.receive_data_frame(&fc));assert(!restarted.zone1_fc_limits_.values[0].known);
}
