// Build with ESPHome's generated host headers; see tests/README.md.
#include "components/toshiba_ab/toshiba_ab.h"
#include <cassert>
#include <iostream>
#include <vector>

namespace esphome {
uint32_t millis() { return 0; }
}  // namespace esphome

using esphome::toshiba_ab::crc16_mcrf4xx;
using esphome::toshiba_ab::DataFrameReader;
using esphome::toshiba_ab::FrameFormat;
using Bytes = std::vector<uint8_t>;

// Complete HM wire frames captured on a u-series VRF (TU2C-Link backbone),
// each ending in its CRC-16/MCRF4XX trailer (high byte first).
static const Bytes AH_PING{0xA0, 0x00, 0x10, 0x07, 0x00, 0x08, 0x00, 0x00, 0xFE, 0x00, 0x8A, 0x75, 0x05};
static const Bytes BR_PING{0xA0, 0x00, 0x10, 0x07, 0x00, 0x08, 0x03, 0x00, 0xFE, 0x00, 0x8A, 0x68, 0xC9};
static const Bytes AH_REMOTE_55{0xA0, 0x00, 0x55, 0x0B, 0x00, 0x00, 0x40, 0x08, 0x00,
                                0x00, 0x81, 0x01, 0x71, 0x00, 0x00, 0x9A, 0x35};
static const Bytes AH_58{0xA0, 0x00, 0x58, 0x21, 0x00, 0x08, 0x00, 0x00, 0xFE, 0x00, 0x81, 0x35, 0x44,
                         0x00, 0x00, 0x6A, 0x72, 0xE9, 0x00, 0x55, 0x55, 0x40, 0x00, 0x00, 0x00, 0x76,
                         0x6E, 0x55, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x53, 0xB1};
static const Bytes AH_E8_REPLY{0xA0, 0x00, 0x18, 0x0C, 0x00, 0x08, 0x00, 0x00, 0x40,
                               0x00, 0xE8, 0x00, 0x01, 0x00, 0x03, 0xCF, 0x4F, 0x12};
static const Bytes BR_DN_REPLY{0xA0, 0x00, 0x18, 0x0E, 0x00, 0x08, 0x03, 0x00, 0x40, 0x00,
                               0x14, 0x00, 0x10, 0x08, 0x26, 0x00, 0x00, 0x00, 0xCE, 0x73};
static const Bytes AH_DN_REQUEST{0xA0, 0x00, 0x15, 0x0B, 0x00, 0x00, 0x41, 0x08, 0x00,
                                 0x00, 0x14, 0xF2, 0x00, 0x02, 0x00, 0x17, 0x8A};
static const Bytes AH_1A{0xA0, 0x00, 0x1A, 0x0D, 0x00, 0x08, 0x00, 0x00, 0x41, 0x00,
                         0xEF, 0x00, 0x80, 0x00, 0x2C, 0x00, 0x3F, 0x1F, 0x7C};
static const Bytes AH_98{0xA0, 0x00, 0x98, 0x1F, 0x00, 0x08, 0x00, 0x08, 0x00, 0xE4, 0xE5, 0xC8, 0xF9,
                         0x00, 0x10, 0x00, 0x35, 0x33, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                         0x00, 0x00, 0x00, 0x09, 0x00, 0x55, 0x00, 0x00, 0x00, 0x7F, 0xA0};
static const std::vector<const Bytes *> VECTORS{&AH_PING,     &BR_PING,       &AH_REMOTE_55, &AH_58, &AH_E8_REPLY,
                                                &BR_DN_REPLY, &AH_DN_REQUEST, &AH_1A,        &AH_98};

struct Received {
  Bytes canonical;
  bool crc_valid;
  bool hm_crc16_checked;
};

static DataFrameReader hm_reader() {
  DataFrameReader reader;
  reader.set_frame_format(FrameFormat::HM);
  return reader;
}

// Feed bytes as ToshibaAbClimate::loop() does, resetting after each frame.
static std::vector<Received> feed(DataFrameReader &reader, const Bytes &bytes) {
  std::vector<Received> received;
  for (uint8_t byte : bytes) {
    if (reader.put(byte)) {
      received.push_back({reader.frame.get_data(), reader.crc_valid, reader.frame.hm_crc16_checked()});
      reader.reset(false);
    }
  }
  return received;
}

// Idle period long enough for loop() to discard a partial frame. Returns
// whether anything was buffered.
static bool idle(DataFrameReader &reader) {
  const bool incomplete = !reader.complete && reader.data_index_ > 0;
  reader.reset(incomplete);
  return incomplete;
}

static Bytes concat(std::initializer_list<const Bytes *> frames) {
  Bytes out;
  for (const Bytes *frame : frames)
    out.insert(out.end(), frame->begin(), frame->end());
  return out;
}

static void check_canonical(const Received &rx, const Bytes &expected_without_crc) {
  assert(rx.canonical.size() == expected_without_crc.size() + 1);
  assert(Bytes(rx.canonical.begin(), rx.canonical.end() - 1) == expected_without_crc);
  // The canonical CRC slot holds the classic XOR checksum of the canonical bytes.
  uint8_t xor_sum = 0;
  for (uint8_t b : expected_without_crc)
    xor_sum ^= b;
  assert(rx.canonical.back() == xor_sum);
}

int main() {
  // The vectors themselves carry a CRC-16/MCRF4XX over everything before the trailer.
  for (const Bytes *v : VECTORS) {
    const size_t n = v->size();
    assert(n == 4u + (*v)[3] + 2u);
    assert(crc16_mcrf4xx(v->data(), n - 2) == (((*v)[n - 2] << 8) | (*v)[n - 1]));
  }

  // 1. Each frame alone completes once, on its last byte, with a valid CRC and
  //    nothing left buffered.
  for (const Bytes *v : VECTORS) {
    DataFrameReader reader = hm_reader();
    for (size_t i = 0; i < v->size(); ++i) {
      const bool complete = reader.put((*v)[i]);
      assert(complete == (i + 1 == v->size()));
    }
    assert(reader.crc_valid);
    assert(reader.frame.hm_crc16_checked() && reader.frame.validate_hm_crc16());
    assert(reader.frame.validate_crc());  // Canonical frame is self-consistent.
    assert(reader.data_index_ == 0);
    reader.reset(false);
    assert(!idle(reader));
    assert(reader.consume_reset_count() == 0);
  }

  // 2. Regression: 0x55, 0x58 and a ping back to back. Previously the 0x55's
  //    CRC low byte was prepended to the 0x58, which was then lost.
  {
    DataFrameReader reader = hm_reader();
    const auto rx = feed(reader, concat({&AH_REMOTE_55, &AH_58, &AH_PING}));
    assert(rx.size() == 3);
    assert(rx[0].crc_valid && rx[1].crc_valid && rx[2].crc_valid);
    assert(rx[0].canonical[2] == 0x55 && rx[1].canonical[2] == 0x58 && rx[2].canonical[2] == 0x10);
    assert(!idle(reader));
    assert(reader.consume_reset_count() == 0);
  }
  {
    DataFrameReader reader = hm_reader();
    std::vector<Received> rx;
    for (const Bytes *v : {&AH_REMOTE_55, &AH_58, &AH_PING}) {
      for (auto &r : feed(reader, *v))
        rx.push_back(r);
      assert(!idle(reader));
    }
    assert(rx.size() == 3);
    assert(rx[0].crc_valid && rx[1].crc_valid && rx[2].crc_valid);
    assert(rx[1].canonical[2] == 0x58);
    assert(reader.consume_reset_count() == 0);
  }

  // 3. Back-to-back pings: no phantom frames, no out-of-range-source drops and
  //    no leftover bytes. Also without the loop's reset between frames.
  for (bool reset_between : {true, false}) {
    DataFrameReader reader = hm_reader();
    const Bytes stream = concat({&AH_PING, &AH_PING, &AH_PING, &BR_PING, &BR_PING, &BR_PING});
    unsigned count = 0;
    for (uint8_t byte : stream) {
      if (reader.put(byte)) {
        assert(reader.crc_valid);
        assert(reader.frame.raw[0] == (count < 3 ? 0x00 : 0x03));
        ++count;
        if (reset_between)
          reader.reset(false);
      }
    }
    assert(count == 6);
    assert(reader.data_index_ == 0);
    assert(reader.consume_reset_count() == 0);
  }

  // 4. A flipped bit completes the frame as CRC-invalid; the next frame parses.
  {
    DataFrameReader reader = hm_reader();
    Bytes corrupted = AH_58;
    corrupted[corrupted.size() / 2] ^= 0x01;
    for (size_t i = 0; i < corrupted.size(); ++i)
      assert(reader.put(corrupted[i]) == (i + 1 == corrupted.size()));
    assert(!reader.crc_valid);
    assert(reader.frame.hm_crc16_checked() && !reader.frame.validate_hm_crc16());
    assert(reader.frame.hm_crc16_received() == 0x53B1);
    reader.reset(false);
    const auto rx = feed(reader, AH_PING);
    assert(rx.size() == 1 && rx[0].crc_valid);
    assert(reader.consume_reset_count() == 0);
  }

  // 5. A truncated frame is discarded at idle; the next frame parses.
  {
    DataFrameReader reader = hm_reader();
    const Bytes truncated(AH_58.begin(), AH_58.end() - 1);
    assert(feed(reader, truncated).empty());
    assert(idle(reader));
    assert(reader.consume_reset_count() == 1);
    const auto rx = feed(reader, AH_PING);
    assert(rx.size() == 1 && rx[0].crc_valid);
    assert(!idle(reader));
  }

  // 6. Canonical layout: src dst opcode len opcode2 00 payload... xor.
  {
    DataFrameReader reader = hm_reader();
    auto rx = feed(reader, AH_PING);
    assert(rx.size() == 1);
    check_canonical(rx[0], {0x00, 0xFE, 0x10, 0x02, 0x8A, 0x00});
    rx = feed(reader, AH_REMOTE_55);
    assert(rx.size() == 1);
    check_canonical(rx[0], {0x40, 0x00, 0x55, 0x06, 0x81, 0x00, 0x01, 0x71, 0x00, 0x00});
  }

  // Unwrapped frames in HM mode (e.g. sensor replies) keep the classic
  // one-byte trailer and are not CRC-16 checked.
  {
    DataFrameReader reader = hm_reader();
    const Bytes classic{0x00, 0xFE, 0x10, 0x02, 0x80, 0x8A, 0xE6};
    auto rx = feed(reader, concat({&classic, &AH_PING, &classic}));
    assert(rx.size() == 3);
    assert(rx[0].canonical == classic && rx[0].crc_valid && !rx[0].hm_crc16_checked);
    assert(rx[1].crc_valid && rx[1].hm_crc16_checked);
    assert(rx[2].canonical == classic && rx[2].crc_valid && !rx[2].hm_crc16_checked);
    assert(reader.consume_reset_count() == 0);
  }

  std::cout << "HM reader checks passed\n";
}
