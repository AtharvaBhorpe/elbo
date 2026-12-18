#pragma once

#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <termios.h>
#include <unistd.h>

#include <feetech_driver/SMS_STS.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace elbo_hardware {

/// STS3215 servos on a pseudo-terminal. The driver talks to it like to a real serial port.
class FakeBus {
 public:
  struct Write {
    int id;
    int address;
    std::vector<uint8_t> data;
  };

  explicit FakeBus(const std::map<int, int>& present_ticks, const int stale_goal = 3000) {
    master_ = posix_openpt(O_RDWR | O_NOCTTY);
    if (master_ < 0 || grantpt(master_) != 0 || unlockpt(master_) != 0) {
      throw std::runtime_error("cannot open a pseudo-terminal");
    }
    port_ = ptsname(master_);
    slave_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY);  // keeps the terminal alive between driver connections
    termios settings{};
    tcgetattr(slave_, &settings);
    cfmakeraw(&settings);
    tcsetattr(slave_, TCSANOW, &settings);
    for (const auto& [id, tick] : present_ticks) {
      auto& memory = memory_[id];
      set_word(memory, SMS_STS_MODEL_L, 777);
      set_word(memory, SMS_STS_PRESENT_POSITION_L, tick);
      set_word(memory, SMS_STS_GOAL_POSITION_L, stale_goal);
    }
    thread_ = std::thread([this] { run(); });
  }

  ~FakeBus() {
    stop_ = true;
    thread_.join();
    ::close(slave_);
    ::close(master_);
  }

  FakeBus(const FakeBus&) = delete;
  FakeBus& operator=(const FakeBus&) = delete;

  const std::string& port() const { return port_; }

  bool torque(const int id) { return byte(id, SMS_STS_TORQUE_ENABLE) == 1; }

  int goal(const int id) {
    return byte(id, SMS_STS_GOAL_POSITION_L) + (byte(id, SMS_STS_GOAL_POSITION_H) << 8);
  }

  std::vector<Write> writes() {
    const std::lock_guard lock(mutex_);
    return writes_;
  }

  /// Positions are no longer answered, like a serial timeout.
  std::atomic<bool> drop_position_reads{false};
  /// This servo no longer answers writes.
  std::atomic<int> deaf_id{-1};

 private:
  using Memory = std::array<uint8_t, 256>;

  static void set_word(Memory& memory, const int address, const int value) {
    memory[address] = value & 0xff;
    memory[address + 1] = value >> 8;
  }

  int byte(const int id, const int address) {
    const std::lock_guard lock(mutex_);
    return memory_.at(id)[address];
  }

  void reply(const int id, const uint8_t* data, const int size) {
    std::vector<uint8_t> packet{0xff, 0xff, static_cast<uint8_t>(id), static_cast<uint8_t>(size + 2), 0};
    packet.insert(packet.end(), data, data + size);
    uint8_t sum = 0;
    for (std::size_t i = 2; i < packet.size(); ++i) sum += packet[i];
    packet.push_back(~sum);
    if (::write(master_, packet.data(), packet.size()) < 0) stop_ = true;
  }

  void store(const int id, const int address, const std::vector<uint8_t>& data) {
    for (std::size_t i = 0; i < data.size(); ++i) memory_.at(id)[address + i] = data[i];
    writes_.push_back({id, address, data});
  }

  void handle(const int id, const int instruction, const std::vector<uint8_t>& p) {
    const std::lock_guard lock(mutex_);
    if (instruction == 0x02 && memory_.count(id)) {  // read
      reply(id, &memory_[id][p[0]], p[1]);
    } else if (instruction == 0x03 && memory_.count(id) && deaf_id != id) {  // write
      store(id, p[0], {p.begin() + 1, p.end()});
      reply(id, nullptr, 0);
    } else if (instruction == 0x82 && !drop_position_reads) {  // sync read
      for (std::size_t i = 2; i < p.size(); ++i) reply(p[i], &memory_.at(p[i])[p[0]], p[1]);
    } else if (instruction == 0x83) {  // sync write
      for (std::size_t i = 2; i + p[1] < p.size(); i += p[1] + 1) {
        store(p[i], p[0], {p.begin() + i + 1, p.begin() + i + 1 + p[1]});
      }
    }
  }

  void run() {
    std::vector<uint8_t> input;
    while (!stop_) {
      pollfd waiting{master_, POLLIN, 0};
      if (::poll(&waiting, 1, 5) <= 0) continue;
      std::array<uint8_t, 256> chunk{};
      const auto count = ::read(master_, chunk.data(), chunk.size());
      if (count <= 0) continue;
      input.insert(input.end(), chunk.begin(), chunk.begin() + count);
      while (input.size() >= 4) {
        if (input[0] != 0xff || input[1] != 0xff) {
          input.erase(input.begin());
          continue;
        }
        const std::size_t size = input[3] + 4u;
        if (input.size() < size) break;
        handle(input[2], input[4], {input.begin() + 5, input.begin() + size - 1});
        input.erase(input.begin(), input.begin() + size);
      }
    }
  }

  int master_{-1};
  int slave_{-1};
  std::string port_;
  std::map<int, Memory> memory_;
  std::vector<Write> writes_;
  std::mutex mutex_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

}  // namespace elbo_hardware
