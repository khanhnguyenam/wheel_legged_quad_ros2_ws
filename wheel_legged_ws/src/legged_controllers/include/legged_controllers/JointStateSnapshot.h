#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace legged {
// Single real-time writer, single non-real-time reader. Sequence validation
// prevents the reader from combining fields from different control cycles.
class JointStateSnapshot {
 public:
  static constexpr std::size_t kJointCount = 16;
  struct Sample {
    std::int64_t stamp_ns{-1};
    std::array<double, kJointCount> position{};
    std::array<double, kJointCount> velocity{};
  };

  explicit JointStateSnapshot(std::vector<std::string> names) : names_(std::move(names)) {}
  const std::vector<std::string>& names() const { return names_; }

  void publish(const Sample& sample) {
    sequence_.fetch_add(1, std::memory_order_seq_cst);
    stamp_.store(sample.stamp_ns, std::memory_order_seq_cst);
    for (std::size_t i = 0; i < kJointCount; ++i) {
      position_[i].store(sample.position[i], std::memory_order_seq_cst);
      velocity_[i].store(sample.velocity[i], std::memory_order_seq_cst);
    }
    sequence_.fetch_add(1, std::memory_order_seq_cst);
  }

  void invalidate() { Sample sample; publish(sample); }

  bool read(Sample& sample) const {
    for (int attempt = 0; attempt < 3; ++attempt) {
      const auto before = sequence_.load(std::memory_order_seq_cst);
      if (before & 1U) continue;
      sample.stamp_ns = stamp_.load(std::memory_order_seq_cst);
      for (std::size_t i = 0; i < kJointCount; ++i) {
        sample.position[i] = position_[i].load(std::memory_order_seq_cst);
        sample.velocity[i] = velocity_[i].load(std::memory_order_seq_cst);
      }
      const auto after = sequence_.load(std::memory_order_seq_cst);
      if (before == after && sample.stamp_ns >= 0) return true;
    }
    return false;
  }
 private:
  const std::vector<std::string> names_;
  std::atomic<std::uint64_t> sequence_{0};
  std::atomic<std::int64_t> stamp_{-1};
  std::array<std::atomic<double>, kJointCount> position_{};
  std::array<std::atomic<double>, kJointCount> velocity_{};
};
}  // namespace legged
