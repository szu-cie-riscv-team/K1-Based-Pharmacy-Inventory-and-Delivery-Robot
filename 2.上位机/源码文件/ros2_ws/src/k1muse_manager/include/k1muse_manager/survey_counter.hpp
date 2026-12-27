#pragma once
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace k1muse_manager
{
// Associates measured box positions in a fixed, one-dimensional shelf reference.
class ShelfCounter
{
public:
  struct Result {bool complete{false}; int quantity{0}; std::string reason;};
  void reset(unsigned confirmations, double match_distance_m);
  void set_boundary(bool left, double position);
  void observe_boxes(int64_t ns, std::vector<double> positions);
  int provisional_count() const {return provisional_;}
  Result finalize() const;

private:
  struct Record
  {
    double position;
    int64_t last_frame;
    unsigned observations;
  };
  bool inside(double) const;
  unsigned confirmations_{2};
  double match_distance_m_{0};
  int64_t last_frame_{0};
  std::optional<double> left_, right_;
  std::vector<Record> records_;
  int provisional_{0};
};
}  // namespace k1muse_manager
