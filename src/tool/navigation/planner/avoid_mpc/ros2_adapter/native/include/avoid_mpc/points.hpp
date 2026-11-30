#pragma once
#include <cstdint>
#include <memory>
#include <vector>
namespace avoid_mpc {
struct PointXYZ {
  float x=0, y=0, z=0;
  PointXYZ() = default;
  PointXYZ(double a, double b, double c): x(a), y(b), z(c) {}
};
struct PointXYZRGB : PointXYZ { uint8_t r=0, g=0, b=0; };
template<class T> struct PointCloud {
  using Ptr=std::shared_ptr<PointCloud<T>>;
  std::vector<T> points;
  bool empty() const { return points.empty(); }
  size_t size() const { return points.size(); }
  void clear() { points.clear(); }
  void push_back(const T &point) { points.push_back(point); }
  template<class... Args> void emplace_back(Args... args) { points.emplace_back(args...); }
  auto begin() const { return points.begin(); }
  auto end() const { return points.end(); }
};
}
