#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>
#include <utility>

namespace navrl_native {
// Immutable after construction. Grid-aligned ROI, not cached rays. Bit flags:
// known=1, occupied=2, inflated=4. Outside the snapshot is unavailable, not free.
class VoxelSnapshot {
 public:
  using Vec=std::array<double,3>;
  struct Box {Vec lower,upper;};
  Vec lower() const {return lower_;}
  Vec upper() const {return {lattice_[0]+(offset_[0]+size_[0])*resolution_,
      lattice_[1]+(offset_[1]+size_[1])*resolution_,lattice_[2]+(offset_[2]+size_[2])*resolution_};}
  // Exact union of occupied voxels. Merge only completely occupied adjacent
  // cells; never fill gaps, unknown cells or cluster bounding-box interiors.
  std::vector<Box> occupiedBoxes() const {
    auto remaining=cells_;std::vector<Box> boxes;
    const auto occupied=[&](int x,int y,int z) {return bool(remaining[(x*size_[1]+y)*size_[2]+z]&2);};
    for(int x=0;x<size_[0];++x) for(int y=0;y<size_[1];++y) for(int z=0;z<size_[2];++z) {
      if(!occupied(x,y,z)) continue;
      int ze=z+1;while(ze<size_[2] && occupied(x,y,ze)) ++ze;
      int ye=y+1;
      for(;ye<size_[1];++ye) {
        bool full=true;for(int k=z;k<ze;++k) full=full && occupied(x,ye,k);
        if(!full) break;
      }
      int xe=x+1;
      for(;xe<size_[0];++xe) {
        bool full=true;for(int j=y;j<ye && full;++j) for(int k=z;k<ze;++k) full=full && occupied(xe,j,k);
        if(!full) break;
      }
      Box box;const std::array<int,3> lo{x,y,z},hi{xe,ye,ze};
      for(int a=0;a<3;++a) {
        box.lower[a]=lattice_[a]+(offset_[a]+lo[a])*resolution_;
        box.upper[a]=lattice_[a]+(offset_[a]+hi[a])*resolution_;
      }
      boxes.push_back(box);
      for(int i=x;i<xe;++i) for(int j=y;j<ye;++j) for(int k=z;k<ze;++k) remaining[(i*size_[1]+j)*size_[2]+k]&=uint8_t(~2);
    }
    return boxes;
  }
  VoxelSnapshot(Vec lower, std::array<int,3> size, double resolution,
                std::vector<uint8_t> cells)
      : lower_(lower), size_(size), resolution_(resolution), lattice_(lower), offset_{0,0,0}, cells_(std::move(cells)) {
    if (!std::isfinite(resolution) || resolution<=0) throw std::invalid_argument("resolution");
    size_t count=1;
    for (int i=0;i<3;++i) {
      if (!std::isfinite(lower[i]) || size[i]<=0 || size[i]>256) throw std::invalid_argument("snapshot bounds");
      count*=static_cast<size_t>(size[i]);
    }
    if (count>2000000 || cells_.size()!=count) throw std::invalid_argument("snapshot memory bound");
  }
  VoxelSnapshot(Vec lattice, std::array<int,3> offset, std::array<int,3> size,
                double resolution, std::vector<uint8_t> cells)
      : VoxelSnapshot(Vec{lattice[0]+offset[0]*resolution,lattice[1]+offset[1]*resolution,
                         lattice[2]+offset[2]*resolution},size,resolution,std::move(cells)) {
    lattice_=lattice;offset_=offset;
  }
  size_t bytes() const {return cells_.size();}
  bool contains(const Vec & p, double radius=0.) const {
    if (!std::isfinite(radius) || radius<0) return false;
    for (int i=0;i<3;++i) {
      if (!std::isfinite(p[i]) || p[i]-radius<lower_[i] ||
          p[i]+radius>=lower_[i]+size_[i]*resolution_) return false;
    }
    return true;
  }
  uint8_t cell(const Vec & p) const {
    if (!contains(p)) throw std::out_of_range("query outside immutable snapshot");
    std::array<int,3> idx;
    for (int i=0;i<3;++i) {
      idx[i]=static_cast<int>(std::floor((p[i]-lattice_[i])/resolution_))-offset_[i];
      if(idx[i]<0 || idx[i]>=size_[i]) throw std::out_of_range("snapshot lattice boundary");
    }
    return cells_[(idx[0]*size_[1]+idx[1])*size_[2]+idx[2]];
  }
  // Same stepping as native occMap::castRay, including excluding range endpoint.
  Vec cast(const Vec & start, const Vec & direction, double range) const {
    if (!contains(start,range)) throw std::out_of_range("ray sphere outside immutable snapshot");
    const double norm=std::sqrt(direction[0]*direction[0]+direction[1]*direction[1]+direction[2]*direction[2]);
    if (!std::isfinite(norm) || norm<=0) throw std::invalid_argument("ray direction");
    Vec point=start;
    const int count=static_cast<int>(std::ceil(range/resolution_));
    for (int i=1;i<count;++i) {
      for (int a=0;a<3;++a) point[a]=resolution_*(direction[a]/norm)*i+start[a];
      if (cell(point)&4) return point;
    }
    for (int a=0;a<3;++a) point[a]=start[a]+range*direction[a]/norm;
    return point;
  }
 private:
  Vec lower_;
  std::array<int,3> size_;
  double resolution_;
  Vec lattice_;
  std::array<int,3> offset_;
  std::vector<uint8_t> cells_;
};
}
