#include "voxel_snapshot.hpp"
#include <cassert>
#include <iostream>
#include <random>
int main() {
  using Grid=navrl_native::VoxelSnapshot;
  std::mt19937 random(41);
  for(int trial=0;trial<100;++trial) {
    constexpr int n=9;std::vector<uint8_t> cells(n*n*n);
    for(auto & c:cells)c=(random()%4==0)?3:1;
    Grid grid({-2.,3.,-.1},{5,-7,1},{n,n,n},.1,cells);
    auto boxes=grid.occupiedBoxes();std::vector<int> counts(cells.size(),0);
    for(const auto & box:boxes) {
      for(int x=0;x<n;++x) for(int y=0;y<n;++y) for(int z=0;z<n;++z) {
        Grid::Vec p{-2.+(5+x+.5)*.1,3.+(-7+y+.5)*.1,-.1+(1+z+.5)*.1};
        bool inside=true;for(int a=0;a<3;++a)inside=inside && p[a]>box.lower[a] && p[a]<box.upper[a];
        if(inside)++counts[(x*n+y)*n+z];
      }
    }
    for(size_t i=0;i<cells.size();++i)assert(counts[i]==((cells[i]&2)?1:0));
  }
  // Connected occupied regions may enclose a gap; exact merging must retain it.
  std::vector<uint8_t> ring(27,3);ring[13]=1;
  Grid grid({0.,0.,0.},{3,3,3},1.,ring);
  for(const auto & box:grid.occupiedBoxes()) {
    assert(!(box.lower[0]<1.5 && box.upper[0]>1.5 && box.lower[1]<1.5 && box.upper[1]>1.5 && box.lower[2]<1.5 && box.upper[2]>1.5));
  }
  std::cout<<"PASS: exact occupied union, no missing/duplicate voxels or filled gaps\n";
}
