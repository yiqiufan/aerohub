#include "voxel_snapshot.hpp"
#include <cassert>
#include <iostream>
using navrl_native::VoxelSnapshot;
int main() {
  std::vector<uint8_t> grid(1000000,1);
  for(int y=0;y<100;++y)for(int z=0;z<100;++z)grid[(60*100+y)*100+z]=7;
  const VoxelSnapshot old({-5.,-5.,-5.},{100,100,100},.1,grid);
  std::fill(grid.begin(),grid.end(),1);
  const VoxelSnapshot recent({-5.,-5.,-5.},{100,100,100},.1,grid);
  auto a=old.cast({0.,0.,0.},{1.,0.,0.},4.);
  auto b=old.cast({.2,0.,0.},{1.,0.,0.},4.);
  assert(std::abs(a[0]-1.)<1e-8 && std::abs(b[0]-1.)<1e-8);
  assert(std::abs((a[0]-0.)-(b[0]-.2)-.2)<1e-8);
  assert(recent.cast({0.,0.,0.},{1.,0.,0.},4.)[0]==4.);
  assert(old.cell({1.,0.,0.})==7 && recent.cell({1.,0.,0.})==1);
  bool rejected=false;
  try {old.cast({1.1,0.,0.},{1.,0.,0.},4.);}catch(const std::out_of_range&){rejected=true;}
  assert(rejected);
  rejected=false;
  try {VoxelSnapshot huge({0.,0.,0.},{200,200,200},.1,{});}catch(const std::invalid_argument&){rejected=true;}
  assert(rejected && old.bytes()==1000000);
  grid[0]=0;
  const VoxelSnapshot unknown({-5.,-5.,-5.},{100,100,100},.1,grid);
  assert(unknown.cell({-4.99,-4.99,-4.99})==0);
  std::cout << "immutable versions / position-correct rays / ROI rejection / memory cap / unknown flags passed\n";
}
