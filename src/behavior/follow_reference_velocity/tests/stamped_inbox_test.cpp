#include <cassert>
#include <iostream>
#include "uav_follow_reference_velocity/stamped_inbox.hpp"
int main() {
  using Inbox=uav_follow_reference_velocity::StampedInbox<int>;
  Inbox inbox;inbox.push(1,10.,10.);inbox.push(2,10.018,10.001);
  assert(inbox.select(10.,10.002,.2)->value==1);
  assert(inbox.select(10.018,10.020,.2)->value==2);
  assert(inbox.select(10.018,10.020,.2)->stamp==10.018);
  assert(inbox.select(10.018,10.020,.2)->received==10.001);
  inbox.push(3,10.010,10.021);assert(inbox.select(10.022,10.022,.2)->value==2);
  assert(!inbox.select(10.25,10.25,.2));
  inbox.push(4,11.,10.3);assert(!inbox.select(10.3,10.3,.2));
  assert(!inbox.select(11.,11.,.2)); // Receipt itself aged out while clock waited.
  inbox.clear();inbox.push(5,12.,12.);
  for (int i=1;i<5;++i) inbox.push(5,12.,12.+.05*i);
  assert(!inbox.select(12.21,12.21,.2)); // Duplicates cannot refresh source age.
  std::cout<<"PASS: preserve future samples, select only admissible, retain expiry\n";
}
