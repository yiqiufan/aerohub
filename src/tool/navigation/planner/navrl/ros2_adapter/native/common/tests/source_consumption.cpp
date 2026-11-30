#include "source_consumption.hpp"
#include <cassert>
using navrl_native::SourceConsumption;
std_msgs::msg::Header header(double t, const char * frame="map") {
  std_msgs::msg::Header h; h.frame_id=frame;
  h.stamp.sec=int(t); h.stamp.nanosec=unsigned((t-int(t))*1e9+.5); return h;
}
int main() {
  SourceConsumption c;
  // A real pair can arrive before the corresponding /clock update.
  assert(c.accept(header(10.012),header(10.015),10.0));
  assert(!c.begin(10.0) && c.pending && !c.processing && c.revision==0);
  assert(!c.begin(10.014));
  assert(c.begin(10.015));
  assert(c.processing_sensor.stamp.nanosec==12000000);
  assert(c.processing_state.stamp.nanosec==15000000);
  c.complete(); assert(c.revision==1 && c.fresh(10.02));
  assert(!c.fresh(10.01)); // No future result exposed to a query.
  assert(!c.fresh(10.6));
  assert(!c.accept(header(10.012),header(10.015),10.02)); // duplicate
  assert(!c.accept(header(10.01),header(10.01),10.02)); // reordered
  assert(!c.accept(header(11.1),header(11.1),11.0)); // unbounded future
  assert(!c.accept(header(10.1),header(10.1),11.0)); // stale
  assert(!c.accept(header(11.0),header(11.1),11.1)); // skew
  assert(!c.accept(header(11.0,""),header(11.0),11.0));
  assert(!c.accept(header(11.0),header(11.0,"odom"),11.0));
  assert(!c.accept(header(0),header(11.0),11.0));
  assert(c.accept(header(11.01),header(11.01),11.0));
  assert(!c.begin(11.6) && !c.pending); // expired during scheduling
  assert(c.accept(header(12.01),header(12.01),12.0));
  c.pending_wall-=std::chrono::seconds(1); // paused simulation clock
  assert(!c.begin(12.02) && !c.pending);
  assert(c.accept(header(13.01),header(13.01),13.0));
  assert(c.accept(header(13.02),header(13.02),13.0)); // bounded latest-only slot
  assert(c.begin(13.03));c.complete();
  assert(c.revision==2 && c.consumed_sensor.stamp.nanosec==20000000);
}
