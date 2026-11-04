// Real normalization + RF2O solver; no rclcpp::init(), DDS, ROS nodes, devices or commands.
#include "rf2o_laser_odometry/CLaserOdometry2D.hpp"
#include "rf2o_laser_odometry/ScanPreprocessor.hpp"
#include <algorithm>
#include <chrono>
#include <functional>
#include <limits>
#include <stdexcept>

using namespace rf2o;
namespace {
constexpr double TAU = 6.283185307179586;
void check(bool condition, const char* message) { if (!condition) throw std::runtime_error(message); }
struct Wall { double x1, y1, x2, y2; };
const Wall walls[] = {
  {-4,-3,6,-3}, {6,-3,6,5}, {6,5,-4,5}, {-4,5,-4,-3},
  {1.5,1,2.2,1}, {2.2,1,2.2,2.7}, {2.2,2.7,1.5,2.7}, {1.5,2.7,1.5,1},
  {-2,-1.5,-1,-1.5}, {-1,-1.5,-1,-1}, {-1,-1,-2,-1}, {-2,-1,-2,-1.5},
};
double cross(double ax, double ay, double bx, double by) { return ax*by - ay*bx; }
double ray(double x, double y, double angle) {
  const double dx = std::cos(angle), dy = std::sin(angle);
  double distance = 30;
  for (const auto& wall : walls) {
    const double sx = wall.x2-wall.x1, sy = wall.y2-wall.y1;
    const double denominator = cross(dx,dy,sx,sy);
    if (std::abs(denominator) < 1e-10) continue;
    const double t = cross(wall.x1-x,wall.y1-y,sx,sy)/denominator;
    const double u = cross(wall.x1-x,wall.y1-y,dx,dy)/denominator;
    if (t > 0 && u >= 0 && u <= 1) distance = std::min(distance,t);
  }
  return distance;
}
struct Input { std::vector<float> ranges; ScanMetadata metadata; };
Input scan(int count, int frame, double x=0, double y=0, double yaw=0, bool noise=false) {
  Input result;
  const double minimum = -TAU/2 + 0.001*std::sin(frame*0.4);
  const double step = (TAU-0.008)/(count-1);
  result.metadata = {minimum,minimum+(count-1)*step,step,0.1,30,1/6.82,0,
                     100000000000LL + static_cast<std::int64_t>(frame*1e9/6.82),"lidar_frame"};
  result.ranges.resize(count);
  for (int i=0; i<count; ++i) {
    double distance = ray(x,y,yaw+minimum+i*step);
    if (noise) {
      distance += 0.002*std::sin(i*1.7+frame*0.3);
      if ((i+frame*3)%337 == 0) distance += 0.12; // ~0.3% transient far spikes.
    }
    result.ranges[i] = (i%29 == 0) ? std::numeric_limits<float>::infinity() : distance; // ~96.6% valid.
  }
  return result;
}
sensor_msgs::msg::LaserScan prepare(ScanPreprocessor& preprocessor, const Input& input, bool* reseed=nullptr) {
  PreparedScan out;
  std::string error;
  const bool accepted=preprocessor.prepare(input.ranges,input.metadata,input.metadata.stamp_ns+150000000,out,error);
  check(accepted,error.c_str());
  if (reseed) *reseed=out.reseed;
  sensor_msgs::msg::LaserScan result;
  result.header.stamp.sec = input.metadata.stamp_ns/1000000000;
  result.header.stamp.nanosec = input.metadata.stamp_ns%1000000000;
  result.header.frame_id=input.metadata.frame;
  result.ranges=out.ranges; result.angle_min=out.angle_min; result.angle_max=out.angle_max; result.angle_increment=out.angle_increment;
  result.range_min=0.1; result.range_max=30;
  check(result.ranges.size()==1080,"Fixed grid size");
  for (const float r : result.ranges) check(std::isfinite(r) && r>=0,"Non-finite normalized range");
  return result;
}
geometry_msgs::msg::Pose origin() { geometry_msgs::msg::Pose p; p.orientation.w=1; return p; }

void invalidInputs() {
  ScanPreprocessor processor;
  auto input=scan(1130,0);
  PreparedScan out; std::string error;
  auto rejected=[&](const Input& in, std::int64_t now) { check(!processor.prepare(in.ranges,in.metadata,now,out,error),"Bad scan accepted"); check(!error.empty(),"Missing rejection reason"); };
  auto bad=input; bad.ranges.resize(100); rejected(bad,input.metadata.stamp_ns);
  bad=input; bad.ranges.clear(); rejected(bad,input.metadata.stamp_ns);
  bad=input; bad.metadata.angle_increment=0; rejected(bad,input.metadata.stamp_ns);
  bad=input; bad.metadata.angle_min=std::numeric_limits<double>::quiet_NaN(); rejected(bad,input.metadata.stamp_ns);
  bad=input; bad.metadata.range_max=std::numeric_limits<double>::infinity(); rejected(bad,input.metadata.stamp_ns);
  bad=input; bad.metadata.scan_time=-1; rejected(bad,input.metadata.stamp_ns);
  for (const float value : {0.f,-1.f,std::numeric_limits<float>::quiet_NaN(),std::numeric_limits<float>::infinity(),100.f}) {
    bad=input; std::fill(bad.ranges.begin(),bad.ranges.end(),value); rejected(bad,input.metadata.stamp_ns);
  }
  rejected(input,input.metadata.stamp_ns+1000000000); // Stale.
  rejected(input,input.metadata.stamp_ns-1000000000); // Future.
  prepare(processor,input);
  rejected(input,input.metadata.stamp_ns); // Duplicate.
  bad=input; bad.metadata.stamp_ns+=1; rejected(bad,input.metadata.stamp_ns+1);
  bad=scan(1127,1); bad.metadata.stamp_ns=input.metadata.stamp_ns-1; rejected(bad,input.metadata.stamp_ns);
  bool reseed=false; prepare(processor,scan(1137,10),&reseed); check(reseed,"Gap must request reference reseed");
}

void angularFiltering() {
  ScanConfig config; config.angle_min=0;
  ScanPreprocessor processor(config);
  Input input; input.ranges.assign(1080,5.f); input.metadata={0,TAU*(1079.0/1080),TAU/1080,0.1,30,0.15,0,100000000000,"laser"};
  input.ranges[100]=std::numeric_limits<float>::quiet_NaN();
  input.ranges[200]=10; // Far isolated return is discarded, never fabricated as a wall.
  input.ranges[300]=0.4; // Thin real foreground obstacle must survive.
  PreparedScan out; std::string error;
  check(processor.prepare(input.ranges,input.metadata,input.metadata.stamp_ns,out,error),"Filtering rejected good scan");
  check(out.ranges[100]==0 && out.ranges[200]==0,"Invalid/outlier values leaked");
  check(std::abs(out.ranges[300]-0.4)<1e-6,"Foreground obstacle removed");
  auto shifted_config=config; shifted_config.angle_min=TAU/2160;
  ScanPreprocessor shifted(shifted_config);
  input.ranges[400]=2; input.ranges[401]=8;
  PreparedScan between;
  check(shifted.prepare(input.ranges,input.metadata,input.metadata.stamp_ns,between,error),"Half-bin scan rejected");
  check(between.ranges[99]==0 && between.ranges[100]==0,"Interpolated through invalid ray");
  check(between.ranges[400]==2 || between.ranges[400]==8,"Interpolated through depth discontinuity");
  // CW scans are mapped by their metadata, not their array index.
  std::reverse(input.ranges.begin(),input.ranges.end());
  input.metadata.angle_min=input.metadata.angle_max; input.metadata.angle_max=0; input.metadata.angle_increment=-TAU/1080;
  input.metadata.stamp_ns+=150000000;
  check(processor.prepare(input.ranges,input.metadata,input.metadata.stamp_ns,out,error),"Clockwise scan rejected");
  check(std::abs(out.ranges[300]-0.4)<1e-6,"CW angular mapping wrong");
  // A low-resolution scan cannot be bridged across large angular gaps.
  auto sparse=scan(10,2);
  sparse.metadata.frame="laser";
  check(!processor.prepare(sparse.ranges,sparse.metadata,sparse.metadata.stamp_ns,out,error),"Large angular gaps interpolated");
  check(error=="INSUFFICIENT_VALID_SCAN_COVERAGE","Wrong large-gap rejection");
  Input thin; thin.ranges.assign(1137,5);
  thin.metadata={0,TAU*1136/1137,TAU/1137,0.1,30,0.15,0,100000000000,"laser"};
  for (std::size_t i=1; i+1<thin.ranges.size(); ++i) {
    const auto bin=std::llround(i*1080.0/1137);
    if (std::llround(bin*1137.0/1080)!=static_cast<long long>(i)) { thin.ranges[i]=0.4; break; }
  }
  ScanPreprocessor reduced(config);
  check(reduced.prepare(thin.ranges,thin.metadata,thin.metadata.stamp_ns,out,error),"Thin obstacle scan rejected");
  check(std::any_of(out.ranges.begin(),out.ranges.end(),[](float r) { return r>0 && r<0.5; }),
        "Downsampling lost a between-bin obstacle");
}

void solverGuards() {
  ScanPreprocessor processor;
  auto first=prepare(processor,scan(1130,0));
  CLaserOdometry2D odometry;
  check(odometry.init(first,origin()),"Initialization failed");
  check(odometry.range_wf(500)==first.ranges[500],"Initialization did not seed the actual scan");
  const auto original=odometry.getPose().matrix();
  check(!odometry.odometryCalculation(first),"Duplicate timestamp accepted by core");
  auto next=prepare(processor,scan(1127,1));
  auto bad=next; bad.ranges.resize(1079); check(!odometry.odometryCalculation(bad),"Short buffer accepted");
  bad=next; bad.ranges.push_back(1); check(!odometry.odometryCalculation(bad),"Long buffer accepted");
  bad=next; bad.ranges[500]=std::numeric_limits<float>::quiet_NaN(); check(!odometry.odometryCalculation(bad),"NaN accepted by core");
  check(odometry.getPose().matrix().isApprox(original),"Rejected input changed pose");
  check(odometry.odometryCalculation(next),"Good pair rejected after bad input");
  CLaserOdometry2D degenerate;
  auto circle=first; std::fill(circle.ranges.begin(),circle.ranges.end(),5);
  check(degenerate.init(circle,origin()),"Circle seed rejected");
  circle.header.stamp.nanosec+=150000000;
  check(!degenerate.odometryCalculation(circle),"Unobservable rotation must not publish an apparently valid solution");
  check(degenerate.getPose().matrix().allFinite(),"Failed solve polluted pose");
}

void trajectory(const char* name, int frames, double dx, double dy, double dyaw, bool noise) {
  ScanPreprocessor processor;
  CLaserOdometry2D odometry;
  check(odometry.init(prepare(processor,scan(1127,0,0,0,0,noise)),origin()),"Trajectory initialization");
  const int counts[]={1127,1130,1137};
  double max_position=0, max_yaw=0;
  const auto start=std::chrono::steady_clock::now();
  for (int frame=1; frame<=frames; ++frame) {
    const bool vibration=noise && dx==0 && dy==0 && dyaw==0;
    const double jitter_x=vibration ? 0.0005*std::sin(frame*0.3) : 0;
    const double jitter_yaw=vibration ? 0.0005*std::sin(frame*0.2) : 0;
    const auto current=prepare(processor,scan(counts[frame%3],frame,frame*dx+jitter_x,frame*dy,frame*dyaw+jitter_yaw,noise));
    check(odometry.odometryCalculation(current),"Trajectory solve failed");
    check(odometry.getPose().matrix().allFinite() && std::isfinite(odometry.lin_speed) && std::isfinite(odometry.ang_speed),"Non-finite odometry");
    const auto pose=odometry.getPose();
    if (frame==5 && dx==0.0005) check(pose.translation().x()>0.0002,"Slow motion was held until a keyframe threshold");
    if (frame==2 && dyaw>0) check(getYaw(pose.rotation())>0.0005,"Rotation was held until a keyframe threshold");
    max_position=std::max(max_position,std::hypot(pose.translation().x()-frame*dx,pose.translation().y()-frame*dy));
    max_yaw=std::max(max_yaw,std::abs(getYaw(pose.rotation())-frame*dyaw));
  }
  const double milliseconds=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count()/frames;
  std::cout<<name<<": max error="<<max_position<<" m, "<<max_yaw<<" rad, "<<milliseconds<<" ms/frame\n";
  check(max_position<0.03 && max_yaw<0.03,"Trajectory error exceeded 3 cm / 0.03 rad");
  if (dx>0) check(odometry.getPose().translation().x()>frames*dx*0.7,"True slow translation suppressed");
  if (dyaw>0) check(getYaw(odometry.getPose().rotation())>frames*dyaw*0.7,"True rotation suppressed");
}

void stopAndReverse() {
  ScanPreprocessor processor;
  CLaserOdometry2D odometry;
  check(odometry.init(prepare(processor,scan(1130,0)),origin()),"Stop/reverse seed");
  for (int frame=1; frame<=130; ++frame) {
    const double progress=frame<=50 ? frame : frame<=80 ? 50 : 130-frame;
    check(odometry.odometryCalculation(prepare(processor,scan(1130,frame,progress*0.002,0,progress*0.001))),"Stop/reverse solve");
    check(std::abs(odometry.getPose().translation().x()-progress*0.002)<0.03,"Stop/reverse translation error");
    check(std::abs(getYaw(odometry.getPose().rotation())-progress*0.001)<0.03,"Stop/reverse yaw error");
  }
}
}

int main() {
  unsigned failures=0;
  const auto run=[&](const char* name, const std::function<void()>& test) {
    try { test(); } catch(const std::exception& error) { ++failures; std::cerr<<"FAIL "<<name<<": "<<error.what()<<'\n'; }
  };
  run("invalid inputs",invalidInputs); run("angular mapping/filter",angularFiltering); run("solver guards",solverGuards);
  run("stationary",[]{trajectory("stationary varying beam count",240,0,0,0,false);});
  run("vibration",[]{trajectory("stationary vibration/spikes",600,0,0,0,true);});
  run("slow translation",[]{trajectory("slow translation",100,0.0005,0,0,false);});
  run("translation",[]{trajectory("translation",100,0.01,0,0,false);});
  run("rotation",[]{trajectory("rotation",100,0,0,0.002,false);});
  run("combined",[]{trajectory("combined motion",100,0.002,0.001,0.002,true);});
  run("stop and reverse",stopAndReverse);
  std::cout<<"RF2O offline test groups: "<<10-failures<<"/10 PASS (no ROS context/runtime)\n";
  return failures ? 1 : 0;
}
