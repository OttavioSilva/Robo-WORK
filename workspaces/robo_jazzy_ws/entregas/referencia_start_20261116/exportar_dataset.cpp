#include <karto_sdk/Karto.h>
#include <fstream>
#include <iomanip>
#include <cmath>
void pose(std::ostream& o,const karto::Pose2& p){o<<'['<<p.GetX()<<','<<p.GetY()<<','<<p.GetHeading()<<']';}
int main(int argc,char**argv){if(argc!=3)return 2;karto::Dataset d;d.LoadFromFile(argv[1]);std::ofstream o(argv[2]);o<<std::setprecision(15)<<"{\"scans\":[";int n=0;for(const auto& kv:d.GetData()){auto s=dynamic_cast<karto::LocalizedRangeScan*>(kv.second);if(!s)continue;if(n++)o<<',';auto l=s->GetLaserRangeFinder();o<<"{\"id\":"<<kv.first<<",\"pose\":";pose(o,s->GetCorrectedPose());o<<",\"odom\":";pose(o,s->GetOdometricPose());o<<",\"offset\":";pose(o,l->GetOffsetPose());o<<",\"angle_min\":"<<l->GetMinimumAngle()<<",\"angle_increment\":"<<l->GetAngularResolution()<<",\"range_min\":"<<l->GetMinimumRange()<<",\"range_max\":"<<l->GetMaximumRange()<<",\"ranges\":[";for(unsigned i=0;i<s->GetNumberOfRangeReadings();i++){if(i)o<<',';auto r=s->GetRangeReadings()[i];if(std::isfinite(r))o<<r;else o<<"null";}o<<"]}";if(n>=10)break;}o<<"]}";return 0;}
