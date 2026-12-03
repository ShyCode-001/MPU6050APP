#include "nav_core.h"
#include <fstream>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <unordered_map>
#include <string>
std::vector<std::string> split(const std::string& s){std::vector<std::string> v;std::stringstream in(s);std::string x;while(std::getline(in,x,','))v.push_back(x);return v;}
int main(int argc,char** argv){if(argc!=3){std::cerr<<"usage: replay input.csv output.csv\n";return 1;}std::ifstream in(argv[1]);std::ofstream out(argv[2]);std::string line;if(!in||!out||!std::getline(in,line))return 2;auto head=split(line);std::unordered_map<std::string,size_t> col;for(size_t i=0;i<head.size();i++)col[head[i]]=i;
 mpu::Navigator nav(mpu::Config::rectangleReference());out<<std::setprecision(17)<<"time_s,initialized,stationary,score,px,py,pz,vx,vy,vz,qw,qx,qy,qz,ba_x,ba_y,ba_z,bg_x,bg_y,bg_z,sigma,valid,zupt_count,zaru_count,gravity_count\n";
 mpu::Output o;while(std::getline(in,line)){auto v=split(line);if(v.empty())continue;auto f=[&](const char* k){return std::stod(v.at(col.at(k)));};mpu::Sample s;s.ts=std::stoull(v.at(col.at("ts_us")));s.a=mpu::V3(f("ax"),f("ay"),f("az"));s.w=mpu::V3(f("gx"),f("gy"),f("gz"));if(col.count("flags")&&std::stoul(v.at(col.at("flags")))!=0){std::cerr<<"reference harness expects flags=0\n";return 3;}o=nav.push(s);out<<o.t<<','<<o.initialized<<','<<o.stationary<<','<<o.score;for(auto x:{o.p,o.v})for(int i=0;i<3;i++)out<<','<<x[i];out<<','<<o.q.w()<<','<<o.q.x()<<','<<o.q.y()<<','<<o.q.z();for(auto x:{o.ba,o.bg})for(int i=0;i<3;i++)out<<','<<x[i];out<<','<<o.sigma<<','<<o.valid<<','<<o.accepted[0]<<','<<o.accepted[1]<<','<<o.accepted[2]<<'\n';}
 std::cerr<<"end p="<<o.p.transpose()<<" updates="<<o.accepted[0]<<'/'<<o.accepted[1]<<'/'<<o.accepted[2]<<" reject="<<o.rejected[0]<<'/'<<o.rejected[1]<<'/'<<o.rejected[2]<<'\n';}
