#pragma once
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <optional>
#include <sstream>
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>

namespace g1_localization {
// Cache one verified map pose, never a localization result for the new run.
// Hash the actual downsampled geometry so replacing a map invalidates its seed.
template<class Cloud> std::string mapSignature(const Cloud& cloud) {
  uint64_t hash=14695981039346656037ULL;
  for(const auto& p:cloud)for(float v:{p.x,p.y,p.z}) {
    uint32_t bits;std::memcpy(&bits,&v,sizeof(bits));
    for(int i=0;i<4;++i){hash^=(bits>>(8*i))&255;hash*=1099511628211ULL;}
  }
  std::ostringstream out;out<<std::hex<<hash;return out.str();
}

inline bool validPose(const Eigen::Matrix4f& pose) {
  const Eigen::Matrix3f r=pose.block<3,3>(0,0);
  return pose.allFinite() && pose.row(3).isApprox(Eigen::RowVector4f(0,0,0,1),1e-4f) &&
      (r.transpose()*r).isApprox(Eigen::Matrix3f::Identity(),1e-3f) && std::abs(r.determinant()-1.f)<1e-3f;
}

inline std::optional<Eigen::Matrix4f> readPose(const std::filesystem::path& path,
                                             const std::string& signature) {
  try {
    std::ifstream file(path);nlohmann::json data;file>>data;
    if(data.at("map_geometry_hash")!=signature)return {};
    const auto values=data.at("map_base").get<std::vector<float>>();
    if(values.size()!=16)return {};
    Eigen::Matrix4f pose;
    for(int i=0;i<16;++i)pose(i/4,i%4)=values[i];
    if(validPose(pose))return pose;
  }catch(const std::exception&) {} // Missing/old/corrupt cache leaves normal startup available.
  return {};
}

inline void writePose(const std::filesystem::path& path,const std::string& signature,
                      const Eigen::Matrix4f& pose) {
  if(!validPose(pose))throw std::runtime_error("invalid localization pose cache");
  std::vector<float> values;for(int i=0;i<16;++i)values.push_back(pose(i/4,i%4));
  auto temporary=path;temporary+=".tmp";
  std::ofstream file(temporary);file.exceptions(std::ios::failbit|std::ios::badbit);
  file<<nlohmann::json{{"map_geometry_hash",signature},{"map_base",values}}.dump()<<'\n';
  file.close();std::filesystem::rename(temporary,path);
}
} // namespace g1_localization
