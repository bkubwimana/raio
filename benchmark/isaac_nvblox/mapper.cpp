#include <cstdio>
#include <exception>
#include <memory>

#include "nvblox/fuser/fuser.h"

extern "C" nvblox::CameraFuser * open_fuser(const char * dataset)
{
  try {
    auto fuser = nvblox::datasets::threedmatch::createFuser(dataset, 1, false);
    fuser->setMultiMapper(std::make_shared<nvblox::MultiMapper>(
      0.05F, nvblox::MappingType::kStaticTsdf, nvblox::EsdfMode::k2D,
      nvblox::MemoryType::kDevice, fuser->cuda_stream_));
    return fuser.release();
  } catch (const std::exception & error) {
    std::fprintf(stderr, "%s\n", error.what());
    return nullptr;
  }
}

extern "C" int integrate(nvblox::CameraFuser * fuser, int index)
{
  try {
    const auto result = fuser->integrateFrame(index);
    fuser->cuda_stream_->synchronize();
    return result == nvblox::datasets::DataLoadResult::kSuccess ? 0 : 1;
  } catch (const std::exception & error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 2;
  }
}

extern "C" int finish_fuser(nvblox::CameraFuser * fuser, const char * mesh)
{
  try {
    return fuser->static_mapper()->saveColorMeshAsPly(mesh) ? 0 : 1;
  } catch (const std::exception & error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 2;
  }
}

extern "C" void close_fuser(nvblox::CameraFuser * fuser)
{
  delete fuser;
}
