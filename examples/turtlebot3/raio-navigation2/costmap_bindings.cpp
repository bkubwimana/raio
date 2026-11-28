#include <algorithm>
#include <cmath>
#include <mutex>
#include <stdexcept>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

// The filtered source uses logging only to report a cache resize.
#define RCLCPP_WARN(...) ((void)0)

namespace nav2_costmap_2d
{
#include "inflation_data.hpp"

class InflationLayer
{
public:
  InflationLayer(Costmap2D & grid, double radius, double scaling, double inscribed,
    bool inflate_unknown, bool inflate_around_unknown)
  : inscribed_radius_(inscribed),
    cost_scaling_factor_(scaling),
    inflate_unknown_(inflate_unknown),
    inflate_around_unknown_(inflate_around_unknown),
    cell_inflation_radius_(grid.cellDistance(radius)),
    resolution_(grid.getResolution()),
    seen_(grid.getSizeInCellsX() * grid.getSizeInCellsY())
  {
    computeCaches();
  }

  void updateCosts(Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j);

private:
  Costmap2D::mutex_t * getMutex() {return &access_;}
  void enqueue(unsigned int index, unsigned int mx, unsigned int my,
    unsigned int src_x, unsigned int src_y);
  void computeCaches();
  int generateIntegerDistances();

#include "inflation_methods.hpp"

  double inscribed_radius_, cost_scaling_factor_;
  bool inflate_unknown_, inflate_around_unknown_;
  unsigned int cell_inflation_radius_;
  double resolution_;
  unsigned int cached_cell_inflation_radius_ = 0, cache_length_ = 0;
  bool enabled_ = true, current_ = false;
  std::vector<std::vector<CellData>> inflation_cells_;
  std::vector<bool> seen_;
  std::vector<unsigned char> cached_costs_;
  std::vector<double> cached_distances_;
  std::vector<std::vector<int>> distance_matrix_;
  Costmap2D::mutex_t access_;
};

#include "inflation_update.inc"
}  // namespace nav2_costmap_2d

namespace
{
struct CostmapInflation
{
  nav2_costmap_2d::Costmap2D grid;
  nav2_costmap_2d::InflationLayer layer;

  CostmapInflation(unsigned int width, unsigned int height, double resolution,
    double radius, double scaling, double inscribed, bool unknown, bool around_unknown)
  : grid(width, height, resolution, 0, 0),
    layer(grid, radius, scaling, inscribed, unknown, around_unknown)
  {}
};
}

extern "C" void * raio_inflation_create(unsigned int width, unsigned int height,
  double resolution, double radius, double scaling, double inscribed,
  bool inflate_unknown, bool inflate_around_unknown)
{
  try {
    return new CostmapInflation(width, height, resolution, radius, scaling, inscribed,
      inflate_unknown, inflate_around_unknown);
  } catch (...) {
    return nullptr;
  }
}

extern "C" void raio_inflation_destroy(void * instance)
{
  delete static_cast<CostmapInflation *>(instance);
}

extern "C" int raio_inflation_apply(void * instance, const unsigned char * input,
  unsigned char * output)
{
  try {
    auto & state = *static_cast<CostmapInflation *>(instance);
    auto & grid = state.grid;
    int width = grid.getSizeInCellsX();
    int height = grid.getSizeInCellsY();
    auto size = static_cast<size_t>(width) * height;
    std::copy_n(input, size, grid.getCharMap());
    state.layer.updateCosts(grid, 0, 0, width, height);
    std::copy_n(grid.getCharMap(), size, output);
    return 0;
  } catch (...) {
    return -1;
  }
}
