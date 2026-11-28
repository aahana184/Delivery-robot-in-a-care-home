// Keep Nav2's obstacle handling; limit static-map clearing to live laser rays.
#include <algorithm>
#include <cstdint>
#include <limits>
#include <mutex>
#include <stdexcept>
#include "nav2_costmap_2d/obstacle_layer.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace carehome_navigation
{
class LiveObstacleLayer : public nav2_costmap_2d::ObstacleLayer
{
public:
  void onInitialize() override
  {
    ObstacleLayer::onInitialize();
    const auto node = node_.lock();
    std::string sources;
    double persistence = -1.0;
    if (node) {
      node->get_parameter(name_ + ".observation_sources", sources);
      node->get_parameter(name_ + ".scan.observation_persistence", persistence);
    }
    if (default_value_ != nav2_costmap_2d::NO_INFORMATION || footprint_clearing_enabled_ ||
      sources != "scan" || persistence != 0.0 || observation_buffers_.size() != 1 ||
      combination_method_ != nav2_costmap_2d::CombinationMethod::Overwrite)
    {
      throw std::runtime_error(
              "LiveObstacleLayer requires one sensor, unknown tracking, overwrite and no footprint clearing");
    }
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & master,
    int min_i, int min_j, int max_i, int max_j) override
  {
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> guard(*getMutex());
    ObstacleLayer::updateCosts(master, min_i, min_j, max_i, max_j);
    // Stock overwrite retains free cells indefinitely. Drop ONLY that free
    // evidence after fusion; retain all marked obstacles until a ray clears them.
    // Revisit their bounds next cycle so the static layer restores unobserved
    // occupancy even when /map and the sensor both stop updating.
    unsigned int x0 = getSizeInCellsX(), y0 = getSizeInCellsY(), x1 = 0, y1 = 0;
    bool cleared = false;
    for (unsigned int y = 0; y < getSizeInCellsY(); ++y) {
      for (unsigned int x = 0; x < getSizeInCellsX(); ++x) {
        auto & value = costmap_[getIndex(x, y)];
        if (value == nav2_costmap_2d::FREE_SPACE) {
          value = nav2_costmap_2d::NO_INFORMATION;
          x0 = std::min(x0, x); y0 = std::min(y0, y);
          x1 = std::max(x1, x); y1 = std::max(y1, y);
          cleared = true;
        }
      }
    }
    if (cleared) {
      const auto r = getResolution();
      addExtraBounds(getOriginX() + x0 * r, getOriginY() + y0 * r,
        getOriginX() + (x1 + 1) * r, getOriginY() + (y1 + 1) * r);
    }
  }

protected:
  void raytraceFreespace(const nav2_costmap_2d::Observation & observation,
    double * min_x, double * min_y, double * max_x, double * max_y) override
  {
    const auto node = node_.lock();
    if (!node || !observation.cloud_) {return;}
    const auto now = node->get_clock()->now();
    const auto stamp = rclcpp::Time(observation.cloud_->header.stamp, now.get_clock_type());
    const auto age = (now - stamp).seconds();
    // Same half-second validity as the existing collision-monitor scan source.
    // ObservationBuffer otherwise reuses its last scan after publication stops.
    if (age < 0.0) {rejected_future_stamp_ = stamp.nanoseconds(); return;}
    // The single scan source retains its last sample. Do not resurrect a
    // rejected future stamp when time later catches up and no new scan arrived.
    if (age > 0.5 || stamp.nanoseconds() == rejected_future_stamp_) {return;}
    ObstacleLayer::raytraceFreespace(observation, min_x, min_y, max_x, max_y);
  }

private:
  std::int64_t rejected_future_stamp_ = std::numeric_limits<std::int64_t>::min();
};
}  // namespace carehome_navigation

PLUGINLIB_EXPORT_CLASS(carehome_navigation::LiveObstacleLayer, nav2_costmap_2d::Layer)
