#pragma once

#include <array>
#include <cstdint>
#include <octomap/OcTree.h>
#include <unordered_map>
#include <vector>

namespace occupancy_map_monitor
{
/** The cells of an octree that one point cloud observes.
 *  - A cell that holds a point is occupied.
 *  - A clipped cell is where a ray longer than the maximum range is cut off.
 *  - Every cell between the sensor and an occupied or clipped cell is free, and so is the
 *    clipped cell. Occupied wins over free.
 *  - Marks live in blocks of 16 cells per axis, so a ray touches few cache lines and the
 *    cells of one block share their path through the octree. */
class CloudCells
{
public:
  void clear();
  void addOccupied( const octomap::OcTreeKey &key );
  void addClipped( const octomap::OcTreeKey &key );

  /** Mark the cells on the rays from \p sensor_origin to the centers of all added cells as free. */
  void traceRays( const octomap::OcTree &tree, const octomap::point3d &sensor_origin );

  /** Integrate the cloud into \p tree, a hit for every occupied cell and a miss for every free one. */
  void updateTree( octomap::OcTree &tree ) const;

private:
  static constexpr unsigned BLOCK_BITS = 4;
  static constexpr unsigned BLOCK_MASK = ( 1u << BLOCK_BITS ) - 1;
  enum Mark : uint8_t { OCCUPIED = 1, CLIPPED = 2, FREE = 4 };
  using Block = std::array<uint8_t, 1u << ( 3 * BLOCK_BITS )>;

  uint8_t &cell( const octomap::OcTreeKey &key );

  std::unordered_map<octomap::OcTreeKey, size_t, octomap::OcTreeKey::KeyHash> block_index_;
  std::vector<Block> blocks_;
  octomap::OcTreeKey last_block_key_;
  Block *last_block_ = nullptr;
  std::vector<octomap::OcTreeKey> occupied_;
  std::vector<octomap::OcTreeKey> clipped_;
  octomap::KeyRay key_ray_;
};
} // namespace occupancy_map_monitor
