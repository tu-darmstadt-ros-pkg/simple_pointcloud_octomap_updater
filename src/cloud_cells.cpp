#include <simple_pointcloud_octomap_updater/cloud_cells.hpp>

namespace occupancy_map_monitor
{
void CloudCells::clear()
{
  block_index_.clear();
  blocks_.clear();
  last_block_ = nullptr;
  occupied_.clear();
  clipped_.clear();
}

uint8_t &CloudCells::cell( const octomap::OcTreeKey &key )
{
  const octomap::OcTreeKey block_key( key[0] >> BLOCK_BITS, key[1] >> BLOCK_BITS,
                                      key[2] >> BLOCK_BITS );
  if ( last_block_ == nullptr || !( block_key == last_block_key_ ) ) {
    const auto [it, inserted] = block_index_.try_emplace( block_key, blocks_.size() );
    if ( inserted )
      blocks_.emplace_back().fill( 0 );
    last_block_ = &blocks_[it->second];
    last_block_key_ = block_key;
  }
  return ( *last_block_ )[( ( key[0] & BLOCK_MASK ) << 2 * BLOCK_BITS ) |
                          ( ( key[1] & BLOCK_MASK ) << BLOCK_BITS ) | ( key[2] & BLOCK_MASK )];
}

void CloudCells::addOccupied( const octomap::OcTreeKey &key )
{
  uint8_t &mark = cell( key );
  if ( ( mark & OCCUPIED ) == 0 ) {
    mark |= OCCUPIED;
    occupied_.push_back( key );
  }
}

void CloudCells::addClipped( const octomap::OcTreeKey &key )
{
  uint8_t &mark = cell( key );
  if ( ( mark & CLIPPED ) == 0 ) {
    mark |= CLIPPED | FREE;
    clipped_.push_back( key );
  }
}

void CloudCells::traceRays( const octomap::OcTree &tree, const octomap::point3d &sensor_origin )
{
  for ( const std::vector<octomap::OcTreeKey> *ends : { &occupied_, &clipped_ } ) {
    for ( const octomap::OcTreeKey &end : *ends ) {
      if ( tree.computeRayKeys( sensor_origin, tree.keyToCoord( end ), key_ray_ ) ) {
        for ( const octomap::OcTreeKey &key : key_ray_ ) cell( key ) |= FREE;
      }
    }
  }
}

void CloudCells::updateTree( octomap::OcTree &tree ) const
{
  const unsigned block_depth = tree.getTreeDepth() - BLOCK_BITS;
  const float free_log_odds = tree.getClampingThresMinLog();
  for ( const auto &[block_key, index] : block_index_ ) {
    const octomap::OcTreeKey first( block_key[0] << BLOCK_BITS, block_key[1] << BLOCK_BITS,
                                    block_key[2] << BLOCK_BITS );
    const octomap::OcTreeNode *block_node = tree.search( first, block_depth );
    const Block &block = blocks_[index];
    for ( unsigned cell = 0; cell < block.size(); ++cell ) {
      const bool occupied = ( block[cell] & OCCUPIED ) != 0;
      if ( !occupied && ( block[cell] & FREE ) == 0 )
        continue;
      const octomap::OcTreeKey key( first[0] | ( cell >> 2 * BLOCK_BITS ),
                                    first[1] | ( ( cell >> BLOCK_BITS ) & BLOCK_MASK ),
                                    first[2] | ( cell & BLOCK_MASK ) );
      if ( !occupied ) {
        /* a miss changes nothing in a leaf at the lower clamping threshold */
        const octomap::OcTreeNode *leaf = block_node;
        for ( int level = BLOCK_BITS - 1; leaf != nullptr && tree.nodeHasChildren( leaf ); --level ) {
          const unsigned child = octomap::computeChildIdx( key, level );
          leaf = tree.nodeChildExists( leaf, child ) ? tree.getNodeChild( leaf, child ) : nullptr;
        }
        if ( leaf != nullptr && leaf->getLogOdds() <= free_log_odds )
          continue;
      }
      tree.updateNode( key, occupied );
      /* the update may have created, expanded or pruned the nodes of this block */
      block_node = tree.search( first, block_depth );
    }
  }
}
} // namespace occupancy_map_monitor
